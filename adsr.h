#ifndef ADSR_H
#define ADSR_H

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include "constants.h"
#include "utils.h"

extern bool curves_initialized;
extern table_t exp_decay;
extern table_t exp_decay_inv;

void init_curves();

struct ADSR {
    enum class State : uint8_t { Attack, Decay, Sustain, Release, Idle };

    // --- user parameters (seconds / level) ---
    sample_t sustain_level  {0.5f};
    sample_t attack_time_s  {0.01f};
    sample_t decay_time_s   {0.05f};
    sample_t release_time_s {0.10f};

    // --- control-rate (ticks per second) ---
    sample_t control_rate   {1000.0f};  // set to sample_rate / CR if you use the CR wrapper

    // --- internal: durations in ticks (float, but only updated on parameter change) ---
    sample_t atk_ticks {0.0f};
    sample_t dcy_ticks {0.0f};
    sample_t rel_ticks {0.0f};

    // --- fixed-point progress per tick (Q16.16) ---
    static constexpr uint32_t FP  = 16;
    static constexpr uint32_t ONE = 1u << FP;

    // We read [idx] and [idx+1], so last valid base index is (N-2)
    static constexpr uint32_t LUT_N            = table_length;
    static constexpr uint32_t LUT_LAST_VALID   = (LUT_N >= 2) ? (LUT_N - 2) : 0;
    static constexpr uint32_t ACC_LIMIT        = (LUT_LAST_VALID << FP); // stop threshold

    // Stage step sizes (advance in Q16.16 each control tick)
    uint32_t atk_step {ACC_LIMIT};
    uint32_t dcy_step {ACC_LIMIT};
    uint32_t rel_step {ACC_LIMIT};

    // --- runtime state ---
    State    state {State::Idle};
    uint32_t acc   {0};          // Q16.16 accumulator (0..ACC_LIMIT)
    sample_t level {0.0f};       // current output (0..1)
    sample_t atk_start_level {0.0f};
    sample_t rel_start_level {0.0f};

    ADSR(sample_t a_s, sample_t d_s, sample_t sus, sample_t r_s, sample_t ctrl_rate);

    void set_attack(sample_t seconds);
    void set_decay(sample_t seconds);
    void set_release(sample_t seconds);
    void set_sustain(sample_t s);
    void set_control_rate(sample_t hz);

    void gate_on(sample_t current_level = 0.0f);
    void gate_off();

    sample_t operator()();

    bool active() const;

private:
    void recompute_ticks();
    void recompute_steps();
    static uint32_t ticks_to_step(sample_t ticks);
    static sample_t clamp01(sample_t x);
};


inline uint32_t count(ADSR& adsr) {
    adsr.gate_on();
    uint32_t c = 0;
    while (true) {
        adsr();
        if (adsr.state == ADSR::State::Sustain)
            adsr.gate_off();

        if (adsr.state == ADSR::State::Idle)
            break;

        ++c;
    }
    return c;
}

// ---------------------------------------------------------------------------
// Envelopes
//
// A voice shapes its sound with an envelope. Any type that provides the
// following can be used; the two below differ only in how they produce the
// same attack / decay / sustain / release curve.
//
//   E::Shape               the settings shared by all envelopes of one kind
//                          (times, sustain level and whatever is derived
//                          from them); must be constant-initialisable
//   E{shape}               an envelope following `shape`
//   gate_on(level)         start the attack from `level`
//   gate_off()             start the release from the current level
//   apply(buffer)          multiply one block of mono samples by the envelope
//   active()               false once the release has reached zero
//   level()                current value in [0, 1]
template <typename E>
concept Envelope = requires(E e, const E ce, typename E::Shape& shape, sample_t* buffer, sample_t level) {
    E{shape};
    e.gate_on(level);
    e.gate_off();
    e.apply(buffer);
    { ce.active() } -> std::convertible_to<bool>;
    { ce.level() }  -> std::convertible_to<sample_t>;
};

// Curve shared by every segment of both envelopes: exp(-2u) for u in [0, 1],
// shifted and scaled so that it runs from 1 down to 0.
inline constexpr sample_t curve_floor = sample_t(0.1353352832366127);    // exp(-2)
inline constexpr sample_t curve_scale = sample_t(1.0) / (sample_t(1.0) - curve_floor);

// ---------------------------------------------------------------------------
// ADSR_LI: the whole attack-decay-release curve is rendered once into a table
// and read back at audio rate with linear interpolation.

struct ADSR_LI_Shape {
    sample_t attack_s, decay_s, sustain, release_s;

    uint32_t a_n_samples{}, ad_n_samples{}, adr_n_samples{};
    sample_t delta_len{};
    adsr_table_t samples{};
    bool ready{false};

    // Renders the table. Not for the audio path.
    void prepare();

    void set(sample_t a_s, sample_t d_s, sample_t sus, sample_t r_s) {
        attack_s = a_s; decay_s = d_s; sustain = sus; release_s = r_s;
        prepare();
    }
};

template <std::size_t BL>
struct ADSR_LI {
    using Shape = ADSR_LI_Shape;

    const Shape* shape;
    uint32_t counter{0};
    sample_t current_level{0.0};
    sample_t a_initial{0.0}, one_min_a_initial{1.0}, r_scaling{1.0};
    bool idle{true};

    explicit ADSR_LI(Shape& s): shape{&s} {
        if (!s.ready)
            s.prepare();
    }

    void gate_on(sample_t level = 0.0) {
        a_initial = level;
        one_min_a_initial = sample_t{1.0} - level;
        idle = false;
        counter = 0u;
    }

    void gate_off() {
        r_scaling = current_level / shape->sustain;
        counter = shape->ad_n_samples + 1;
    }

    void apply(sample_t* buffer) {
        const uint32_t a_n{shape->a_n_samples}, ad_n{shape->ad_n_samples}, adr_n{shape->adr_n_samples};
        const sample_t delta_len{shape->delta_len};
        const adsr_table_t& table{shape->samples};

        for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
            idle = (counter == adr_n);

            if (idle) {
                current_level = 0.0;
            } else if (counter == ad_n) {
                current_level = shape->sustain;
            } else {
                const sample_t base_st{static_cast<sample_t>(counter) * delta_len};
                const int base = static_cast<int>(base_st);
                const sample_t frac = base_st - static_cast<sample_t>(base);
                const sample_t a{table[base]};
                const sample_t b{table[base + 1]};
                const sample_t x{a + frac * (b - a)};

                if (counter < a_n)
                    current_level = one_min_a_initial * x + a_initial;     // attack
                else if (counter < ad_n)
                    current_level = x;                                     // decay
                else
                    current_level = r_scaling * x;                         // release
                ++counter;
            }

            buffer[sample_i] *= current_level;
        }
    }

    bool active() const { return !idle; }
    sample_t level() const { return current_level; }
};

// ---------------------------------------------------------------------------
// ADSR_Ramp: the curve is advanced once per block and the samples inside the
// block are a straight line between two consecutive values, so the inner
// loop is one addition and one multiplication per sample. Segment lengths
// are rounded to whole blocks.

template <std::size_t BL>
struct ADSR_Ramp {
    struct Shape {
        sample_t attack_s, decay_s, sustain, release_s;

        uint32_t attack_blocks{}, decay_blocks{}, release_blocks{};
        sample_t attack_ratio{}, decay_ratio{}, release_ratio{};
        bool ready{false};

        // Not for the audio path.
        void prepare() {
            const auto blocks = [](sample_t seconds) {
                return static_cast<uint32_t>(seconds * sample_rate / static_cast<sample_t>(BL) + sample_t(0.5));
            };
            const auto ratio = [](uint32_t n) {
                return n > 0 ? std::exp(sample_t{-2} / static_cast<sample_t>(n)) : sample_t{1};
            };
            attack_blocks = blocks(attack_s);
            decay_blocks = blocks(decay_s);
            release_blocks = blocks(release_s);
            attack_ratio = ratio(attack_blocks);
            decay_ratio = ratio(decay_blocks);
            release_ratio = ratio(release_blocks);
            ready = true;
        }

        void set(sample_t a_s, sample_t d_s, sample_t sus, sample_t r_s) {
            attack_s = a_s; decay_s = d_s; sustain = sus; release_s = r_s;
            prepare();
        }
    };

    enum class Stage : uint8_t { idle, attack, decay, sustain, release };

    const Shape* shape;
    Stage stage{Stage::idle};
    uint32_t blocks_left{0};
    sample_t x{1.0};                    // curve state, from 1 down to curve_floor
    sample_t ratio{1.0};                // multiplies x once per block
    sample_t from{0.0}, to{0.0};        // levels at the two ends of the segment
    sample_t current_level{0.0};

    explicit ADSR_Ramp(Shape& s): shape{&s} {
        if (!s.ready)
            s.prepare();
    }

    void gate_on(sample_t level = 0.0) {
        current_level = level;
        enter(Stage::attack);
    }

    void gate_off() {
        if (stage != Stage::idle)
            enter(Stage::release);
    }

    void apply(sample_t* buffer) {
        if (stage == Stage::sustain) {
            for (std::size_t sample_i{0}; sample_i < BL; ++sample_i)
                buffer[sample_i] *= current_level;
            return;
        }

        if (stage == Stage::idle) {
            std::fill_n(buffer, BL, sample_t{0});
            return;
        }

        // Value the envelope has at the end of this block.
        x *= ratio;
        sample_t next{to + (from - to) * std::max(sample_t{0}, (x - curve_floor) * curve_scale)};
        const bool segment_done{--blocks_left == 0};
        if (segment_done)
            next = to;

        const sample_t step{(next - current_level) * (sample_t{1} / static_cast<sample_t>(BL))};
        sample_t level{current_level};
        for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
            level += step;
            buffer[sample_i] *= level;
        }
        current_level = next;

        if (segment_done)
            enter(static_cast<Stage>((static_cast<uint8_t>(stage) + 1) % 5));
    }

    bool active() const { return stage != Stage::idle; }
    sample_t level() const { return current_level; }

private:
    // Starts `s` from the current level, skipping segments of zero length.
    void enter(Stage s) {
        if (s == Stage::attack && shape->attack_blocks == 0) {
            current_level = 1.0;
            s = Stage::decay;
        }
        if (s == Stage::decay && shape->decay_blocks == 0) {
            current_level = shape->sustain;
            s = Stage::sustain;
        }
        if (s == Stage::release && shape->release_blocks == 0) {
            current_level = 0.0;
            s = Stage::idle;
        }

        stage = s;
        x = 1.0;
        from = current_level;
        switch (s) {
            case Stage::attack:
                to = 1.0; blocks_left = shape->attack_blocks; ratio = shape->attack_ratio;
                break;
            case Stage::decay:
                to = shape->sustain; blocks_left = shape->decay_blocks; ratio = shape->decay_ratio;
                break;
            case Stage::release:
                to = 0.0; blocks_left = shape->release_blocks; ratio = shape->release_ratio;
                break;
            case Stage::sustain:
                current_level = shape->sustain;
                break;
            case Stage::idle:
                current_level = 0.0;
                break;
        }
    }
};

#endif
