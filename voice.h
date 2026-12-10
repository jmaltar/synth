#ifndef VOICE_H
#define VOICE_H

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>

#include "constants.h"
#include "oscillator.h"
#include "adsr.h"

// What Synth<V> needs from a voice. A voice only makes sound: which note a
// voice plays, when it was started and whether it may be stolen is kept by
// Synth. Any type that provides the following can be used as V; no base
// class is involved.
//
//   V::block_length        mono samples produced by one call to render()
//   note_on(note, vel)     start sounding MIDI note `note`, velocity 1..127
//   note_off()             the key was released; decay towards silence
//   render(out)            write block_length mono samples to `out`
//   active()               false once the voice has become silent
//   level()                current loudness in [0, 1]; Synth steals the
//                          quietest released voice first
template <typename V>
concept Voice = requires(V v, const V cv, int note, int velocity, sample_t* out) {
    { V::block_length } -> std::convertible_to<std::size_t>;
    v.note_on(note, velocity);
    v.note_off();
    v.render(out);
    { cv.active() } -> std::convertible_to<bool>;
    { cv.level() }  -> std::convertible_to<sample_t>;
};

sample_t note_to_hz(int note);
sample_t velocity_to_gain(int velocity);
bool valid_note(int n);

// What SimpleVoice and FMVoice need from the Shape of their envelope, in
// addition to the Envelope concept: they initialize it with the attack time,
// the decay time, the sustain level and the release time, in this order.
template <typename S>
concept ADSRShape = requires(sample_t t) {
    S{t, t, t, t};
};

// One oscillator shaped by one envelope.
template <std::size_t BL, template <std::size_t> class Env = ADSR_LI>
    requires Envelope<Env<BL>> && ADSRShape<typename Env<BL>::Shape>
struct SimpleVoice {
    static constexpr std::size_t block_length = BL;

    // Shared by every SimpleVoice of this kind.
    static inline constinit typename Env<BL>::Shape shape{sample_t(0.1), sample_t(0.1), sample_t(0.8), sample_t(1.5)};

    Oscillator oscillator{sample_rate};
    Env<BL> envelope{shape};

    sample_t freq{0.0};
    sample_t gain{0.0};

    void note_on(int note, int velocity) {
        freq = note_to_hz(note);
        gain = velocity_to_gain(velocity);
        envelope.gate_on(sample_t{0});
    }

    void note_off() { envelope.gate_off(); }

    void render(sample_t* out) {
        oscillator(out, BL, freq, gain);
        envelope.apply(out);
    }

    bool active() const { return envelope.active(); }
    sample_t level() const { return envelope.level(); }
};

// Two-operator FM: a sine modulator, with its own envelope, deviates the
// frequency of the carrier.
template <std::size_t BL, template <std::size_t> class Env = ADSR_LI>
    requires Envelope<Env<BL>> && ADSRShape<typename Env<BL>::Shape>
struct FMVoice {
    static constexpr std::size_t block_length = BL;

    // Shared by every FMVoice of this kind.
    static inline constinit typename Env<BL>::Shape carrier_shape{sample_t(0.1), sample_t(0.1), sample_t(0.8), sample_t(1.5)};
    static inline constinit typename Env<BL>::Shape modulator_shape{sample_t(0.2), sample_t(0.5), sample_t(0.7), sample_t(0.3)};

    Oscillator oscillator{sample_rate};
    Env<BL> envelope{carrier_shape};

    Oscillator modulator{sample_rate, 0.0, Wavetable::sine};
    Env<BL> modulator_envelope{modulator_shape};

    sample_t ratio{1.0};
    sample_t fm_index{1.0};

    sample_t freq{0.0};
    sample_t gain{0.0};
    sample_t freq_modulator{0.0};
    sample_t gain_modulator{1.0};

    // Modulator output, then the instantaneous carrier frequency per sample.
    std::array<sample_t, BL> modulator_buffer{};

    void note_on(int note, int velocity) {
        freq = note_to_hz(note);
        freq_modulator = ratio * freq;
        gain = velocity_to_gain(velocity);
        envelope.gate_on(sample_t{0});
        // The modulation depth continues from where it is, so the timbre does
        // not jump when the voice is restarted while still sounding.
        modulator_envelope.gate_on(modulator_envelope.level());
    }

    void note_off() {
        envelope.gate_off();
        modulator_envelope.gate_off();
    }

    void render(sample_t* out) {
        const sample_t max_freq = sample_rate * sample_t(0.49);
        const sample_t deviation = fm_index * freq_modulator;

        modulator(modulator_buffer.data(), BL, freq_modulator, gain_modulator);
        modulator_envelope.apply(modulator_buffer.data());

        for (sample_t& f : modulator_buffer)
            f = std::clamp(freq + deviation * f, -max_freq, max_freq);

        oscillator(out, BL, modulator_buffer.data(), gain);
        envelope.apply(out);
    }

    bool active() const { return envelope.active(); }
    sample_t level() const { return envelope.level(); }
};

#endif
