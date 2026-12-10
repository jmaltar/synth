#ifndef SYNTH_BENCH_H
#define SYNTH_BENCH_H

// Measurement ("bench") firmware of the synth engine: the part that is the
// same on every board.
//
// This header contains
//   1. the build options and their defaults,
//   2. the Instrument: the synthesizer and the effects of one measurement,
//      chosen by the build options (engine v2, or the submitted engine v1),
//   3. the output format: one record per line, key=value, with a checksum,
//   4. the statistics of one window of blocks,
//   5. the scenarios: which notes are started and released in which block,
//   6. Bench<Port>: block(out) runs in the audio context, times the call of
//      the engine and keeps the statistics; poll() runs in the main loop or
//      in a task of low priority and prints.
//
// The board gives a Port: the cycle counter, the output and a few facts about
// itself (see "Port" below). Nothing in this header knows the board.
//
// The header is written in C++17, because the submitted engine is compiled
// in that mode. The part that uses engine v2 needs C++20, as the engine does.
//
// Whether the output kept up is recorded in four ways (fields of a W line):
//   over   blocks whose timed call took longer than the nominal block period
//   late   blocks that started later after the previous one than the port
//          allows (Port::late_limit)
//   lag    how far the output hardware had advanced when a block had been
//          rendered, at its largest in the window, in the unit of the port;
//          Port::lag_limit() is the value from which on the hardware sends
//          data that were not rendered in time
//   miss   times the port saw that happen
// The largest number of voices a board can play is the largest one for which
// all of over, late and miss (and xrun, the events the audio driver itself
// reports) stay 0.

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#if __has_include("bench_build.h")
#include "bench_build.h"        // written by bench.cmake: the options of this build
#endif

// ---------------------------------------------------------------------------
// 1. Build options
//
// Values of BENCH_VOICE, BENCH_ENV and BENCH_FX.
#define BENCH_FM 1              // FMVoice
#define BENCH_SIMPLE 2          // SimpleVoice
#define BENCH_KS 3              // KarplusStrongVoice
#define BENCH_FM_KS 4           // FMVoice and KarplusStrongVoice in one Synth
#define BENCH_FM_VIRTUAL 5      // FMVoice rendered through one virtual call

#define BENCH_LI 1              // ADSR_LI, the table
#define BENCH_RAMP 2            // ADSR_Ramp

#define BENCH_NONE 0
#define BENCH_DELAY 1
#define BENCH_REVERB 2
#define BENCH_BOTH 3            // delay, then reverb

// Bits of BENCH_SCENARIOS.
#define BENCH_SWEEP 1           // notes are added one at a time and held
#define BENCH_BURST 2           // all slots started, released and stolen in one block each
#define BENCH_TOGETHER 4        // n notes of the last voice type started together
#define BENCH_TOGETHER_ALT 8    // the same, the voice types alternating
#define BENCH_TYPECHANGE 16     // slots are taken by a note of another voice type
#define BENCH_TAIL 32           // a chord, then 40 s of silence
#define BENCH_LONG 64           // BENCH_LONG_N notes held for BENCH_LONG_S seconds
#define BENCH_AUDIO 128         // sine tones under a load of silent voices, for a recording

#ifndef BENCH_ID
#define BENCH_ID "unnamed"      // measurement id, printed in the header
#endif
#ifndef BENCH_ENGINE
#define BENCH_ENGINE 2          // 2: engine v2; 1: the submitted engine (tag v1-submitted)
#endif
#ifndef BENCH_VOICE
#define BENCH_VOICE BENCH_FM
#endif
#ifndef BENCH_ENV
#define BENCH_ENV BENCH_LI
#endif
#ifndef BENCH_BL
#define BENCH_BL 16             // mono samples per block
#endif
#ifndef BENCH_FX
#define BENCH_FX BENCH_NONE
#endif
#ifndef BENCH_DELAY_LEN
#define BENCH_DELAY_LEN 12000   // MaxDelay of Delay, in samples
#endif
#ifndef BENCH_REPS
#define BENCH_REPS 3            // every scenario is run this many times
#endif
#ifndef BENCH_TC_REPS
#define BENCH_TC_REPS 50        // repetitions of the type-change scenario
#endif
#ifndef BENCH_LONG_N
#define BENCH_LONG_N (SYNTH_N_VOICES / 2)
#endif
#ifndef BENCH_LONG_S
#define BENCH_LONG_S 1800
#endif
#ifndef BENCH_AUDIO_TONES
#define BENCH_AUDIO_TONES 2     // scenario audio: audible sine voices (1 to 3)
#endif
#ifndef BENCH_AUDIO_FROM
#define BENCH_AUDIO_FROM BENCH_AUDIO_TONES  // scenario audio: sounding voices in its first step
#endif
#ifndef BENCH_AUDIO_S
#define BENCH_AUDIO_S 10        // scenario audio: seconds for which every number of voices is held
#endif
#ifndef BENCH_IRQMASK
#define BENCH_IRQMASK 0         // 1: interrupts are masked during the timed call
#endif
#ifndef BENCH_ZERO_AD
#define BENCH_ZERO_AD 0         // 1: envelopes with no attack and no decay (engine v2 only)
#endif
#ifndef BENCH_OLD_WINDOW
#define BENCH_OLD_WINDOW 0      // 1: also the free-running 3 s window of the submitted firmware
#endif
#ifndef BENCH_TRACE_LEN
#define BENCH_TRACE_LEN 256     // blocks of one raw trace; 0: no traces
#endif
#ifndef BENCH_QUEUE
// Finished windows that can wait to be printed. On the STM32 boards nothing
// is printed while the audio interrupt takes all the time (a sweep above the
// limit of the board), so by default a whole repetition of the sweep fits:
// 2 windows per slot and 3 more, up to 36 windows of 352 bytes.
#define BENCH_QUEUE (2 * SYNTH_N_VOICES + 4 < 36 ? 2 * SYNTH_N_VOICES + 4 : 36)
#endif
#ifndef BENCH_PRINT_BELOW
// 0: results are printed as soon as they are ready. N > 0: nothing is printed
// while N or more slots hold a note; the finished windows wait in the queue.
// For a sweep up to the limit on a board on which printing disturbs the
// audio context although it runs elsewhere (ESP32-S3: while the task that
// prints is busy on the other core, a block takes about a quarter longer).
#define BENCH_PRINT_BELOW 0
#endif
#ifndef BENCH_ENGINE_GIT
#define BENCH_ENGINE_GIT "unknown"
#endif
#ifndef BENCH_ENGINE_SHA
#define BENCH_ENGINE_SHA "unknown"
#endif
#ifndef BENCH_WRAPPER_GIT
#define BENCH_WRAPPER_GIT "unknown"
#endif
#ifndef BENCH_HEADER_SHA
#define BENCH_HEADER_SHA "unknown"
#endif
#ifndef BENCH_FLAGS
#define BENCH_FLAGS "unknown"   // the compiler flags, as the build passed them
#endif
#ifndef BENCH_OPT_FLAGS
#define BENCH_OPT_FLAGS "unknown"
#endif
#ifndef BENCH_ENGINE_STD
#define BENCH_ENGINE_STD "unknown"  // the -std= value the engine .cpp files are compiled with
#endif
#ifndef BENCH_LTO
#define BENCH_LTO 0
#endif
#ifndef BENCH_FASTMATH
#define BENCH_FASTMATH "off"    // off, engine (the engine .cpp files only) or all
#endif

#ifndef BENCH_SCENARIOS
#if BENCH_VOICE == BENCH_KS
#define BENCH_SCENARIOS BENCH_TOGETHER
#elif BENCH_VOICE == BENCH_FM_KS
#define BENCH_SCENARIOS (BENCH_SWEEP | BENCH_TOGETHER | BENCH_TOGETHER_ALT | BENCH_TYPECHANGE)
#elif BENCH_FX != BENCH_NONE
#define BENCH_SCENARIOS (BENCH_SWEEP | BENCH_TAIL)
#else
#define BENCH_SCENARIOS (BENCH_SWEEP | BENCH_BURST)
#endif
#endif

// ---------------------------------------------------------------------------
// 2. The Instrument
//
// What Bench needs from the engine, in one type, so that the same harness
// times engine v2 and the submitted engine:
//
//   block_length, kinds        mono samples per block, number of voice types
//   note_on(note, vel, kind)   as Synth
//   note_off(note, kind)       as Synth
//   render(out)                the timed call: block_length stereo frames, 16-bit
//   sounding()                 slots that hold a note
//   last_block(), last_length  the block just rendered, as sample_t, before
//                              the conversion to 16 bits
//   setup()                    called once, outside the audio context
//   describe(line), sizes(line)

#include "constants.h"

namespace bench {
class Line;
}

#if BENCH_ENGINE == 2

#include "synth.h"
#if BENCH_VOICE == BENCH_KS || BENCH_VOICE == BENCH_FM_KS
#include "karplus_strong.h"
#endif

namespace bench {

#if BENCH_ENV == BENCH_RAMP
template <std::size_t BL> using Env = ADSR_Ramp<BL>;
constexpr const char* env_name{"Ramp"};
#else
template <std::size_t BL> using Env = ADSR_LI<BL>;
constexpr const char* env_name{"LI"};
#endif

// Called through a pointer to this base class by VirtualFMVoice.
struct BlockRenderer {
    virtual void render_block(sample_t* out) = 0;
};

// FMVoice whose render() goes through one virtual call per block. It differs
// from FMVoice in nothing else, so the difference between a Synth of each
// is the cost of the dispatch alone. The call is made through a pointer that
// is a data member, and there is a second class derived from BlockRenderer
// (Silence, below), so the compiler cannot replace the virtual call by a
// direct one.
template <std::size_t BL, template <std::size_t> class E>
struct VirtualFMVoice: BlockRenderer {
    static constexpr std::size_t block_length = BL;

    FMVoice<BL, E> voice{};
    BlockRenderer* self{this};

    VirtualFMVoice() = default;
    VirtualFMVoice(const VirtualFMVoice& other): BlockRenderer{}, voice{other.voice}, self{this} {}
    VirtualFMVoice& operator=(const VirtualFMVoice& other) { voice = other.voice; return *this; }

    void note_on(int note, int velocity) { voice.note_on(note, velocity); }
    void note_off() { voice.note_off(); }
    void render(sample_t* out) { self->render_block(out); }
    bool active() const { return voice.active(); }
    sample_t level() const { return voice.level(); }

    void render_block(sample_t* out) override { voice.render(out); }
};

template <std::size_t BL>
struct Silence: BlockRenderer {
    void render_block(sample_t* out) override { std::fill_n(out, BL, sample_t{0}); }
};

#if BENCH_VOICE == BENCH_FM_VIRTUAL
// The class has to exist in the program to count as a possible target of the
// virtual call.
template struct Silence<BENCH_BL>;
#endif

struct Instrument {
    static constexpr std::size_t block_length{BENCH_BL};
    static constexpr const char* engine{"v2"};

#if BENCH_VOICE == BENCH_FM
    using First = FMVoice<block_length, Env>;
    using SynthType = Synth<First>;
    static constexpr const char* voice_name{"FM"};
#elif BENCH_VOICE == BENCH_SIMPLE
    using First = SimpleVoice<block_length, Env>;
    using SynthType = Synth<First>;
    static constexpr const char* voice_name{"Simple"};
#elif BENCH_VOICE == BENCH_KS
    using First = KarplusStrongVoice<block_length>;
    using SynthType = Synth<First>;
    static constexpr const char* voice_name{"KS"};
#elif BENCH_VOICE == BENCH_FM_KS
    using First = FMVoice<block_length, Env>;
    using SynthType = Synth<First, KarplusStrongVoice<block_length>>;
    static constexpr const char* voice_name{"FM+KS"};
#elif BENCH_VOICE == BENCH_FM_VIRTUAL
    using First = VirtualFMVoice<block_length, Env>;
    using SynthType = Synth<First>;
    static constexpr const char* voice_name{"FM-virtual"};
#else
#error "unknown BENCH_VOICE"
#endif

    static constexpr std::size_t kinds{SynthType::n_kinds};
    static constexpr std::size_t last_length{block_length};
    static constexpr bool has_envelope{BENCH_VOICE != BENCH_KS};

    SynthType synth{};
#if BENCH_FX & BENCH_DELAY
    Delay<block_length, BENCH_DELAY_LEN> delay{};
#endif
#if BENCH_FX & BENCH_REVERB
    Reverb<block_length> reverb{};
#endif

    void note_on(int note, int velocity, std::size_t kind) { synth.note_on(note, velocity, kind); }
    void note_off(int note, std::size_t kind) { synth.note_off(note, kind); }

    // The timed call.
    void render(int16_t* out) {
#if BENCH_FX == BENCH_NONE
        synth(out);
#elif BENCH_FX == BENCH_DELAY
        synth(out, delay);
#elif BENCH_FX == BENCH_REVERB
        synth(out, reverb);
#else
        synth(out, delay, reverb);
#endif
    }

    unsigned sounding() const {
        unsigned n{0};
        for (const auto& slot : synth.slots)
            n += (slot.note != -1) ? 1u : 0u;
        return n;
    }

    const sample_t* last_block() const { return synth.mix_buffer.data(); }

    // Scenario audio. The voice that has just been given `note` becomes a
    // pure sine (pure = true) or gets its normal sound again. A SimpleVoice
    // is a sine as it is. An FMVoice is one when its modulation index is 0:
    // the modulator and its envelope are still computed, so the voice costs
    // what every other FM voice costs.
    static constexpr bool can_play_tones{BENCH_VOICE == BENCH_FM || BENCH_VOICE == BENCH_SIMPLE};
    void pure_tone(int note, bool pure) {
#if BENCH_VOICE == BENCH_FM
        for (std::size_t i{0}; i < synth.slots.size(); ++i)
            if (synth.slots[i].note == note && synth.slots[i].held)
                synth.voices[i].fm_index = pure ? sample_t{0} : normal_fm_index;
#else
        (void)note; (void)pure;
#endif
    }
#if BENCH_VOICE == BENCH_FM
    sample_t normal_fm_index{1};
#endif

    void setup() {
#if BENCH_VOICE == BENCH_FM
        normal_fm_index = synth.voices[0].fm_index;
#endif
#if BENCH_ZERO_AD
#if BENCH_VOICE == BENCH_FM || BENCH_VOICE == BENCH_FM_KS
        First::carrier_shape.set(sample_t(0), sample_t(0), sample_t(0.8), sample_t(1.5));
        First::modulator_shape.set(sample_t(0), sample_t(0), sample_t(0.7), sample_t(0.3));
#elif BENCH_VOICE == BENCH_SIMPLE
        First::shape.set(sample_t(0), sample_t(0), sample_t(0.8), sample_t(1.5));
#else
#error "BENCH_ZERO_AD needs BENCH_VOICE = BENCH_FM, BENCH_FM_KS or BENCH_SIMPLE"
#endif
#endif
    }

    // 1 if effect_quiet() of the engine that was compiled replaces small
    // values by zero, 0 if it has been made the identity.
    static unsigned quiet() { return effect_quiet(sample_t(1e-30)) == sample_t{0} ? 1u : 0u; }

    static constexpr std::size_t size_of_synth{sizeof(SynthType)};
    static constexpr std::size_t size_of_fx{0
#if BENCH_FX & BENCH_DELAY
        + sizeof(Delay<block_length, BENCH_DELAY_LEN>)
#endif
#if BENCH_FX & BENCH_REVERB
        + sizeof(Reverb<block_length>)
#endif
    };
};

}   // namespace bench

#elif BENCH_ENGINE == 1

// The submitted engine. Its Synth has one voice type, no effects, takes the
// sample rate in its constructor and keeps the note of a voice in the voice.
// The project has to define ticks_by_far().
#include "synth.h"
#include "voice.h"

#if BENCH_FX != BENCH_NONE || BENCH_ENV != BENCH_LI || BENCH_ZERO_AD
#error "the submitted engine has one envelope and no effects"
#endif

namespace bench {

constexpr const char* env_name{"LI"};

struct Instrument {
    static constexpr std::size_t block_length{BENCH_BL};
    static constexpr const char* engine{"v1"};

#if BENCH_VOICE == BENCH_FM
    using First = FMVoice<block_length>;
    static constexpr const char* voice_name{"FM"};
#elif BENCH_VOICE == BENCH_SIMPLE
    using First = SimpleVoice<block_length>;
    static constexpr const char* voice_name{"Simple"};
#else
#error "the submitted engine has the voices FM and Simple"
#endif
    using SynthType = Synth<First>;

    static constexpr std::size_t kinds{1};
    static constexpr std::size_t last_length{2 * block_length};     // v1 mixes in stereo
    static constexpr bool has_envelope{true};

    SynthType synth{sample_rate};

    void note_on(int note, int velocity, std::size_t) { synth.note_on(note, velocity); }
    void note_off(int note, std::size_t) { synth.note_off(note); }

    // The timed call.
    void render(int16_t* out) { synth(out); }

    unsigned sounding() const {
        unsigned n{0};
        for (const auto& voice : synth.voices)
            n += (voice.current_note != -1) ? 1u : 0u;
        return n;
    }

    const sample_t* last_block() const { return synth.conversion_buffer.data(); }

    static constexpr bool can_play_tones{false};
    void pure_tone(int, bool) {}

    void setup() {}

    static unsigned quiet() { return 0; }

    static constexpr std::size_t size_of_synth{sizeof(SynthType)};
    static constexpr std::size_t size_of_fx{0};
};

}   // namespace bench

#else
#error "BENCH_ENGINE must be 1 or 2"
#endif

namespace bench {

// ---------------------------------------------------------------------------
// 3. Output format
//
// Every line is
//     SB1 <type> key=value key=value ... *hh
// where hh is the exclusive-or of all the characters before the '*', as two
// hexadecimal digits. A value that contains a space is written in double
// quotes. Lines that do not start with "SB1 " are not from the bench.
//
//   H1..H7   the configuration, printed once at start
//   W        statistics of one window of blocks
//   B        the histogram of that window (same w=)
//   X        its largest values and the blocks in which they occurred
//   T        raw values, one per block, from the start of the window w=
//   O        the free-running 3 s window of the submitted firmware
//   (W also carries over, late, lag, miss and xrun: see the top of the file)
//   E        one run of one scenario has ended
//   D        everything has ended; repeated every 10 s

constexpr unsigned format_version{2};
constexpr std::size_t line_capacity{768};

class Line {
public:
    explicit Line(const char* type) {
        text("SB1 ");
        text(type);
    }

    template <typename T, typename = std::enable_if_t<std::is_integral_v<T>>>
    [[gnu::noinline]] Line& add(const char* key, T value) {
        open(key);
        return number(static_cast<uint64_t>(value));
    }

    [[gnu::noinline]] Line& add(const char* key, const char* value) {
        open(key);
        const bool quote{value[0] == '\0' || std::strchr(value, ' ') != nullptr};
        if (quote)
            put('"');
        for (const char* c{value}; *c != '\0'; ++c)
            put(*c == '"' ? '\'' : *c);
        if (quote)
            put('"');
        return *this;
    }

    Line& add_hex(const char* key, uint32_t value) {
        open(key);
        text("0x");
        for (int shift{28}; shift >= 0; shift -= 4)
            put(digit((value >> shift) & 0xFu));
        return *this;
    }

    // For lists: open(key), then number() and put(',') in turns.
    [[gnu::noinline]] Line& open(const char* key) {
        put(' ');
        text(key);
        put('=');
        return *this;
    }

    [[gnu::noinline]] Line& number(uint64_t value) {
        char digits[20];
        std::size_t n{0};
        do {
            digits[n++] = static_cast<char>('0' + value % 10);
            value /= 10;
        } while (value != 0);
        while (n > 0)
            put(digits[--n]);
        return *this;
    }

    Line& put(char c) {
        if (length < line_capacity - 6)     // room for " *hh\r\n"
            buffer[length++] = c;
        return *this;
    }

    [[gnu::noinline]] Line& text(const char* s) {
        for (; *s != '\0'; ++s)
            put(*s);
        return *this;
    }

    // Appends the checksum and the end of the line and gives the line to the
    // output of the port.
    template <typename Port>
    void send() {
        uint8_t sum{0};
        for (std::size_t i{0}; i < length; ++i)
            sum = static_cast<uint8_t>(sum ^ static_cast<uint8_t>(buffer[i]));
        buffer[length++] = ' ';
        buffer[length++] = '*';
        buffer[length++] = digit(sum >> 4);
        buffer[length++] = digit(sum & 0xFu);
        buffer[length++] = '\r';
        buffer[length++] = '\n';
        Port::write(buffer, length);
    }

private:
    static char digit(unsigned v) { return static_cast<char>(v < 10 ? '0' + v : 'A' + (v - 10)); }

    char buffer[line_capacity];
    std::size_t length{0};
};

// ---------------------------------------------------------------------------
// 4. Statistics of one window

constexpr std::size_t hist_bins{32};
constexpr std::size_t pilot_length{64};
constexpr std::size_t top_length{8};

enum class RecordType : uint8_t { window, end, old_window };

struct Window {
    RecordType type{RecordType::window};
    uint8_t scenario{0};            // bit number in BENCH_SCENARIOS
    uint8_t rep{0};
    uint8_t act_min{255}, act_max{0};   // slots that held a note, read from the engine
    uint8_t hist_shift{0};          // width of a histogram bin is 1 << hist_shift cycles
    uint16_t step{0};               // number of the phase in the scenario
    uint16_t held{0};               // notes held according to the schedule
    int16_t note{-1};               // first note of the last note-on of the scenario
    const char* label{""};
    uint32_t seq{0};                // number of the window since start
    uint32_t first_block{0};        // number of its first block since start

    // The timed call, in cycles.
    uint32_t count{0}, min{UINT32_MAX}, max{0}, max_block{0};
    uint64_t sum{0}, sumsq{0};

    // Cycles from the start of one timed call to the start of the next.
    uint32_t per_min{UINT32_MAX}, per_max{0};
    uint64_t per_sum{0};

    uint32_t over{0};               // blocks that took longer than the nominal period
    uint32_t late{0};               // blocks that started more than Port::late_limit after the previous one
    uint32_t xrun{0};               // underrun events reported by the audio driver (Port::xruns)
    uint32_t lag_max{0};            // largest Port::lag() at the end of a timed call
    uint32_t miss{0};               // times the hardware sent data that were not ready (Port::misses)
    uint32_t overhead_max{0};       // most cycles one call of block() spent outside the timed call

    // Blocks during which a handler counted by the port ran, and the cycles
    // it took; then the statistics of the other blocks alone.
    uint32_t pre{0}, pre_cyc{0};
    uint32_t clean_count{0}, clean_max{0};
    uint64_t clean_sum{0};

    // Samples of the rendered blocks that were denormal numbers, and that
    // were not zero.
    uint32_t den{0}, nz{0};

    // Note events applied in the window (outside the timed call), and the
    // cycles of the block boundary with the most expensive ones.
    uint32_t events{0}, events_max{0};

    // Histogram of the timed call: bin i counts the values in
    // [hist_low + i * width, hist_low + (i + 1) * width).
    uint32_t hist_low{0}, hist_under{0}, hist_over{0};
    std::array<uint32_t, hist_bins> hist{};

    // The largest values, in falling order, and their blocks.
    std::array<uint32_t, top_length> top_value{}, top_block{};
};

// Accumulates one window. The first pilot_length values are kept; from their
// range the origin and the bin width of the histogram are chosen, so that the
// range lies in the middle of the histogram with one and a half times its
// width free on each side. A window shorter than the pilot is binned when it
// is closed.
class Accumulator {
public:
    Window w{};

    void open(const Window& identification) { w = identification; }

    void add(uint32_t elapsed, uint32_t block) {
        if (elapsed < w.min)
            w.min = elapsed;
        if (elapsed > w.max) {
            w.max = elapsed;
            w.max_block = block;
        }
        w.sum += elapsed;
        w.sumsq += static_cast<uint64_t>(elapsed) * elapsed;

        if (elapsed > w.top_value[top_length - 1] || w.count < top_length) {
            std::size_t i{top_length - 1};
            for (; i > 0 && w.top_value[i - 1] < elapsed; --i) {
                w.top_value[i] = w.top_value[i - 1];
                w.top_block[i] = w.top_block[i - 1];
            }
            w.top_value[i] = elapsed;
            w.top_block[i] = block;
        }

        if (w.count < pilot_length) {
            pilot[w.count] = elapsed;
            if (w.count + 1 == pilot_length)
                place_histogram(pilot_length);
        } else {
            bin(elapsed);
        }
        ++w.count;
    }

    void close() {
        if (w.count < pilot_length)
            place_histogram(w.count);
    }

private:
    std::array<uint32_t, pilot_length> pilot{};

    void bin(uint32_t elapsed) {
        if (elapsed < w.hist_low) {
            ++w.hist_under;
            return;
        }
        const uint32_t i{(elapsed - w.hist_low) >> w.hist_shift};
        if (i < hist_bins)
            ++w.hist[i];
        else
            ++w.hist_over;
    }

    void place_histogram(std::size_t n) {
        if (n == 0)
            return;
        uint32_t low{pilot[0]}, high{pilot[0]};
        for (std::size_t i{1}; i < n; ++i) {
            low = pilot[i] < low ? pilot[i] : low;
            high = pilot[i] > high ? pilot[i] : high;
        }
        const uint32_t range{high - low};

        uint8_t shift{0};
        while (shift < 24 && (static_cast<uint64_t>(hist_bins) << shift) < 4ull * range + hist_bins)
            ++shift;
        const uint32_t width{uint32_t{1} << shift};
        const uint32_t margin{(static_cast<uint32_t>(hist_bins) * width - range) / 2};
        const uint32_t origin{low > margin ? low - margin : 0};

        w.hist_shift = shift;
        w.hist_low = origin & ~(width - 1);
        for (std::size_t i{0}; i < n; ++i)
            bin(pilot[i]);
    }
};

// ---------------------------------------------------------------------------
// 5. Scenarios
//
// A scenario is a list of phases. A phase starts with an action (start notes,
// release all notes, or nothing), lasts a fixed time and is either a window,
// whose blocks are counted and reported under the label of the phase, or a
// pause. Times are given in milliseconds and are converted to blocks, so the
// windows have the same duration for every block length.
//
// The phases are not stored. phase_at() computes phase i of a scenario from
// i, and returns false when the scenario has ended.

enum class Act : uint8_t { none, on, off_all };

struct Phase {
    Act act{Act::none};
    uint8_t count{0};               // notes started by Act::on
    uint8_t kinds{0};               // 0: first voice type, 1: last, 2: alternating
    uint8_t base{48};               // pitch of the first started note
    uint8_t interval{2};            // pitch difference between two started notes; 0: all the same
    bool trace{false};              // start a raw trace with this phase
    uint8_t velocity{100};          // velocity of the started notes
    uint8_t voicing{0};             // scenario audio. 1: pure tones; 2: the load, on notes of its own
    const char* label{nullptr};     // nullptr: a pause
    uint32_t ms{0};
};

constexpr unsigned slots{SYNTH_N_VOICES};
constexpr std::size_t scenario_count{8};
constexpr const char* scenario_names[scenario_count]{
    "sweep", "burst", "together", "together_alt", "typechange", "tail", "long", "audio"};

// Notes of a row of started notes. With up to 40 slots they are two
// semitones apart, as in the submitted measurement (48, 50, ...). With more
// slots that would leave the MIDI range (and, in SimpleVoice, the wavetable),
// so the notes are then one semitone apart and start at 24; after 100 notes
// the row starts again 100 semitones lower, so with more than 100 slots some
// notes sound twice. The engine gives every note-on a slot of its own, and
// a note-off releases every slot that holds the note, so the number of
// sounding voices is not changed by that (act_min and act_max report it).
static_assert(slots <= 250, "the schedules count the notes of a phase in 8 bits");
constexpr unsigned row_base{slots <= 40 ? 48u : 24u};
constexpr unsigned row_interval{slots <= 40 ? 2u : 1u};
constexpr unsigned row_span{100};
constexpr unsigned row_note(unsigned k) { return row_base + row_interval * (slots <= 40 ? k : k % row_span); }
constexpr unsigned wrapped(unsigned note) { return note > 127 ? 28 + (note - 128) % row_span : note; }

inline Phase pause(uint32_t ms) {
    Phase p{};
    p.ms = ms;
    return p;
}

inline Phase window(const char* label, uint32_t ms) {
    Phase p{};
    p.label = label;
    p.ms = ms;
    return p;
}

inline Phase start(const char* label, uint32_t ms, unsigned count, unsigned base, unsigned interval,
                   unsigned kinds = 0, bool trace = true) {
    Phase p{};
    p.act = Act::on;
    p.count = static_cast<uint8_t>(count);
    p.base = static_cast<uint8_t>(base);
    p.interval = static_cast<uint8_t>(interval);
    p.kinds = static_cast<uint8_t>(kinds);
    p.trace = trace;
    p.label = label;
    p.ms = ms;
    return p;
}

inline Phase release(const char* label, uint32_t ms, bool trace = false) {
    Phase p{};
    p.act = Act::off_all;
    p.trace = trace;
    p.label = label;
    p.ms = ms;
    return p;
}

// Time after which every released voice is silent: the release of the FM
// carrier takes 1.5 s; a released string is silent after about 0.1 s.
constexpr uint32_t silence_ms_envelope{1700};
constexpr uint32_t silence_ms_string{400};

// sweep: the notes 48, 50, ... are added one at a time and held, as in the
// submitted measurement. For every number of notes: T, the 0.7 s after the
// note-on, in which the envelopes move, and S, 3 s that begin 0.8 s after
// the note-on. Then all notes are released: R, 1.5 s. I0 and I1 are windows
// with no note.
inline bool sweep(unsigned i, Phase& p) {
    if (i == 0) {
        p = window("I0", 1000);
        return true;
    }
    --i;
    if (i < 3 * slots) {
        const unsigned k{i / 3};
        switch (i % 3) {
            case 0: p = start("T", 700, 1, row_note(k), row_interval); break;
            case 1: p = pause(100); break;
            default: p = window("S", 3000); break;
        }
        return true;
    }
    i -= 3 * slots;
    switch (i) {
        case 0: p = release("R", 1500); return true;
        case 1: p = pause(500); return true;
        case 2: p = window("I1", 500); return true;
        default: return false;
    }
}

// burst: the worst cases. All slots are started in one block (T, then S);
// all are released in one block (R); 0.3 s later, while all of them still
// sound, as many new notes arrive in one block (X): every slot fades for
// 512 samples and then all of them start the new note in the same call of
// the engine. S2 and R2 follow.
inline bool burst(unsigned i, Phase& p) {
    switch (i) {
        case 0: p = window("I0", 500); return true;
        case 1: p = start("T", 700, slots, row_base, row_interval); return true;
        case 2: p = window("S", 1000); return true;
        case 3: p = release("R", 300, true); return true;
        case 4: p = start("X", 700, slots, row_base + 1, row_interval); return true;
        case 5: p = window("S2", 1000); return true;
        case 6: p = release("R2", 1600); return true;
        case 7: p = pause(400); return true;
        default: return false;
    }
}

// together: n = 1 .. slots notes of the same pitch are started in one block,
// for the pitches 33, 57, 81 and 105. F is the first 20 ms (the first period
// of the lowest string), G the next 100 ms, R the 50 ms after the release.
// For the plucked string, which is silent soon after a high note, adding
// notes one at a time cannot be used.
inline bool together(unsigned i, Phase& p, unsigned kinds, uint32_t silence_ms) {
    constexpr unsigned pitches[4]{33, 57, 81, 105};
    const unsigned q{i / 4};
    if (q >= 4 * slots)
        return false;
    const unsigned pitch{pitches[q / slots]};
    const unsigned n{q % slots + 1};
    switch (i % 4) {
        case 0: p = start("F", 20, n, pitch, 0, kinds); break;
        case 1: p = window("G", 100); break;
        case 2: p = release("R", 50); break;
        default: p = pause(silence_ms); break;
    }
    return true;
}

// typechange, for a Synth with two voice types (a: the first, b: the last).
// All slots are started with one type and released; 10 ms later, while they
// still sound, k notes of the other type arrive, k = 1 and k = slots. The
// window (40 ms) contains the fade of 512 samples and the block in which the
// slots change their type and start. The same with notes of the same type is
// the control. Labels: from, to, k; e.g., AB1 is a to b, one slot.
inline bool typechange(unsigned i, Phase& p, uint32_t silence_ms, bool trace) {
    struct Variant {
        const char* label;
        uint8_t from, to;
        bool all;
    };
    constexpr Variant variants[8]{
        {"AB1", 0, 1, false}, {"ABN", 0, 1, true}, {"BA1", 1, 0, false}, {"BAN", 1, 0, true},
        {"AA1", 0, 0, false}, {"AAN", 0, 0, true}, {"BB1", 1, 1, false}, {"BBN", 1, 1, true}};
    const unsigned v{i / 4};
    if (v >= 8)
        return false;
    const Variant& variant{variants[v]};
    switch (i % 4) {
        case 0:
            p = start(nullptr, 300, slots, row_base, row_interval, variant.from, false);
            break;
        case 1:
            p = release(nullptr, 10);
            break;
        case 2:
            p = start(variant.label, 40, variant.all ? slots : 1, 72, 1, variant.to, trace);
            break;
        default:
            p = release(nullptr, silence_ms);
            break;
    }
    return true;
}

// tail: a chord of three notes for 1 s (C), then silence for 40 s: R (0 to
// 5 s after the release), N (5 to 10 s), D1 .. D6 (10 to 40 s in windows of
// 5 s). With an effect, the tail decays through these windows; den= and nz=
// say in which of them the output consisted of denormal numbers, of exact
// zeros or of normal numbers.
inline bool tail(unsigned i, Phase& p) {
    constexpr const char* labels[8]{"R", "N", "D1", "D2", "D3", "D4", "D5", "D6"};
    if (i == 0) {
        p = start("C", 1000, 3, 60, 4);
        return true;
    }
    if (i == 1) {
        p = release(labels[0], 5000);
        return true;
    }
    if (i < 9) {
        p = window(labels[i - 1], 5000);
        return true;
    }
    return false;
}

// long: BENCH_LONG_N notes are held for BENCH_LONG_S seconds, reported in
// windows of 60 s.
inline bool long_run(unsigned i, Phase& p) {
    const unsigned minutes{BENCH_LONG_S / 60};
    if (i == 0) {
        p = start("T", 1000, BENCH_LONG_N, row_base, row_interval);
        return true;
    }
    if (i <= minutes) {
        p = window("L", 60000);
        return true;
    }
    if (i == minutes + 1) {
        p = release("R", 1600);
        return true;
    }
    if (i == minutes + 2) {
        p = pause(400);
        return true;
    }
    return false;
}

// audio: the test signal for a recording of the line output (host script
// audio_check.py). For n = BENCH_AUDIO_FROM .. slots:
//   A0  1 s    BENCH_AUDIO_TONES pure sine voices are started (velocity 127,
//              notes 69, 76, 83: 440, 659.3 and 987.8 Hz) and reach their
//              sustain level;
//   A1  1 s    n - BENCH_AUDIO_TONES more voices are started in one block,
//              with velocity 0. Their gain is 0, so they are silent, but the
//              engine computes them like any other voice: the gain is one
//              factor of the oscillator output and nothing in the voice
//              depends on it. This is the load;
//   A   BENCH_AUDIO_S seconds, in windows of at most 60 s: all n held;
//   then all are released, and 2.5 s pass (1.5 s of release, 1 s of silence)
//   before the next step.
// The recording therefore holds one stretch of stationary sines per number
// of voices, separated by silence, and any block that is repeated, dropped
// or late is a break in a sine.
constexpr unsigned tone_notes[3]{69, 76, 83};

// Note of the i-th load voice: 12, 13, ... without the range of the tones
// (69 to 83); after 101 notes (the last is 127) they start again at 12.
constexpr unsigned load_note(unsigned i) {
    constexpr unsigned below{tone_notes[0] - 12};
    const unsigned k{i % (below + 44)};
    return k < below ? 12 + k : 84 + (k - below);
}
static_assert(load_note(56) == 68 && load_note(57) == 84 && load_note(100) == 127 && load_note(101) == 12);

inline bool audio(unsigned i, Phase& p) {
    constexpr unsigned tones{BENCH_AUDIO_TONES};
    constexpr unsigned first{BENCH_AUDIO_FROM};
    static_assert(tones >= 1 && tones <= 3, "BENCH_AUDIO_TONES must be 1, 2 or 3");
    static_assert(first >= tones, "BENCH_AUDIO_FROM must be at least BENCH_AUDIO_TONES");
    constexpr unsigned chunks{(BENCH_AUDIO_S + 59) / 60};
    constexpr unsigned per_step{3 + chunks};
    const unsigned n{first + i / per_step};
    if (n > slots)
        return false;
    const unsigned k{i % per_step};
    if (k == 0) {
        p = start("A0", 1000, tones, tone_notes[0], tone_notes[1] - tone_notes[0], 0, false);
        p.velocity = 127;
        p.voicing = 1;
    } else if (k == 1) {
        p = start("A1", 1000, n - tones, 0, 0, 0, true);
        p.velocity = 0;
        p.voicing = 2;
    } else if (k < 2 + chunks) {
        const uint32_t done{(k - 2) * 60u};
        p = window("A", (BENCH_AUDIO_S - done > 60u ? 60u : BENCH_AUDIO_S - done) * 1000u);
    } else {
        p = release(nullptr, 2500);
    }
    return true;
}

inline bool phase_at(unsigned scenario, unsigned i, unsigned rep, Phase& p) {
    const bool envelopes{Instrument::has_envelope};
    const uint32_t silence_ms{envelopes ? silence_ms_envelope : silence_ms_string};
    switch (scenario) {
        case 0: return sweep(i, p);
        case 1: return burst(i, p);
        case 2: return together(i, p, 1, Instrument::kinds > 1 ? silence_ms_string : silence_ms);
        case 3: return together(i, p, 2, silence_ms);
        case 4: return typechange(i, p, silence_ms, rep < 2);
        case 5: return tail(i, p);
        case 6: return long_run(i, p);
        case 7: return audio(i, p);
        default: return false;
    }
}

inline unsigned repetitions(unsigned scenario) {
    return scenario == 4 ? BENCH_TC_REPS : (scenario >= 6 ? 1 : BENCH_REPS);
}

// ---------------------------------------------------------------------------
// 6. Bench
//
// Port: what the board provides, as static members of one type.
//
//   board, cpu, counter, rtos      names for the header
//   cycles()                       free-running 32-bit cycle counter
//   cpu_hz()                       its frequency
//   write(text, length)            blocking output; called from poll() and begin() only
//   irq_mask(), irq_unmask()       used only with BENCH_IRQMASK = 1
//   preempt_count(), preempt_cycles()
//                                  entries of, and cycles spent in, the handlers
//                                  that can interrupt the audio context; 0 if
//                                  the board cannot count them
//   xruns()                        underrun events the audio driver reports; 0 if it reports none
//   late_limit(budget)             cycles between the starts of two blocks from which
//                                  on the second one counts as late
//   lag(out)                       called when the block `out` has been rendered: how
//                                  far the output hardware had advanced by then
//   lag_limit()                    value of lag() from which on the hardware has sent
//                                  data that were not rendered in time
//   lag_unit                       name of the unit of lag(), for the header
//   misses()                       times the hardware sent such data, counted by the port
//   describe(line)                 fields of the header line H6
//   status(line)                   fields added to every E line (stack, heap)

template <typename Port, typename Inst = Instrument>
class Bench {
public:
    static constexpr std::size_t BL{Inst::block_length};
    static constexpr uint32_t sample_rate_hz{48000};

    Inst instrument{};

    // Prints the header and starts the schedule. Call once, outside the
    // audio interrupt, before the first call of block() that is to count.
    void begin() {
        instrument.setup();

        budget = static_cast<uint32_t>(static_cast<uint64_t>(Port::cpu_hz()) * BL / sample_rate_hz);
        late_limit = Port::late_limit(budget);
        old_window_blocks = blocks_of(3000);

        // Cost of reading the counter twice, and of the bookkeeping of one
        // block (it is outside the timed call, but it is a part of the load).
        uint32_t timer_overhead{UINT32_MAX}, stats_overhead{UINT32_MAX};
        for (int i{0}; i < 16; ++i) {
            const uint32_t t0{Port::cycles()};
            const uint32_t t1{Port::cycles()};
            timer_overhead = (t1 - t0) < timer_overhead ? (t1 - t0) : timer_overhead;
        }
        Accumulator probe{};
        for (uint32_t i{0}; i < 2 * pilot_length; ++i) {
            const uint32_t t0{Port::cycles()};
            probe.add(1000 + (i & 7u), i);
            const uint32_t t1{Port::cycles()};
            if (i >= pilot_length)
                stats_overhead = (t1 - t0) < stats_overhead ? (t1 - t0) : stats_overhead;
        }

        // Every line is built in a scope of its own, so that the lines do
        // not all take stack at the same time.
        {
            Line line{"H1"};
            line.add("fw", "synth-bench").add("fmt", format_version).add("id", BENCH_ID)
                .add("board", Port::board).add("cpu", Port::cpu).add("f_cpu", Port::cpu_hz())
                .add("counter", Port::counter).add("rtos", Port::rtos);
            line.template send<Port>();
        }
        {
            Line line{"H2"};
            line.add("engine", Inst::engine).add("engine_git", BENCH_ENGINE_GIT)
                .add("engine_sha", BENCH_ENGINE_SHA).add("wrapper_git", BENCH_WRAPPER_GIT)
                .add("bench_sha", BENCH_HEADER_SHA);
            line.template send<Port>();
        }
        {
            Line line{"H3"};
            line.add("cc", __VERSION__).add("cplusplus", static_cast<uint64_t>(__cplusplus))
                .add("strict", strict_ansi).add("optimize", optimize).add("optimize_size", optimize_size)
                .add("fast_math_macro", fast_math_macro).add("opt", BENCH_OPT_FLAGS)
                .add("engine_std", BENCH_ENGINE_STD).add("lto", BENCH_LTO).add("fastmath", BENCH_FASTMATH);
            line.template send<Port>();
        }
        {
            Line line{"H4"};
            line.add("flags", BENCH_FLAGS);
            line.template send<Port>();
        }
        {
            Line line{"H5"};
            line.add("voice", Inst::voice_name).add("env", Inst::has_envelope ? env_name : "none")
                .add("kinds", Inst::kinds).add("bl", BL).add("slots", slots)
                .add("sample_t", sizeof(sample_t) == 4 ? "float" : "double")
                .add("fx", fx_name).add("delay_len", (BENCH_FX & BENCH_DELAY) ? BENCH_DELAY_LEN : 0)
                .add("quiet", Inst::quiet()).add("zero_ad", BENCH_ZERO_AD)
                .add("fs_nominal", sample_rate_hz).add("budget", budget)
                .add("late_limit", late_limit).add("lag_unit", Port::lag_unit).add("lag_limit", Port::lag_limit())
                .add("headroom_ppm", static_cast<uint32_t>(headroom * sample_t(1e6) + sample_t(0.5)))
                .add("sizeof_synth", Inst::size_of_synth).add("sizeof_fx", Inst::size_of_fx)
                .add("sizeof_bench", sizeof(*this));
            line.template send<Port>();
        }
        {
            Line line{"H6"};
            Port::describe(line);
            line.template send<Port>();
        }
        {
            Line line{"H7"};
            line.open("scenarios");
            bool first{true};
            for (unsigned s{0}; s < scenario_count; ++s) {
                if ((static_cast<unsigned>(BENCH_SCENARIOS) >> s) & 1u) {
                    if (!first)
                        line.put(',');
                    line.text(scenario_names[s]);
                    first = false;
                }
            }
            if (first)
                line.text("none");
            line.add("reps", BENCH_REPS).add("tc_reps", BENCH_TC_REPS)
                .add("long_n", BENCH_LONG_N).add("long_s", BENCH_LONG_S)
                .add("audio_tones", BENCH_AUDIO_TONES).add("audio_from", BENCH_AUDIO_FROM)
                .add("audio_s", BENCH_AUDIO_S).add("settle_ms", settle_ms)
                .add("irqmask", BENCH_IRQMASK).add("old_window", BENCH_OLD_WINDOW)
                .add("trace_len", BENCH_TRACE_LEN).add("queue", BENCH_QUEUE)
                .add("print_below", BENCH_PRINT_BELOW)
                .add("hist_bins", hist_bins).add("pilot", pilot_length)
                .add("timer_ovh", timer_overhead).add("stats_ovh", stats_overhead);
            line.template send<Port>();
        }

        scenario = next_scenario(0);
        // The first blocks are rendered and timed, but belong to no window:
        // an audio driver with buffers of its own (ESP32-S3) is behind when
        // the first block is rendered, and catches up during this time.
        phase_left = blocks_of(settle_ms);
        finished.store(scenario >= scenario_count);
        started.store(true, std::memory_order_release);
    }

    // Renders one block: BL stereo frames, 16-bit. Call from the audio
    // context, in place of the call of the synthesizer. It is not inlined:
    // the firmware calls it from two places (the two halves of the DMA
    // buffer), and the timed code shall exist once in the program.
    [[gnu::noinline]] void block(int16_t* out) {
        if (!started.load(std::memory_order_relaxed) || finished.load(std::memory_order_relaxed)) {
            instrument.render(out);
            ++block_index;
            return;
        }

        const uint32_t entered{Port::cycles()};

        // The schedule: note events are applied here, before the timed call.
        if (phase_left == 0)
            advance();

        const uint32_t preempt_before{Port::preempt_count()};
        const uint32_t preempt_cycles_before{Port::preempt_cycles()};
#if BENCH_IRQMASK
        Port::irq_mask();
#endif
        const uint32_t t0{Port::cycles()};
        instrument.render(out);
        const uint32_t t1{Port::cycles()};
#if BENCH_IRQMASK
        Port::irq_unmask();
#endif
        // How far the output hardware has come, read right after the call.
        const uint32_t lag{Port::lag(out)};
        const uint32_t elapsed{t1 - t0};
        const uint32_t period{t0 - previous_start};
        const bool have_period{have_previous_start};
        previous_start = t0;
        have_previous_start = true;

        if (recording) {
            Window& w{current.w};
            current.add(elapsed, block_index);

            if (have_period && w.count > 1) {
                w.per_min = period < w.per_min ? period : w.per_min;
                w.per_max = period > w.per_max ? period : w.per_max;
                w.per_sum += period;
                w.late += period > late_limit ? 1u : 0u;
            }
            w.over += elapsed > budget ? 1u : 0u;
            w.lag_max = lag > w.lag_max ? lag : w.lag_max;

            const uint32_t preempted{Port::preempt_count() - preempt_before};
            if (preempted != 0) {
                ++w.pre;
                w.pre_cyc += Port::preempt_cycles() - preempt_cycles_before;
            } else {
                ++w.clean_count;
                w.clean_sum += elapsed;
                w.clean_max = elapsed > w.clean_max ? elapsed : w.clean_max;
            }

            const unsigned sounding{instrument.sounding()};
            w.act_min = sounding < w.act_min ? static_cast<uint8_t>(sounding) : w.act_min;
            w.act_max = sounding > w.act_max ? static_cast<uint8_t>(sounding) : w.act_max;

            count_samples(w);

            // Everything this call did except the timed call: the schedule,
            // the note events and the statistics above.
            const uint32_t overhead{(Port::cycles() - entered) - elapsed};
            w.overhead_max = overhead > w.overhead_max ? overhead : w.overhead_max;
        }

#if BENCH_TRACE_LEN > 0
        if (trace_state.load(std::memory_order_relaxed) == trace_capturing) {
            trace[trace_count++] = elapsed;
            if (trace_count == BENCH_TRACE_LEN)
                trace_state.store(trace_ready, std::memory_order_release);
        }
#endif

#if BENCH_OLD_WINDOW
        old.min = elapsed < old.min ? elapsed : old.min;
        old.max = elapsed > old.max ? elapsed : old.max;
        old.sum += elapsed;
        if (++old.count == old_window_blocks) {
            old.type = RecordType::old_window;
            old.act_max = static_cast<uint8_t>(instrument.sounding());
            old.first_block = block_index;
            push(old);
            old = Window{};
        }
#endif

#if BENCH_PRINT_BELOW > 0
        print_allowed.store(instrument.sounding() < BENCH_PRINT_BELOW, std::memory_order_relaxed);
#endif

        --phase_left;
        ++block_index;
    }

    // Prints at most one line. Call again and again from the main loop or
    // from a task of low priority, never from the audio context.
    void poll() {
        if (!started.load(std::memory_order_acquire))
            return;

#if BENCH_PRINT_BELOW > 0
        if (!print_allowed.load(std::memory_order_relaxed) && !finished.load(std::memory_order_acquire))
            return;
#endif

        if (print_stage != 0) {
            const Window& w{queue[tail_index.load(std::memory_order_relaxed) % BENCH_QUEUE]};
            if (print_stage == 1)
                print_histogram(w);
            else
                print_top(w);
            if (++print_stage == 3) {
                print_stage = 0;
                tail_index.fetch_add(1, std::memory_order_release);
            }
            return;
        }

#if BENCH_TRACE_LEN > 0
        if (trace_state.load(std::memory_order_acquire) == trace_ready) {
            print_trace_line();
            return;
        }
#endif

        const uint32_t tail_now{tail_index.load(std::memory_order_relaxed)};
        if (tail_now != head_index.load(std::memory_order_acquire)) {
            const Window& w{queue[tail_now % BENCH_QUEUE]};
            switch (w.type) {
                case RecordType::window:
                    print_window(w);
                    print_stage = 1;
                    return;
                case RecordType::end:
                    print_end(w);
                    break;
                case RecordType::old_window:
                    print_old(w);
                    break;
            }
            tail_index.fetch_add(1, std::memory_order_release);
            return;
        }

        if (finished.load(std::memory_order_acquire)) {
            const uint32_t now{block_index};
            if (!done_printed || now - done_block >= blocks_of(10000)) {
                Line d{"D"};
                d.add("done", 1).add("windows", window_seq).add("dropped", dropped.load())
                 .add("trace_skipped", trace_skipped.load()).add("blocks", now);
                d.template send<Port>();
                done_printed = true;
                done_block = now;
            }
        }
    }

    bool done() const { return done_printed; }

private:
    static constexpr uint32_t trace_idle{0}, trace_capturing{1}, trace_ready{2};
    static constexpr uint32_t settle_ms{250};

#if (BENCH_SCENARIOS) & BENCH_AUDIO
    static_assert(Inst::can_play_tones,
                  "the scenario audio needs engine v2 and BENCH_VOICE = FM or SIMPLE");
#endif

#ifdef __STRICT_ANSI__
    static constexpr uint64_t strict_ansi{1};
#else
    static constexpr uint64_t strict_ansi{0};
#endif
#ifdef __OPTIMIZE__
    static constexpr uint64_t optimize{1};
#else
    static constexpr uint64_t optimize{0};
#endif
#ifdef __OPTIMIZE_SIZE__
    static constexpr uint64_t optimize_size{1};
#else
    static constexpr uint64_t optimize_size{0};
#endif
#ifdef __FAST_MATH__
    static constexpr uint64_t fast_math_macro{1};
#else
    static constexpr uint64_t fast_math_macro{0};
#endif

#if BENCH_FX == BENCH_NONE
    static constexpr const char* fx_name{"none"};
#elif BENCH_FX == BENCH_DELAY
    static constexpr const char* fx_name{"delay"};
#elif BENCH_FX == BENCH_REVERB
    static constexpr const char* fx_name{"reverb"};
#else
    static constexpr const char* fx_name{"delay+reverb"};
#endif

    struct Held {
        uint8_t note, kind;
    };

    // ---- state of the audio context ----
    uint32_t budget{0}, late_limit{0}, old_window_blocks{0};
    uint32_t block_index{0};
    uint32_t previous_start{0};
    bool have_previous_start{false};

    unsigned scenario{0}, rep{0}, phase_index{0};
    uint32_t phase_left{0};
    bool recording{false};
    uint32_t window_seq{0}, windows_in_run{0};
    int16_t last_base{-1};
    uint32_t xruns_at_open{0}, misses_at_open{0};

    std::array<Held, 2 * slots> held{};
    unsigned held_count{0};

    Accumulator current{};
    Window old{};

    // ---- shared between the two contexts ----
    // Finished windows wait here to be printed. One writer (the audio
    // context) and one reader (poll).
    std::array<Window, BENCH_QUEUE> queue{};
    std::atomic<uint32_t> head_index{0}, tail_index{0};
    std::atomic<uint32_t> dropped{0}, trace_skipped{0};
    std::atomic<bool> started{false}, finished{false};
    std::atomic<bool> print_allowed{true};

#if BENCH_TRACE_LEN > 0
    std::array<uint32_t, BENCH_TRACE_LEN> trace{};
    std::atomic<uint32_t> trace_state{trace_idle};
    uint32_t trace_count{0}, trace_window{0}, trace_printed{0};
#endif

    // ---- state of poll() ----
    unsigned print_stage{0};
    bool done_printed{false};
    uint32_t done_block{0};

    static uint32_t blocks_of(uint32_t ms) {
        const uint64_t blocks{static_cast<uint64_t>(ms) * sample_rate_hz / (1000ull * BL)};
        return blocks == 0 ? 1u : static_cast<uint32_t>(blocks);
    }

    static unsigned next_scenario(unsigned from) {
        unsigned s{from};
        while (s < scenario_count && ((static_cast<unsigned>(BENCH_SCENARIOS) >> s) & 1u) == 0)
            ++s;
        return s;
    }

    void push(const Window& w) {
        const uint32_t head{head_index.load(std::memory_order_relaxed)};
        if (head - tail_index.load(std::memory_order_acquire) >= BENCH_QUEUE) {
            dropped.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        queue[head % BENCH_QUEUE] = w;
        head_index.store(head + 1, std::memory_order_release);
    }

    void close_window() {
        if (!recording)
            return;
        current.close();
        current.w.xrun = Port::xruns() - xruns_at_open;
        current.w.miss = Port::misses() - misses_at_open;
        push(current.w);
        recording = false;
    }

    // Closes the phase that has ended and opens the next one; at the end of
    // a scenario, goes on to its next repetition or to the next scenario.
    void advance() {
        for (;;) {
            close_window();

            Phase p{};
            if (!phase_at(scenario, phase_index, rep, p)) {
                Window end{};
                end.type = RecordType::end;
                end.scenario = static_cast<uint8_t>(scenario);
                end.rep = static_cast<uint8_t>(rep);
                end.count = windows_in_run;
                end.first_block = block_index;
                push(end);

                windows_in_run = 0;
                phase_index = 0;
                last_base = -1;
                if (++rep >= repetitions(scenario)) {
                    rep = 0;
                    scenario = next_scenario(scenario + 1);
                    if (scenario >= scenario_count) {
#if BENCH_TRACE_LEN > 0
                        if (trace_state.load(std::memory_order_relaxed) == trace_capturing)
                            trace_state.store(trace_ready, std::memory_order_release);
#endif
                        finished.store(true, std::memory_order_release);
                        return;
                    }
                }
                continue;
            }

            const uint32_t e0{Port::cycles()};
            const unsigned events{apply(p)};
            const uint32_t event_cycles{Port::cycles() - e0};

            phase_left = blocks_of(p.ms);
            if (p.label != nullptr) {
                Window identification{};
                identification.scenario = static_cast<uint8_t>(scenario);
                identification.rep = static_cast<uint8_t>(rep);
                identification.step = static_cast<uint16_t>(phase_index);
                identification.held = static_cast<uint16_t>(held_count);
                identification.note = last_base;
                identification.label = p.label;
                identification.seq = window_seq++;
                identification.first_block = block_index;
                identification.events = events;
                identification.events_max = events != 0 ? event_cycles : 0;
                current.open(identification);
                xruns_at_open = Port::xruns();
                misses_at_open = Port::misses();
                recording = true;
                ++windows_in_run;

#if BENCH_TRACE_LEN > 0
                if (p.trace) {
                    if (trace_state.load(std::memory_order_acquire) == trace_idle) {
                        trace_count = 0;
                        trace_window = identification.seq;
                        trace_state.store(trace_capturing, std::memory_order_release);
                    } else {
                        trace_skipped.fetch_add(1, std::memory_order_relaxed);
                    }
                }
#endif
            }
            ++phase_index;
            return;
        }
    }

    // Applies the action of a phase and returns the number of note events.
    unsigned apply(const Phase& p) {
        unsigned events{0};
        if (p.act == Act::off_all) {
            for (unsigned i{0}; i < held_count; ++i)
                instrument.note_off(held[i].note, held[i].kind);
            events = held_count;
            held_count = 0;
        } else if (p.act == Act::on) {
            last_base = p.voicing == 2 ? static_cast<int16_t>(load_note(0)) : p.base;
            for (unsigned i{0}; i < p.count && held_count < held.size(); ++i) {
                const std::size_t kind{p.kinds == 0 ? 0 : (p.kinds == 1 ? Inst::kinds - 1 : i % Inst::kinds)};
                const unsigned note{p.voicing == 2 ? load_note(i)
                                                   : wrapped(static_cast<unsigned>(p.base) + i * p.interval)};
                instrument.note_on(static_cast<int>(note), p.velocity, kind);
                if (p.voicing != 0)
                    instrument.pure_tone(static_cast<int>(note), p.voicing == 1);
                held[held_count++] = Held{static_cast<uint8_t>(note), static_cast<uint8_t>(kind)};
                ++events;
            }
        }
        return events;
    }

    // Counts the denormal and the non-zero samples of the block just rendered.
    void count_samples(Window& w) {
        const sample_t* samples{instrument.last_block()};
        for (std::size_t i{0}; i < Inst::last_length; ++i) {
            if constexpr (sizeof(sample_t) == 4) {
                uint32_t bits;
                std::memcpy(&bits, &samples[i], sizeof(bits));
                bits &= 0x7FFFFFFFu;
                w.nz += bits != 0 ? 1u : 0u;
                w.den += (bits != 0 && bits < 0x00800000u) ? 1u : 0u;
            } else {
                const int c{std::fpclassify(samples[i])};
                w.nz += c != FP_ZERO ? 1u : 0u;
                w.den += c == FP_SUBNORMAL ? 1u : 0u;
            }
        }
    }

    static Line& identify(Line& line, const Window& w) {
        return line.add("w", w.seq).add("scn", scenario_names[w.scenario]).add("rep", w.rep)
                   .add("step", w.step).add("win", w.label);
    }

    void print_window(const Window& w) {
        Line line{"W"};
        identify(line, w).add("n", w.held).add("note", static_cast<uint64_t>(w.note < 0 ? 0 : w.note))
            .add("act_min", w.act_min).add("act_max", w.act_max)
            .add("b0", w.first_block).add("nb", w.count)
            .add("min", w.min).add("max", w.max).add("max_blk", w.max_block)
            .add("sum", w.sum).add("sumsq", w.sumsq)
            .add("over", w.over).add("late", w.late).add("xrun", w.xrun)
            .add("lag", w.lag_max).add("miss", w.miss).add("ovh", w.overhead_max)
            .add("per_min", w.count > 1 ? w.per_min : 0).add("per_max", w.per_max).add("per_sum", w.per_sum)
            .add("pre", w.pre).add("pre_cyc", w.pre_cyc)
            .add("cn", w.clean_count).add("csum", w.clean_sum).add("cmax", w.clean_max)
            .add("den", w.den).add("nz", w.nz)
            .add("ev", w.events).add("ev_cyc", w.events_max);
        line.template send<Port>();
    }

    void print_histogram(const Window& w) {
        Line line{"B"};
        line.add("w", w.seq).add("hlo", w.hist_low).add("hw", uint64_t{1} << w.hist_shift)
            .add("hu", w.hist_under).add("ho", w.hist_over).open("bins");
        for (std::size_t i{0}; i < hist_bins; ++i) {
            if (i != 0)
                line.put(',');
            line.number(w.hist[i]);
        }
        line.template send<Port>();
    }

    void print_top(const Window& w) {
        Line line{"X"};
        line.add("w", w.seq).open("top");
        const std::size_t n{w.count < top_length ? w.count : top_length};
        for (std::size_t i{0}; i < n; ++i) {
            if (i != 0)
                line.put(',');
            line.number(w.top_value[i]).put('@').number(w.top_block[i]);
        }
        line.template send<Port>();
    }

    void print_end(const Window& w) {
        Line line{"E"};
        line.add("scn", scenario_names[w.scenario]).add("rep", w.rep).add("windows", w.count)
            .add("blocks", w.first_block).add("dropped", dropped.load()).add("trace_skipped", trace_skipped.load());
        Port::status(line);
        line.template send<Port>();
    }

    void print_old(const Window& w) {
        Line line{"O"};
        line.add("b1", w.first_block).add("nb", w.count).add("min", w.min).add("max", w.max)
            .add("sum", w.sum).add("act", w.act_max);
        line.template send<Port>();
    }

#if BENCH_TRACE_LEN > 0
    void print_trace_line() {
        constexpr uint32_t per_line{16};
        Line line{"T"};
        line.add("w", trace_window).add("i", trace_printed).add("of", trace_count).open("v");
        const uint32_t end{trace_printed + per_line < trace_count ? trace_printed + per_line : trace_count};
        for (uint32_t i{trace_printed}; i < end; ++i) {
            if (i != trace_printed)
                line.put(',');
            line.number(trace[i]);
        }
        line.template send<Port>();
        trace_printed = end;
        if (trace_printed >= trace_count) {
            trace_printed = 0;
            trace_state.store(trace_idle, std::memory_order_release);
        }
    }
#endif
};

}   // namespace bench

#endif
