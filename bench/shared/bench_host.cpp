// Runs the bench on the computer on which it is compiled, without real time,
// and writes the lines the firmware would send to the standard output. It is
// compiled from the same header as the three firmwares, so the output format
// and the scripts that read it can be tested without a board.
//
//   g++ -std=c++20 -O2 -DSYNTH_N_VOICES=6 -DBENCH_VOICE=BENCH_FM_KS
//       -I <engine> -I <this directory> bench_host.cpp
//       <engine>/adsr.cpp <engine>/oscillator.cpp <engine>/voice.cpp -o bench_host
//
// With the argument "fake" the cycle counter is not a clock: every call of
// the engine "takes" 1000 cycles per sounding voice plus 500, plus a number
// between 0 and 15 that repeats every 16 blocks, and the period between two
// blocks is the nominal one (or the duration of the call, if that is longer:
// an overloaded board). The output is then the same on every run, and a test
// can compute what the statistics must be.
//
// With a second argument, every rendered block is also appended to that
// file as it would go to the DAC: 16-bit little-endian samples, left and
// right in turns, at 48 kHz. host/test_audio_check.py makes its recordings
// from the scenario audio in this way.

#include <chrono>
#include <cstdio>
#include <cstring>

#include "synth_bench.h"

#if BENCH_ENGINE == 1
// The submitted engine asks the project for a clock.
static uint64_t host_ticks{0};
uint64_t ticks_by_far() { return ++host_ticks; }
#endif

struct HostPort {
    static constexpr const char* board{"host"};
    static constexpr const char* cpu{"host"};
    static constexpr const char* counter{"steady_clock_ns"};
    static constexpr const char* rtos{"none"};

    static inline bool fake{false};
    static inline uint32_t fake_now{0};
    static inline uint32_t fake_blocks{0};

    static uint32_t cpu_hz() { return fake ? 96000000u : 1000000000u; }

    static uint32_t cycles() {
        if (!fake) {
            const auto now{std::chrono::steady_clock::now().time_since_epoch()};
            return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
        }
        // Inside block(), the counter is read at the start and at the end of
        // the timed call (and twice around the note events, which are given
        // no duration here).
        return fake_now;
    }

    static void write(const char* text, std::size_t length) { std::fwrite(text, 1, length, stdout); }
    static void irq_mask() {}
    static void irq_unmask() {}
    static uint32_t preempt_count() { return 0; }
    static uint32_t preempt_cycles() { return 0; }
    static uint32_t xruns() { return 0; }

    // As on the STM32 boards: the lag is the part of the block period that
    // had passed when the block was rendered, in frames, and a block that
    // took longer than its period was not ready in time.
    static constexpr const char* lag_unit{"frames"};
    static inline uint32_t last_cost{0}, missed{0};
    static uint32_t late_limit(uint32_t budget) { return budget + budget / 2; }
    static uint32_t lag_limit() { return BENCH_BL; }
    static uint32_t misses() { return missed; }
    static uint32_t lag(const int16_t*) {
        if (!fake)
            return 0;
        const uint32_t nominal{static_cast<uint32_t>(96000000ull * BENCH_BL / 48000)};
        const uint32_t frames{static_cast<uint32_t>(static_cast<uint64_t>(last_cost) * BENCH_BL / nominal)};
        missed += frames >= lag_limit() ? 1u : 0u;
        return frames;
    }
    static void describe(bench::Line& line) { line.add("fake", fake ? 1 : 0); }
    static void status(bench::Line& line) { line.add("stack_run", 0); }
};

// The Instrument of the header, with a render() that advances the fake
// counter, so that the timed call has a known duration.
struct HostInstrument: bench::Instrument {
    void render(int16_t* out) {
        if (HostPort::fake) {
            const uint32_t nominal{static_cast<uint32_t>(96000000ull * block_length / 48000)};
            const uint32_t cost{500 + 1000 * sounding() + (HostPort::fake_blocks & 15u)};
            HostPort::fake_now += cost;
            HostPort::last_cost = cost;
            bench::Instrument::render(out);
            // The next block starts one nominal period after this one, or,
            // if this one took longer than that, as soon as it has ended.
            pending = cost < nominal ? nominal - cost : 0;
            ++HostPort::fake_blocks;
        } else {
            bench::Instrument::render(out);
        }
    }
    static inline uint32_t pending{0};
};

int main(int argc, char** argv) {
    HostPort::fake = argc > 1 && std::strcmp(argv[1], "fake") == 0;
    std::FILE* pcm{argc > 2 ? std::fopen(argv[2], "wb") : nullptr};
    if (argc > 2 && pcm == nullptr) {
        std::fprintf(stderr, "cannot write %s\n", argv[2]);
        return 1;
    }

    static bench::Bench<HostPort, HostInstrument> bench_run;
    static int16_t out[2 * BENCH_BL];

    bench_run.begin();
    while (!bench_run.done()) {
        bench_run.block(out);
        if (pcm != nullptr)
            std::fwrite(out, sizeof(out[0]), 2 * BENCH_BL, pcm);
        if (HostPort::fake) {
            HostPort::fake_now += HostInstrument::pending;
            HostInstrument::pending = 0;
        }
        // The firmware prints more slowly than it renders; here every line
        // that is ready is printed before the next block.
        for (int i{0}; i < 4; ++i)
            bench_run.poll();
    }
    if (pcm != nullptr)
        std::fclose(pcm);
    return 0;
}
