#ifndef KARPLUS_STRONG_H
#define KARPLUS_STRONG_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "constants.h"
#include "voice.h"

// Plucked string after Karplus and Strong: a burst of noise circulates in a
// delay line whose length sets the pitch, and is smoothed a little on every
// pass, so the sound decays by itself. The fractional part of the period is
// tuned with a first-order all-pass filter, as proposed by Jaffe and Smith.
//
// The voice has no envelope. Whether it still sounds is measured on its own
// output.
//
// MaxDelay is the length of the delay line in samples. It bounds the memory
// of one voice and the lowest pitch, sample_rate / MaxDelay; lower notes are
// played one or more octaves higher.
template <std::size_t BL, std::size_t MaxDelay = 1024>
struct KarplusStrongVoice {
    static constexpr std::size_t block_length = BL;

    // Time in which one partial is attenuated by 60 dB by the loop gain alone,
    // while the key is held and after it has been released. The smoothing
    // shortens it further, the more the higher the note. Shared by every
    // voice of this kind.
    static inline constinit sample_t ring_s{sample_t(4.0)};
    static inline constinit sample_t mute_s{sample_t(0.1)};

    std::array<sample_t, MaxDelay> line{};
    std::size_t length{1};              // samples of the delay line in use
    std::size_t pos{0};
    uint32_t excite_left{0};            // samples of noise still to be fed in
    uint32_t plus_left{0}, minus_left{0};
    uint32_t noise{0x9E3779B9u};

    sample_t gain{0.0};
    sample_t loss{0.0};                 // gain of one pass through the loop
    sample_t loss_released{0.0};
    sample_t allpass{0.0};              // coefficient of the tuning filter
    sample_t previous{0.0}, allpass_x{0.0}, allpass_y{0.0};

    sample_t peak{0.0};                 // follows the amplitude of the output
    const sample_t peak_hold{std::exp(-static_cast<sample_t>(BL) / (sample_t(0.02) * sample_rate))};

    void note_on(int note, int velocity) {
        sample_t period{sample_rate / note_to_hz(note)};
        while (period > static_cast<sample_t>(MaxDelay))
            period *= sample_t(0.5);

        // One pass through the loop takes `length` samples in the delay line,
        // half a sample in the averaging and `fraction` in the all-pass.
        length = static_cast<std::size_t>(period - sample_t(0.6));
        const sample_t fraction{period - sample_t(0.5) - static_cast<sample_t>(length)};
        allpass = (sample_t{1} - fraction) / (sample_t{1} + fraction);

        loss = std::pow(sample_t(0.001), period / (ring_s * sample_rate));
        loss_released = std::pow(sample_t(0.001), period / (mute_s * sample_rate));
        gain = velocity_to_gain(velocity);

        // The noise is fed in while the first period is rendered, so starting
        // a note takes the same time for every pitch. It consists of as many
        // samples of +gain as of -gain: a burst with a non-zero mean would
        // leave an offset circulating in the loop long after the sound is gone.
        excite_left = static_cast<uint32_t>(length);
        plus_left = minus_left = excite_left / 2;
        pos = 0;
        previous = allpass_x = allpass_y = 0.0;
        peak = gain;
    }

    void note_off() { loss = loss_released; }

    void render(sample_t* out) {
        sample_t block_peak{0.0};

        for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
            sample_t x;
            if (excite_left > 0) {
                noise ^= noise << 13;
                noise ^= noise >> 17;
                noise ^= noise << 5;
                // Uniform in [0, excite_left): draws without replacement from
                // the samples that are still to be fed in.
                const uint32_t draw{static_cast<uint32_t>((uint64_t{noise} * excite_left) >> 32)};
                if (draw < plus_left) {
                    x = gain;
                    --plus_left;
                } else if (draw < plus_left + minus_left) {
                    x = -gain;
                    --minus_left;
                } else {
                    x = 0.0;            // the odd sample of a burst of odd length
                }
                --excite_left;
            } else {
                x = line[pos];
            }

            const sample_t mean{sample_t(0.5) * (x + previous)};
            previous = x;

            const sample_t y{allpass * (mean - allpass_y) + allpass_x};
            allpass_x = mean;
            allpass_y = y;

            line[pos] = loss * y;
            if (++pos == length)
                pos = 0;

            out[sample_i] = x;
            block_peak = std::max(block_peak, std::abs(x));
        }

        peak = std::max(block_peak, peak * peak_hold);
    }

    bool active() const { return peak > gain * sample_t(0.001); }
    sample_t level() const { return gain > sample_t{0} ? std::min(sample_t{1}, peak / gain) : sample_t{0}; }
};

#endif
