#ifndef EFFECT_H
#define EFFECT_H

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>

#include "constants.h"

// What an effect has to provide. An effect processes the mixed signal of all
// the voices. It knows nothing about notes, and Synth knows nothing about its
// tail: the tail of an effect simply decays in the effect itself, after the
// voices have become silent. Any type that provides the following can be
// used as an effect; no base class is involved.
//
//   E::block_length    mono samples processed by one call to process()
//   process(block)     process block_length mono samples in place
//
// Effects are given to Synth when a block is rendered, e.g.,
//   synth(out, delay, reverb);
// or they are applied by hand to the output of Synth::render().
template <typename E>
concept Effect = requires(E e, sample_t* block) {
    { E::block_length } -> std::convertible_to<std::size_t>;
    e.process(block);
};

// A value that is written to a delay line is replaced by zero once it is
// smaller than this (-400 dB). Otherwise a decaying tail would never become
// zero: it would end among the denormal numbers, where the smallest ones
// multiplied by a gain above 0.5 are rounded back to themselves, and
// arithmetic with denormal numbers is slow on some processors.
constexpr sample_t effect_floor{sample_t(1e-20)};

inline sample_t effect_quiet(sample_t x) {
    return std::abs(x) < effect_floor ? sample_t{0} : x;
}

// Feedback delay: every repetition comes `length` samples after the previous
// one and is `feedback` times as loud.
//
// MaxDelay is the length of the delay line in samples and bounds the memory:
// 12000 samples are 0.25 s at 48 kHz and take 48 kB with sample_t = float.
template <std::size_t BL, std::size_t MaxDelay = 12000>
struct Delay {
    static constexpr std::size_t block_length = BL;

    std::size_t length{MaxDelay};       // delay in samples, 1..MaxDelay
    sample_t feedback{sample_t(0.4)};   // gain from one repetition to the next, below 1
    sample_t mix{sample_t(0.3)};        // gain of the delayed signal in the output

    std::array<sample_t, MaxDelay> line{};
    std::size_t pos{0};

    void process(sample_t* block) {
        const std::size_t in_use{std::clamp(length, std::size_t{1}, MaxDelay)};

        for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
            const sample_t x{block[sample_i]};
            const sample_t delayed{line[pos]};

            line[pos] = effect_quiet(x + feedback * delayed);
            if (++pos >= in_use)
                pos = 0;

            block[sample_i] = x + mix * delayed;
        }
    }
};

// Reverberator after Schroeder: four comb filters in parallel, followed by
// two all-pass filters in series. The comb filters make the decaying tail and
// the all-pass filters make it denser without changing its spectrum.
//
// The lengths of the six delay lines are fixed. They are prime numbers, so
// the repetitions of the comb filters do not coincide, and at 48 kHz they
// correspond to 29.7, 37.1, 41.1 and 43.7 ms for the comb filters and to 5.0
// and 1.7 ms for the all-pass filters. Together they take 7606 samples, i.e.,
// about 30 kB with sample_t = float.
template <std::size_t BL>
struct Reverb {
    static constexpr std::size_t block_length = BL;

    sample_t mix{sample_t(0.3)};        // gain of the reverberated signal in the output

    Reverb() { set_decay(sample_t(1.5)); }

    // Time, in seconds, in which the tail falls by 60 dB. It sets the gains
    // of the comb filters. Uses std::pow, so it is meant to be called when
    // the parameter changes, not for every block.
    void set_decay(sample_t seconds) {
        const sample_t samples{std::max(seconds, sample_t{0}) * sample_rate};
        comb_gain = {gain_for(comb_0, samples), gain_for(comb_1, samples),
                     gain_for(comb_2, samples), gain_for(comb_3, samples)};
    }

    void process(sample_t* block) {
        for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
            const sample_t x{block[sample_i]};

            sample_t wet{comb(comb_0, comb_gain[0], x) + comb(comb_1, comb_gain[1], x)
                       + comb(comb_2, comb_gain[2], x) + comb(comb_3, comb_gain[3], x)};
            wet = allpass(allpass_0, sample_t(0.25) * wet);
            wet = allpass(allpass_1, wet);

            block[sample_i] = x + mix * wet;
        }
    }

private:
    // Delay line of the fixed length N: read() returns what was written N
    // calls of write() ago.
    template <std::size_t N>
    struct Line {
        static constexpr std::size_t length = N;
        std::array<sample_t, N> samples{};
        std::size_t pos{0};

        sample_t read() const { return samples[pos]; }
        void write(sample_t x) {
            samples[pos] = x;
            if (++pos == N)
                pos = 0;
        }
    };

    static constexpr sample_t allpass_gain{sample_t(0.7)};

    Line<1427> comb_0{};
    Line<1783> comb_1{};
    Line<1973> comb_2{};
    Line<2099> comb_3{};
    Line<241> allpass_0{};
    Line<83> allpass_1{};
    std::array<sample_t, 4> comb_gain{};

    // Gain with which a signal that circulates in the line falls by 60 dB in
    // the given number of samples.
    template <std::size_t N>
    static sample_t gain_for(const Line<N>&, sample_t samples) {
        return samples > sample_t{0} ? std::pow(sample_t(0.001), static_cast<sample_t>(N) / samples) : sample_t{0};
    }

    template <std::size_t N>
    static sample_t comb(Line<N>& line, sample_t gain, sample_t x) {
        const sample_t delayed{line.read()};
        line.write(effect_quiet(x + gain * delayed));
        return delayed;
    }

    template <std::size_t N>
    static sample_t allpass(Line<N>& line, sample_t x) {
        const sample_t delayed{line.read()};
        const sample_t fed{effect_quiet(x + allpass_gain * delayed)};
        line.write(fed);
        return delayed - allpass_gain * fed;
    }
};

#endif
