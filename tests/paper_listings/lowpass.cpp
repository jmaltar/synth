#include "synth.h"

template <std::size_t BL>
struct LowPass {
    static constexpr std::size_t block_length
        = BL;

    // 1 passes everything
    sample_t coefficient{1};
    sample_t state{0};

    // Frequency, in Hz, of an attenuation by
    // 3 dB (for hz far below the sample rate).
    void set_cutoff(sample_t hz) {
        coefficient = 1 - std::exp(
            -two_pi * hz / sample_rate);
    }

    void process(sample_t* block) {
        for (std::size_t i{0}; i < BL; ++i) {
            state = effect_quiet(
                state + coefficient
                        * (block[i] - state));
            block[i] = state;
        }
    }
};

static_assert(Effect<LowPass<16>>);

Synth<FMVoice<16>> synth;
LowPass<16> low_pass;

void audio_callback(int16_t* out) {
    synth(out, low_pass);
}
