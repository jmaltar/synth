// Runs the three examples of the section "Extending the engine" of the engine
// README. The listing itself, as extracted from the README, is included
// below (LISTING), so the code that runs is the code of the README. Built
// with -DSYNTH_N_VOICES=1, -DLISTING='"<file>"' and one of -DEXAMPLE_VOICE,
// -DEXAMPLE_ENVELOPE, -DEXAMPLE_EFFECT.
//
//   readme_run <out_dir>      writes raw mono float files, prints "key value" lines
#include LISTING

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>

constexpr int B = 3000;     // blocks per second at 48 kHz / 16

struct File {
    FILE* f;
    File(const std::string& path) : f{std::fopen(path.c_str(), "wb")} { if (!f) std::exit(1); }
    ~File() { std::fclose(f); }
    void block(const float* x) { std::fwrite(x, sizeof(float), 16, f); }
};

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::string out{argv[1]};
    float buffer[16];

#if defined(EXAMPLE_VOICE)
    // `synth` is the Synth<Ping<16>> of the listing.
    for (const bool released : {false, true}) {
        File file{out + (released ? "/readme_ping_released.f32" : "/readme_ping_held.f32")};
        int freed_at{-1};
        synth.note_on(69, 100);
        for (int b{0}; b < 3 * B; ++b) {
            if (released && b == B / 2) synth.note_off(69);
            synth.render(buffer);
            if (freed_at < 0 && synth.slots[0].note == -1) freed_at = b + 1;
            file.block(buffer);
        }
        std::printf("%s %d\n", released ? "ping_released_freed" : "ping_held_freed", freed_at);
    }
#elif defined(EXAMPLE_ENVELOPE)
    // The envelope alone, applied to a constant 1.
    {
        static ADSR_Linear<16>::Shape shape{0.1f, 0.2f, 0.5f, 0.3f};
        ADSR_Linear<16> envelope{shape};
        File file{out + "/readme_envelope.f32"};
        int idle_at{-1};
        envelope.gate_on(0);
        for (int b{0}; b < B; ++b) {
            if (b == B / 2) envelope.gate_off();
            std::fill_n(buffer, 16, 1.0f);
            envelope.apply(buffer);
            if (idle_at < 0 && !envelope.active()) idle_at = b + 1;
            file.block(buffer);
        }
        std::printf("envelope_idle %d\n", idle_at);
    }
    // `synth` is the Synth<FMVoice<16, ADSR_Linear>> of the listing.
    {
        int freed_at{-1};
        synth.note_on(69, 100);
        for (int b{0}; b < 4 * B; ++b) {
            if (b == B) synth.note_off(69);
            synth.render(buffer);
            if (freed_at < 0 && synth.slots[0].note == -1) freed_at = b + 1;
        }
        std::printf("envelope_synth_freed %d\n", freed_at);
    }
#elif defined(EXAMPLE_EFFECT)
    // `synth` and `low_pass` are those of the listing.
    {
        low_pass.set_cutoff(1000);
        File in{out + "/readme_lowpass_in.f32"}, filtered{out + "/readme_lowpass_out.f32"};
        long n{0};
        for (int b{0}; b < B; ++b) {
            for (float& x : buffer) x = static_cast<float>(std::sin(6.283185307179586 * 1000.0 * static_cast<double>(n++) / 48000.0));
            in.block(buffer);
            low_pass.process(buffer);
            filtered.block(buffer);
        }
    }
    {
        LowPass<16> filter;
        filter.set_cutoff(1000);
        File file{out + "/readme_lowpass_impulse.f32"};
        for (int b{0}; b < B; ++b) {
            std::fill_n(buffer, 16, 0.0f);
            if (b == 0) buffer[0] = 1.0f;
            filter.process(buffer);
            file.block(buffer);
        }
    }
    {
        // With the coefficient 1, synth(out, filter) against synth(out).
        auto a{std::make_unique<Synth<FMVoice<16>>>()}, b_{std::make_unique<Synth<FMVoice<16>>>()};
        LowPass<16> filter;
        float with[32], without[32];
        float largest{0}, peak{0};
        for (int b{0}; b < 4 * B; ++b) {
            if (b == 0) { a->note_on(60, 100); b_->note_on(60, 100); }
            if (b == B) { a->note_off(60); b_->note_off(60); }
            (*a)(with, filter);
            (*b_)(without);
            for (int i{0}; i < 32; ++i) {
                largest = std::max(largest, std::abs(with[i] - without[i]));
                peak = std::max(peak, std::abs(without[i]));
            }
        }
        std::printf("lowpass_identity_difference %.1e\nlowpass_identity_peak %.3f\n", static_cast<double>(largest), static_cast<double>(peak));
    }
#endif
    return 0;
}
