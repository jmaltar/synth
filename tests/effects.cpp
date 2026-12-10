// The effects (effect.h): a feedback delay and a reverberator. Built with
// -DSYNTH_N_VOICES=4.
//
//   effects render <out_dir>
//       writes raw mono float files and <out_dir>/effects.txt
//   effects time
//       prints the time per block of 16 samples on this computer
//   effects tail
//       prints the time per block for the reverberator late in its tail
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include "synth.h"
#include "effect.h"

using FM = FMVoice<16>;

static_assert(Effect<Delay<16>> && Effect<Delay<64, 1000>> && Effect<Reverb<16>>);
static_assert(!Effect<const Delay<16>> && !Effect<FM> && !Effect<int>);

constexpr int B = 3000;     // blocks per second at 48 kHz / 16

// A chord of three notes, started one after another and released together.
template <typename S>
void play(S& synth, int b) {
    if (b == 0) synth.note_on(60, 100);
    if (b == B / 10) synth.note_on(64, 100);
    if (b == B / 5) synth.note_on(67, 100);
    if (b == B) { synth.note_off(60); synth.note_off(64); synth.note_off(67); }
}

template <typename S>
bool all_free(const S& synth) {
    for (const auto& slot : synth.slots)
        if (slot.note != -1) return false;
    return true;
}

struct File {
    FILE* f;
    File(const std::string& path) : f{std::fopen(path.c_str(), "wb")} { if (!f) std::exit(1); }
    ~File() { std::fclose(f); }
    void block(const float* x) { std::fwrite(x, sizeof(float), 16, f); }
};

// One sample of 1 followed by silence through an effect.
template <typename E>
void impulse(E& effect, double seconds, const std::string& path) {
    File file{path};
    float buffer[16];
    for (int b{0}; b < static_cast<int>(seconds * B); ++b) {
        std::fill_n(buffer, 16, 0.0f);
        if (b == 0) buffer[0] = 1.0f;
        effect.process(buffer);
        file.block(buffer);
    }
}

template <typename F>
double ns_per_block(int blocks, F&& f) {
    const auto t0{std::chrono::steady_clock::now()};
    for (int b{0}; b < blocks; ++b) f();
    return std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / blocks;
}

int render(const std::string& out) {
    FILE* txt{std::fopen((out + "/effects.txt").c_str(), "w")};
    float mono[16], stereo[32];

    // The chord without effects, with the two effects switched off, and
    // through the delay and the reverberator.
    const int chord_blocks{40 * B};
    {
        auto s{std::make_unique<Synth<FM>>()};
        File file{out + "/fx_dry.f32"};
        int freed_at{-1};
        for (int b{0}; b < chord_blocks; ++b) {
            play(*s, b);
            s->render(mono);
            if (freed_at < 0 && b > B && all_free(*s)) freed_at = b + 1;
            file.block(mono);
        }
        std::fprintf(txt, "freed_at %d\n", freed_at);
    }
    {
        auto s{std::make_unique<Synth<FM>>()};
        auto delay{std::make_unique<Delay<16>>()};
        auto reverb{std::make_unique<Reverb<16>>()};
        delay->mix = 0;
        reverb->mix = 0;
        File file{out + "/fx_off.f32"};
        long differ{0};
        for (int b{0}; b < chord_blocks; ++b) {
            play(*s, b);
            (*s)(stereo, *delay, *reverb);
            for (int i{0}; i < 16; ++i) { mono[i] = stereo[2 * i]; differ += stereo[2 * i] != stereo[2 * i + 1]; }
            file.block(mono);
        }
        std::fprintf(txt, "off_channels_differ %ld\n", differ);
    }
    {
        auto s{std::make_unique<Synth<FM>>()};
        auto delay{std::make_unique<Delay<16>>()};
        auto reverb{std::make_unique<Reverb<16>>()};
        File file{out + "/fx_chain.f32"};
        long differ{0};
        for (int b{0}; b < chord_blocks; ++b) {
            play(*s, b);
            (*s)(stereo, *delay, *reverb);
            for (int i{0}; i < 16; ++i) { mono[i] = stereo[2 * i]; differ += stereo[2 * i] != stereo[2 * i + 1]; }
            file.block(mono);
        }
        std::fprintf(txt, "chain_channels_differ %ld\n", differ);
    }
    for (const bool reversed : {false, true}) {
        auto s{std::make_unique<Synth<FM>>()};
        auto delay{std::make_unique<Delay<16>>()};
        auto reverb{std::make_unique<Reverb<16>>()};
        File file{out + (reversed ? "/fx_hand_reversed.f32" : "/fx_hand.f32")};
        for (int b{0}; b < chord_blocks; ++b) {
            play(*s, b);
            s->render(mono);
            if (reversed) { reverb->process(mono); delay->process(mono); }
            else          { delay->process(mono); reverb->process(mono); }
            file.block(mono);
        }
    }

    // The 16-bit output: with the effects it has to be the conversion of the
    // float output, sample by sample.
    {
        auto a{std::make_unique<Synth<FM>>()};
        auto b_{std::make_unique<Synth<FM>>()};
        auto delay_a{std::make_unique<Delay<16>>()}, delay_b{std::make_unique<Delay<16>>()};
        auto reverb_a{std::make_unique<Reverb<16>>()}, reverb_b{std::make_unique<Reverb<16>>()};
        int16_t s16[32];
        long differ{0};
        for (int b{0}; b < 4 * B; ++b) {
            play(*a, b);
            play(*b_, b);
            (*a)(stereo, *delay_a, *reverb_a);
            (*b_)(s16, *delay_b, *reverb_b);
            for (int i{0}; i < 32; ++i) differ += s16[i] != sample_t_to_s16(stereo[i]);
        }
        std::fprintf(txt, "s16_differ %ld\n", differ);
    }

    // Impulse responses.
    { auto d{std::make_unique<Delay<16>>()}; impulse(*d, 20, out + "/fx_delay_default.f32"); }
    { auto d{std::make_unique<Delay<16>>()}; d->length = 1000; d->feedback = 0.5f; d->mix = 0.25f; impulse(*d, 3, out + "/fx_delay_1000.f32"); }
    { auto d{std::make_unique<Delay<16>>()}; d->length = 50000; impulse(*d, 20, out + "/fx_delay_too_long.f32"); }
    { auto r{std::make_unique<Reverb<16>>()}; r->mix = 1; impulse(*r, 16, out + "/fx_reverb_default.f32"); }
    for (const double seconds : {0.5, 1.5, 3.0}) {
        auto r{std::make_unique<Reverb<16>>()};
        r->mix = 1;
        r->set_decay(static_cast<sample_t>(seconds));
        char name[64];
        std::snprintf(name, sizeof name, "/fx_reverb_%.1f.f32", seconds);
        impulse(*r, 9 * seconds + 2, out + name);
    }
    { auto r{std::make_unique<Reverb<16>>()}; r->mix = 1; r->set_decay(0); impulse(*r, 1, out + "/fx_reverb_0.f32"); }

    std::fprintf(txt, "sizeof_delay %zu\nsizeof_reverb %zu\n", sizeof(Delay<16>), sizeof(Reverb<16>));
    std::fclose(txt);
    return 0;
}

// Median of five measurements.
template <typename F>
double median(F&& measure) {
    std::vector<double> t;
    for (int i{0}; i < 5; ++i) t.push_back(measure());
    std::sort(t.begin(), t.end());
    return t[2];
}

int time() {
    float buffer[16];
    uint32_t noise{0x9E3779B9u};
    auto fill{[&] {
        for (float& x : buffer) {
            noise = noise * 1664525u + 1013904223u;
            x = 0.25f * static_cast<float>(static_cast<int32_t>(noise)) * (1.0f / 2147483648.0f);
        }
    }};
    volatile float sink{0};
    const int n{100000};

    // A block of noise through each effect; the time of the noise alone is
    // subtracted.
    auto delay{std::make_unique<Delay<16>>()};
    auto reverb{std::make_unique<Reverb<16>>()};
    const double t_noise{median([&] { return ns_per_block(n, [&] { fill(); sink = sink + buffer[0]; }); })};
    const double t_delay{median([&] { return ns_per_block(n, [&] { fill(); delay->process(buffer); sink = sink + buffer[0]; }); })};
    const double t_reverb{median([&] { return ns_per_block(n, [&] { fill(); reverb->process(buffer); sink = sink + buffer[0]; }); })};
    std::printf("delay %.1f\nreverb %.1f\n", t_delay - t_noise, t_reverb - t_noise);

    // Four held FM notes alone and through both effects.
    for (const bool with_effects : {false, true}) {
        auto s{std::make_unique<Synth<FM>>()};
        auto d{std::make_unique<Delay<16>>()};
        auto r{std::make_unique<Reverb<16>>()};
        float stereo[32];
        for (const int note : {48, 55, 60, 64}) s->note_on(note, 100);
        for (int b{0}; b < 2 * B; ++b) (*s)(stereo, *d, *r);
        const double t{with_effects ? median([&] { return ns_per_block(n, [&] { (*s)(stereo, *d, *r); sink = sink + stereo[0]; }); })
                                    : median([&] { return ns_per_block(n, [&] { (*s)(stereo); sink = sink + stereo[0]; }); })};
        std::printf("%s %.1f\n", with_effects ? "synth_effects" : "synth", t);
    }

    return 0;
}

// The reverberator after one impulse, 20 to 22 s later, when the tail has
// fallen by 800 dB or more; the time of clearing the block is subtracted.
// The result is one number per run, since without effect_quiet it differs
// from run to run.
int tail() {
    float buffer[16];
    auto silence{[&] { std::fill_n(buffer, 16, 0.0f); }};
    volatile float sink{0};

    const double t_silence{median([&] { return ns_per_block(100000, [&] { silence(); sink = sink + buffer[0]; }); })};
    const double t_late{median([&] {
        auto r{std::make_unique<Reverb<16>>()};
        silence();
        buffer[0] = 1.0f;
        r->process(buffer);
        for (int b{1}; b < 20 * B; ++b) { silence(); r->process(buffer); }
        return ns_per_block(2 * B, [&] { silence(); r->process(buffer); sink = sink + buffer[0]; });
    })};
    std::printf("%.1f\n", t_late - t_silence);
    return 0;
}

int main(int argc, char** argv) {
    if (argc == 3 && !std::strcmp(argv[1], "render")) return render(argv[2]);
    if (argc == 2 && !std::strcmp(argv[1], "time")) return time();
    if (argc == 2 && !std::strcmp(argv[1], "tail")) return tail();
    return 2;
}
