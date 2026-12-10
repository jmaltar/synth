// One held note of 440 Hz of the FM voice with its default envelopes, for a
// given modulation index (ratio 1), to a raw mono float file.
// Build with -DV1 against the submitted engine (v1), without it against the present one (v2).
#include <cstdio>
#include <cstdlib>
#include "synth.h"

#ifdef V1
static uint64_t g_ticks = 0;
uint64_t ticks_by_far() { return g_ticks; }
#endif

constexpr std::size_t N = 16;

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    const sample_t index = static_cast<sample_t>(std::atof(argv[1]));
    FILE* f = std::fopen(argv[2], "wb");
#ifdef V1
    static Synth<FMVoice<N>> synth{sample_rate};
    static float stereo[2 * N];
#else
    static Synth<FMVoice<N>> synth;
#endif
    for (auto& v : synth.voices) v.fm_index = index;
    static float mono[N];
    synth.note_on(69, 100);
    for (int b = 0; b < 2 * 3000; ++b) {    // 2 s; the key stays down
#ifdef V1
        g_ticks = static_cast<uint64_t>(b);
        synth(stereo);
        for (std::size_t i = 0; i < N; ++i) mono[i] = stereo[2 * i];
#else
        synth.render(mono);
#endif
        std::fwrite(mono, sizeof(float), N, f);
    }
    std::fclose(f);
    return 0;
}
