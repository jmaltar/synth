// Renders a scripted note sequence to a raw mono float file.
// Build with -DV1 against the submitted engine (v1), without it against the present one (v2);
// with -DSTRING the plucked-string voice is used and the waveform is ignored.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "synth.h"
#ifdef STRING
#include "karplus_strong.h"
#endif

#ifdef V1
static uint64_t g_ticks = 0;
uint64_t ticks_by_far() { return g_ticks; }
#endif

struct Ev { int block; int on; int note; int vel; };

#ifndef VOICE
#define VOICE FMVoice
#endif
constexpr std::size_t N = 16;

int main(int argc, char** argv) {
    if (argc < 4) return 2;
    const char* scenario = argv[1];
    const char* wave = argv[2];
    FILE* f = std::fopen(argv[3], "wb");

    std::vector<Ev> evs;
    int n_blocks = 0;
    const int B = 3000; // blocks per second at 48 kHz / 16
    if (!std::strcmp(scenario, "plain")) {
        // never more than 4 notes sounding; includes re-use of slots after full release
        evs = {{0,1,60,100},{B/4,1,64,90},{B/2,1,67,80},{B,0,60,0},{B+10,0,64,0},{B+B/2,1,72,127},
               {2*B,0,67,0},{2*B+7,0,72,0},{4*B+B/2,1,48,64},{5*B,0,48,0},{5*B+3,1,55,100},{6*B,0,55,0}};
        n_blocks = 8*B;
    } else if (!std::strcmp(scenario, "steal")) {
        // 4 slots: two held, two released, then two more notes arrive
        evs = {{0,1,60,100},{1,1,64,100},{2,1,67,100},{3,1,71,100},{B,0,67,0},{B+B/4,0,71,0},
               {B+B/2,1,74,100},{B+B/2+5,1,77,100},{3*B,0,60,0},{3*B,0,64,0},{3*B,0,74,0},{3*B,0,77,0}};
        n_blocks = 6*B;
    } else if (!std::strcmp(scenario, "retrigger")) {
        // all slots busy; note 67 released and immediately played again, then released during the fade
        evs = {{0,1,60,100},{1,1,64,100},{2,1,67,100},{3,1,71,100},{B,0,67,0},{B+100,1,67,100},{B+105,0,67,0},
               {2*B,0,60,0},{2*B,0,64,0},{2*B,0,71,0}};
        n_blocks = 6*B;
    } else if (!std::strcmp(scenario, "drop")) {
        // five held notes on four slots: the fifth is dropped, nothing is stolen
        evs = {{0,1,60,100},{1,1,64,100},{2,1,67,100},{3,1,71,100},{B/2,1,74,100},{B,0,74,0},
               {2*B,0,60,0},{2*B,0,64,0},{2*B,0,67,0},{2*B,0,71,0}};
        n_blocks = 5*B;
    } else if (!std::strcmp(scenario, "held")) {
        // as "drop", without the fifth note
        evs = {{0,1,60,100},{1,1,64,100},{2,1,67,100},{3,1,71,100},
               {2*B,0,60,0},{2*B,0,64,0},{2*B,0,67,0},{2*B,0,71,0}};
        n_blocks = 5*B;
    } else return 3;

    Wavetable w = Wavetable::sine;
    if (!std::strcmp(wave, "square")) w = Wavetable::square;
    if (!std::strcmp(wave, "triangle")) w = Wavetable::triangle;
    if (!std::strcmp(wave, "saw")) w = Wavetable::saw_incr;

#ifndef ENV
#define ENV ADSR_LI
#endif
#ifdef V1
    static Synth<VOICE<N>> synth{sample_rate};
    synth.set_oscillator_1(w);
    static float stereo[2 * N];
#elif defined(STRING)
    static Synth<KarplusStrongVoice<N>> synth;
    (void)w;
#else
    static Synth<VOICE<N, ENV>> synth;
    for (auto& v : synth.voices) v.oscillator.set_table(w);
#endif
    static float mono[N];

    std::size_t e = 0;
    for (int b = 0; b < n_blocks; ++b) {
#ifdef V1
        g_ticks = static_cast<uint64_t>(b);
#endif
        while (e < evs.size() && evs[e].block == b) {
            if (evs[e].on) synth.note_on(evs[e].note, evs[e].vel); else synth.note_off(evs[e].note);
            ++e;
        }
#ifdef V1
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
