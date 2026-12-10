// The plucked-string voice (karplus_strong.h) through Synth, to a raw mono
// float file. Built with -DSYNTH_N_VOICES=1, so everything happens in slot 0.
//
//   string_voice note  <note> <hold_s> <total_s> <out.f32>
//       one note; prints the block in which the slot was freed
//   string_voice steal <second_note> <out.f32>
//       note 57 held for 1 s, <second_note> pressed 10 ms after the release,
//       while the string still sounds (0 = no second note, as a reference);
//       prints the block in which the second note started
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "synth.h"
#include "karplus_strong.h"

static_assert(Voice<KarplusStrongVoice<16>>);
static_assert(Voice<KarplusStrongVoice<64, 512>>);

constexpr int B = 3000;     // blocks per second at 48 kHz / 16
static Synth<KarplusStrongVoice<16>> synth;

int main(int argc, char** argv) {
    if (argc < 4) return 2;
    float buffer[16];

    if (!std::strcmp(argv[1], "note") && argc == 6) {
        const int note{std::atoi(argv[2])};
        const int off{static_cast<int>(std::atof(argv[3]) * B)}, blocks{static_cast<int>(std::atof(argv[4]) * B)};
        FILE* f{std::fopen(argv[5], "wb")};
        int freed_at{-1};
        synth.note_on(note, 100);
        for (int b{0}; b < blocks; ++b) {
            if (b == off) synth.note_off(note);
            synth.render(buffer);
            if (freed_at < 0 && synth.slots[0].note == -1) freed_at = b;
            std::fwrite(buffer, sizeof(float), 16, f);
        }
        std::fclose(f);
        std::printf("%d %d\n", note, freed_at);
        return 0;
    }

    if (!std::strcmp(argv[1], "steal")) {
        const int second{std::atoi(argv[2])};
        FILE* f{std::fopen(argv[3], "wb")};
        int started_at{-1};
        synth.note_on(57, 100);
        for (int b{0}; b < 3 * B; ++b) {
            if (b == B) synth.note_off(57);
            if (b == B + 30 && second > 0) synth.note_on(second, 100);
            synth.render(buffer);
            if (started_at < 0 && synth.slots[0].note == second) started_at = b + 1;
            std::fwrite(buffer, sizeof(float), 16, f);
        }
        std::fclose(f);
        std::printf("%d\n", started_at);
        return 0;
    }
    return 2;
}
