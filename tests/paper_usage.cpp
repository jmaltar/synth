// The parts of the paper listings that are neither in the engine nor in its
// README: the use of two voice types with a keyboard split
// (paper_listings/mixed.cpp) and of the effects (paper_listings/effect.cpp).
// Compiled only.
#include "synth.h"
#include "karplus_strong.h"
#include "effect.h"

namespace mixed {
Synth<FMVoice<16>, KarplusStrongVoice<16>> synth;

void notes() {
    synth.note_on(60, 100, 0);    // FM voice
    synth.note_on(67, 100, 1);    // plucked string
    synth.note_off(60, 0);
    synth.configure<FMVoice<16>>(
        [](auto& voice) { voice.fm_index = 2; });
}

// plucked string below middle C, FM voice above
constexpr std::size_t zone(int note) {
    return note < 60 ? 1 : 0;
}

void key_pressed(int note, int velocity) {
    synth.note_on(note, velocity, zone(note));
}
}

namespace effects {
Synth<FMVoice<16>> synth;
Delay<16> delay;
Reverb<16> reverb;

void audio_callback(int16_t* out) {
    synth(out, delay, reverb);
}
}

int main() {}
