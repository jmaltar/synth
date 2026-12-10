// Compiled for the target processors only to inspect the generated code.
#include "synth.h"
static_assert(Voice<SimpleVoice<16>> && Voice<FMVoice<16>>);
static_assert(Voice<SimpleVoice<16, ADSR_Ramp>> && Voice<FMVoice<16, ADSR_Ramp>>);
static_assert(Envelope<ADSR_LI<16>> && Envelope<ADSR_Ramp<16>>);
Synth<FMVoice<16>> synth;
void audio_callback(int16_t* out) { synth(out); }
void midi_note_on(int note, int velocity) { synth.note_on(note, velocity); }
void midi_note_off(int note) { synth.note_off(note); }
