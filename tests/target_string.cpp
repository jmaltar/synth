// The plucked-string voice compiled for the target processors, to inspect the
// generated code.
#include "synth.h"
#include "karplus_strong.h"
static_assert(Voice<KarplusStrongVoice<16>>);
Synth<KarplusStrongVoice<16>> synth;
void audio_callback(int16_t* out) { synth(out); }
void midi_note_on(int note, int velocity) { synth.note_on(note, velocity); }
void midi_note_off(int note) { synth.note_off(note); }
