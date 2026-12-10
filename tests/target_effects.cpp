// A Synth with the delay and the reverberator, compiled for the target
// processors to inspect the generated code and the memory.
#include "synth.h"
#include "effect.h"
static_assert(Effect<Delay<16>> && Effect<Reverb<16>>);
Synth<FMVoice<16>> synth;
Delay<16> delay;
Reverb<16> reverb;
void audio_callback(int16_t* out) { synth(out, delay, reverb); }
void midi_note_on(int note, int velocity) { synth.note_on(note, velocity); }
void midi_note_off(int note) { synth.note_off(note); }
void set_reverb_decay(sample_t seconds) { reverb.set_decay(seconds); }
