// The same translation unit against the submitted engine (tag v1-submitted).
#include "synth.h"
uint64_t ticks_by_far() { return 0; }
Synth<FMVoice<16>> synth{sample_rate};
void audio_callback(int16_t* out) { synth(out); }
void midi_note_on(int note, int velocity) { synth.note_on(note, velocity); }
void midi_note_off(int note) { synth.note_off(note); }
