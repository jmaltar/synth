// Two voice types in one Synth, compiled for the target processors to inspect
// the generated code.
#include "synth.h"
#include "karplus_strong.h"
Synth<FMVoice<16>, KarplusStrongVoice<16>> synth;
void audio_callback(int16_t* out) { synth(out); }
void midi_note_on(int channel, int note, int velocity) { synth.note_on(note, velocity, static_cast<std::size_t>(channel)); }
void midi_note_off(int channel, int note) { synth.note_off(note, static_cast<std::size_t>(channel)); }
void set_fm_index(sample_t index) { synth.configure<FMVoice<16>>([index](auto& voice) { voice.fm_index = index; }); }
