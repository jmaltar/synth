// An effect with another block length than the voices.
#include "synth.h"
#include "effect.h"
Synth<FMVoice<16>> synth;
Delay<32> delay;
int main() { int16_t out[32]; synth(out, delay); }
