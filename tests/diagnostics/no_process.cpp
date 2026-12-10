// A type without process() passed as an effect.
#include "synth.h"
#include "effect.h"
struct NotAnEffect { static constexpr std::size_t block_length = 16; };
Synth<FMVoice<16>> synth;
NotAnEffect e;
int main() { int16_t out[32]; synth(out, e); }
