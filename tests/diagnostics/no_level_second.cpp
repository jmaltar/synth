// A voice without level() as the second voice type of Synth: rejected at the
// same line, but the missing expression is not named.
#include "synth.h"
struct NoLevel {
    static constexpr std::size_t block_length = 16;
    void note_on(int, int) {}
    void note_off() {}
    void render(sample_t*) {}
    bool active() const { return false; }
};
Synth<FMVoice<16>, NoLevel> synth;
int main() {}
