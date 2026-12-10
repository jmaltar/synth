// A voice without level(): rejected where it is given to Synth.
#include "synth.h"
struct NoLevel {
    static constexpr std::size_t block_length = 16;
    void note_on(int, int) {}
    void note_off() {}
    void render(sample_t*) {}
    bool active() const { return false; }
};
Synth<NoLevel> synth;
int main() {}
