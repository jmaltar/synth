// A voice that cannot be constructed without arguments: a requirement that no concept states.
#include "synth.h"
struct NeedsArgument {
    static constexpr std::size_t block_length = 16;
    explicit NeedsArgument(int) {}
    void note_on(int, int) {}
    void note_off() {}
    void render(sample_t*) {}
    bool active() const { return false; }
    sample_t level() const { return 0; }
};
static_assert(Voice<NeedsArgument>);
Synth<NeedsArgument> synth;
int main() {}
