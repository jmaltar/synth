// A voice whose block length is not a constant: it satisfies the Voice
// concept and is rejected inside the engine.
#include "synth.h"
struct NotConstant {
    static inline std::size_t block_length = 16;
    void note_on(int, int) {}
    void note_off() {}
    void render(sample_t*) {}
    bool active() const { return false; }
    sample_t level() const { return 0; }
};
static_assert(Voice<NotConstant>);
Synth<NotConstant> synth;
int main() {}
