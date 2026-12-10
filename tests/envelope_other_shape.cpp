#include "synth.h"
// Not meant to compile: it shows what the compiler reports when an envelope
// satisfies the Envelope concept, but its Shape cannot be initialized from
// the four values with which SimpleVoice and FMVoice initialize it (the
// ADSRShape concept in voice.h).

template <std::size_t BL>
struct AR {
    struct Shape { sample_t attack_s, release_s; };
    const Shape* shape;
    sample_t current{0};
    bool on{false};
    explicit AR(Shape& s): shape{&s} {}
    void gate_on(sample_t level) { current = level; on = true; }
    void gate_off() { on = false; }
    void apply(sample_t* buffer) { for (std::size_t i{0}; i < BL; ++i) buffer[i] *= current; }
    bool active() const { return on; }
    sample_t level() const { return current; }
};
static_assert(Envelope<AR<16>>);
Synth<SimpleVoice<16, AR>> synth;
void f(int16_t* out) { synth(out); }
