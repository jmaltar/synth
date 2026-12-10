// Dumps the bare envelope curve (applied to a buffer of ones) of both variants.
#include <cstdio>
#include <vector>
#include "adsr.h"
template <template <std::size_t> class Env, std::size_t BL>
void run(const char* path, sample_t a, sample_t d, sample_t s, sample_t r, int hold_blocks, int total_blocks) {
    static typename Env<BL>::Shape shape{a, d, s, r};
    shape.set(a, d, s, r);
    Env<BL> env{shape};
    FILE* f = std::fopen(path, "wb");
    sample_t buf[BL];
    env.gate_on(0);
    for (int b = 0; b < total_blocks; ++b) {
        if (b == hold_blocks) env.gate_off();
        for (auto& x : buf) x = 1;
        env.apply(buf);
        std::fwrite(buf, sizeof(sample_t), BL, f);
    }
    std::fclose(f);
}
int main() {
    // carrier settings, key held 1 s; then modulator settings; then key released during the attack
    run<ADSR_LI, 16>("li16_car.f32",   0.1f, 0.1f, 0.8f, 1.5f, 3000, 9000);
    run<ADSR_Ramp, 16>("rp16_car.f32", 0.1f, 0.1f, 0.8f, 1.5f, 3000, 9000);
    run<ADSR_Ramp, 64>("rp64_car.f32", 0.1f, 0.1f, 0.8f, 1.5f, 750, 2250);
    run<ADSR_LI, 16>("li16_mod.f32",   0.2f, 0.5f, 0.7f, 0.3f, 3000, 9000);
    run<ADSR_Ramp, 16>("rp16_mod.f32", 0.2f, 0.5f, 0.7f, 0.3f, 3000, 9000);
    run<ADSR_LI, 16>("li16_early.f32",   0.1f, 0.1f, 0.8f, 1.5f, 150, 9000);
    run<ADSR_Ramp, 16>("rp16_early.f32", 0.1f, 0.1f, 0.8f, 1.5f, 150, 9000);
}
