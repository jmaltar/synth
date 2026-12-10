// Desktop-only indication of the per-sample cost of the two envelopes while
// the curve is moving (attack/decay/release), i.e. outside sustain.
#include <chrono>
#include <cstdio>
#include "adsr.h"
template <template <std::size_t> class Env, std::size_t BL>
double run() {
    static typename Env<BL>::Shape shape{sample_t(10), sample_t(10), sample_t(0.8), sample_t(10)};
    shape.set(10, 10, sample_t(0.8), 10);     // 10 s segments: never reaches sustain during the test
    Env<BL> env{shape};
    sample_t buf[BL];
    volatile sample_t sink = 0;
    double best = 1e30;
    for (int rep = 0; rep < 7; ++rep) {
        env.gate_on(0);
        const int blocks = static_cast<int>(8.0 * 48000 / BL);
        auto t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < blocks; ++b) {
            for (auto& x : buf) x = 1;
            env.apply(buf);
            sink = sink + buf[BL - 1];
        }
        auto t1 = std::chrono::steady_clock::now();
        double ns = std::chrono::duration<double, std::nano>(t1 - t0).count() / (static_cast<double>(blocks) * BL);
        if (ns < best) best = ns;
    }
    return best;
}
int main() {
    std::printf("ns per sample (x86-64 desktop, -O2), including filling the buffer with ones\n");
    std::printf("  BL 16: table %.2f   ramp %.2f\n", run<ADSR_LI, 16>(), run<ADSR_Ramp, 16>());
    std::printf("  BL 64: table %.2f   ramp %.2f\n", run<ADSR_LI, 64>(), run<ADSR_Ramp, 64>());
}
