#ifndef UTILS_H
#define UTILS_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "constants.h"

static int16_t sample_t_to_s16(sample_t x)
{
    x = std::clamp(x, sample_t{-1}, sample_t{1});
    sample_t scaled = x * sample_t{32767};
    scaled = std::nearbyint(scaled);
    int32_t i = static_cast<int32_t>(scaled);
    i = std::clamp(i, int32_t{-32768}, int32_t{32767});
    return static_cast<int16_t>(i);
}

[[maybe_unused]] static void sample_t_array_to_s16_array(const sample_t* in, int16_t* out, size_t n) {
    for (size_t i = 0; i < n; ++i)
        out[i] = sample_t_to_s16(in[i]);
}

#endif
