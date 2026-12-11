void render(sample_t* out) {
    sample_t block_peak{0.0};
    for (std::size_t sample_i{0}; sample_i < BL;
         ++sample_i) {

        // ... x: the next sample of the string

        out[sample_i] = x;
        block_peak = std::max(block_peak,
                              std::abs(x));
    }
    // the peak rises at once and falls slowly
    peak = std::max(block_peak,
                    peak * peak_hold);
}

// sounds above a thousandth of its gain
bool active() const {
    return peak > gain * sample_t(0.001);
}
sample_t level() const {
    return gain > sample_t{0}
        ? std::min(sample_t{1}, peak / gain)
        : sample_t{0};
}
