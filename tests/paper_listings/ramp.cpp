// next: the curve at the end of the block
const sample_t step{
    (next - current_level)
    * (sample_t{1} / static_cast<sample_t>(BL))};
sample_t level{current_level};

for (std::size_t sample_i{0}; sample_i < BL;
     ++sample_i) {
    level += step;
    buffer[sample_i] *= level;
}
