template <typename V>
concept Voice = requires(V v, const V cv,
        int note, int velocity, sample_t* out) {
    { V::block_length }
        -> std::convertible_to<std::size_t>;
    v.note_on(note, velocity);
    v.note_off();
    v.render(out);
    { cv.active() } -> std::convertible_to<bool>;
    { cv.level() }
        -> std::convertible_to<sample_t>;
};
