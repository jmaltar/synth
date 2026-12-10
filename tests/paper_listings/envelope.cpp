template <typename E>
concept Envelope = requires(E e, const E ce,
        typename E::Shape& shape,
        sample_t* buffer, sample_t level) {
    E{shape};
    e.gate_on(level);
    e.gate_off();
    e.apply(buffer);
    { ce.active() } -> std::convertible_to<bool>;
    { ce.level() }
        -> std::convertible_to<sample_t>;
};
