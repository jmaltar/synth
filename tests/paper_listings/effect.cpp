template <typename E>
concept Effect = requires(E e, sample_t* block) {
    { E::block_length }
        -> std::convertible_to<std::size_t>;
    e.process(block);
};

Synth<FMVoice<16>> synth;
Delay<16> delay;
Reverb<16> reverb;

void audio_callback(int16_t* out) {
    synth(out, delay, reverb);
}
