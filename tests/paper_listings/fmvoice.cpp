template <std::size_t BL,
    template <std::size_t> class Env = ADSR_LI>
    requires Envelope<Env<BL>>
        && ADSRShape<typename Env<BL>::Shape>
struct FMVoice {
    static constexpr std::size_t block_length
        = BL;

    // shared by all the voices of this type
    static inline constinit
    typename Env<BL>::Shape carrier_shape{
        sample_t(0.1), sample_t(0.1),
        sample_t(0.8), sample_t(1.5)};
    static inline constinit
    typename Env<BL>::Shape modulator_shape{
        sample_t(0.2), sample_t(0.5),
        sample_t(0.7), sample_t(0.3)};

    Oscillator oscillator{sample_rate};
    Env<BL> envelope{carrier_shape};

    Oscillator modulator{sample_rate, 0.0,
                         Wavetable::sine};
    Env<BL> modulator_envelope{modulator_shape};

    sample_t ratio{1.0};
    sample_t fm_index{1.0};

    sample_t freq{0.0};
    sample_t gain{0.0};
    sample_t freq_modulator{0.0};
    sample_t gain_modulator{1.0};

    std::array<sample_t, BL> modulator_buffer{};

    void note_on(int note, int velocity) {
        freq = note_to_hz(note);
        freq_modulator = ratio * freq;
        gain = velocity_to_gain(velocity);
        envelope.gate_on(sample_t{0});
        modulator_envelope.gate_on(
            modulator_envelope.level());
    }

    void note_off() {
        envelope.gate_off();
        modulator_envelope.gate_off();
    }

    void render(sample_t* out) {
        const sample_t max_freq =
            sample_rate * sample_t(0.49);
        const sample_t deviation =
            fm_index * freq_modulator;

        modulator(modulator_buffer.data(), BL,
            freq_modulator, gain_modulator);
        modulator_envelope.apply(
            modulator_buffer.data());

        for (sample_t& f : modulator_buffer)
            f = std::clamp(freq + deviation * f,
                -max_freq, max_freq);

        oscillator(out, BL,
            modulator_buffer.data(), gain);
        envelope.apply(out);
    }

    bool active() const {
        return envelope.active();
    }
    sample_t level() const {
        return envelope.level();
    }
};
