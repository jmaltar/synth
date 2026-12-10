# synth

A portable sound synthesis engine in ISO C++20 for microcontrollers and desktop computers. It allocates no memory at run time, has no virtual functions, uses no library besides the C++ standard library, and contains no platform-specific `#ifdef`. The same sources are compiled for the Cortex-M4, the Cortex-M7, the ESP32-S3 and x86-64 Linux.

The engine is a polyphonic synthesizer, `Synth`, built on three concepts: a `Voice` makes the sound of one note, an `Envelope` shapes it, and an `Effect` processes the mixed signal. Each of them can be replaced by a type of your own without changing the engine, see [Extending the engine](#extending-the-engine).

It is used as a git submodule by:

- [desktop-synth](https://github.com/jmaltar/desktop-synth), Linux (PortAudio and PortMIDI)
- [stm32f411-synth](https://github.com/jmaltar/stm32f411-synth), STM32F411 BlackPill
- [stm32h723-synth](https://github.com/jmaltar/stm32h723-synth), STM32H723
- [esp32-s3-synth](https://github.com/jmaltar/esp32-s3-synth), ESP32-S3

## A minimal example

```cpp
#include "synth.h"

Synth<FMVoice<16>> synth;

// Called by the audio driver for every block: 16 stereo frames, interleaved.
void audio_callback(int16_t* out) { synth(out); }

// Called by the MIDI input.
void midi_note_on(int note, int velocity) { synth.note_on(note, velocity); }
void midi_note_off(int note) { synth.note_off(note); }
```

The number in `FMVoice<16>` is the block length, i.e., the number of mono samples rendered by one call. The audio driver and the MIDI input are not a part of the engine, they belong to the project that uses it.

## Structure

```
   ┌───────────────────┐  ┌───────────────────┐
   │       Audio       │  │        MIDI       │       the project that
   │     (platform)    │  │     (platform)    │       uses the engine
   └─────────┬─────────┘  └─────────┬─────────┘
             │ a block              │ note on, note off
   ┌─────────▼──────────────────────▼─────────┐      ┌───────────────────┐
   │                  Synth                   ├─────▶│       Effect      │
   │        slots, notes, fade, mixing        │      │   Delay, Reverb   │
   └─────────────────────┬────────────────────┘      └───────────────────┘
                         │
   ┌─────────────────────▼────────────────────┐
   │                  Voice                   │
   │ SimpleVoice, FMVoice, KarplusStrongVoice │
   └─────────┬──────────────────────┬─────────┘
             │                      │
   ┌─────────▼─────────┐  ┌─────────▼─────────┐
   │     Oscillator    │  │      Envelope     │
   │                   │  │ ADSR_LI, ADSR_Ramp│
   └───────────────────┘  └───────────────────┘
```

`Voice`, `Envelope` and `Effect` are C++20 concepts, not base classes. `Synth` is a template over its voice types, and the two voices that use an envelope are templates over the envelope, so every call in the audio path is resolved at compile time.

| File | Contents |
|------|----------|
| `synth.h` | `Synth<V, More...>`: the slots, which note plays where, the fade before a voice is reused, mixing, output |
| `voice.h`, `voice.cpp` | the `Voice` concept, `SimpleVoice`, `FMVoice`, conversion of MIDI notes and velocities |
| `karplus_strong.h` | `KarplusStrongVoice`, a plucked string |
| `adsr.h`, `adsr.cpp` | the `Envelope` concept, `ADSR_LI`, `ADSR_Ramp` |
| `effect.h` | the `Effect` concept, `Delay`, `Reverb` |
| `oscillator.h`, `oscillator.cpp` | `Oscillator`: sine, square, sawtooth and triangle |
| `constants.h` | sample type, sample rate, number of slots, table lengths |
| `utils.h` | conversion to 16-bit samples |

## The three concepts

### Voice

A voice only makes sound. Which note a voice plays, when it was started, whether its key is still held and whether it may be taken for another note is kept by `Synth`.

| A voice provides | Meaning |
|------------------|---------|
| `V::block_length` | mono samples produced by one call to `render()` |
| `note_on(note, velocity)` | start to sound the MIDI note `note` with a velocity from 1 to 127 |
| `note_off()` | the key was released, decay towards silence |
| `render(out)` | write `block_length` mono samples to `out` |
| `active()` | `false` once the voice has become silent |
| `level()` | current loudness in [0, 1] |

How a voice finds out that it has become silent is its own matter. `SimpleVoice` and `FMVoice` ask their envelope, `KarplusStrongVoice` has no envelope and measures its own output.

### Envelope

An envelope multiplies a block of samples by a curve that starts when a key is pressed and ends some time after it is released.

| An envelope provides | Meaning |
|----------------------|---------|
| `E::Shape` | the settings shared by all envelopes of one kind, e.g., the times and the sustain level |
| `E{shape}` | an envelope that follows `shape` |
| `gate_on(level)` | start the attack from `level` |
| `gate_off()` | start the release from the current level |
| `apply(buffer)` | multiply one block of mono samples by the envelope |
| `active()` | `false` once the release has reached zero |
| `level()` | current value in [0, 1] |

To be used with `SimpleVoice` and `FMVoice`, the `Shape` of an envelope additionally has to be initializable from four values, the attack time, the decay time, the sustain level and the release time, in this order. This is a requirement of these two voices and not of the `Envelope` concept; it is stated in their `requires` clause as the concept `ADSRShape`.

### Effect

An effect processes the mixed signal of all the voices. It knows nothing about notes, and `Synth` knows nothing about the tail of an effect: the tail decays in the effect itself, after the voices have become silent.

| An effect provides | Meaning |
|--------------------|---------|
| `E::block_length` | mono samples processed by one call to `process()` |
| `process(block)` | process `block_length` mono samples in place |

## Synth

`Synth<V>` has `n_voices` slots (6 by default), and each slot holds one voice of the type `V`.

**Notes.** `note_on(note, velocity)` chooses a slot for the note:

1. A free slot is preferred, the one whose last note started the earliest.
2. Otherwise the quietest voice whose key has already been released is taken, the oldest one among equally quiet voices. It is first faded to zero over 512 samples (10.7 ms at 48 kHz), and the new note starts when the fade is over.
3. A voice whose key is still held is never taken. If all the slots are held, the note is dropped.

`note_off(note)` releases the slot that plays the note. A note that is released while it still waits for the end of a fade does not start.

**Several voice types.** `Synth<V, More...>` accepts several voice types. Every slot can then hold a voice of any of the listed types, one at a time, and each note says which type it wants by the position of the type in the list:

```cpp
#include "synth.h"
#include "karplus_strong.h"

Synth<FMVoice<16>, KarplusStrongVoice<16>> synth;

void example() {
    synth.note_on(60, 100, 0);      // FM voice
    synth.note_on(67, 100, 1);      // plucked string
    synth.note_off(60, 0);

    // The parameters of all the voices of one type.
    synth.configure<FMVoice<16>>([](auto& voice) { voice.fm_index = 2; });
}
```

The slots are shared, i.e., the polyphony is not divided between the types in advance. A slot is as large as the largest of the types and stores its voice in a `std::variant`, so no memory is allocated and no virtual function is involved. All the voice types of one `Synth` must have the same block length.

**Output.** One call produces one block of `BL` samples, where `BL` is the block length of the voices:

| Call | Output |
|------|--------|
| `synth.render(out)` | `BL` mono samples of the type `sample_t` |
| `synth(out)` with `sample_t* out` | `BL` stereo frames, interleaved |
| `synth(out)` with `int16_t* out` | `BL` stereo frames, interleaved, 16-bit |
| `synth(out, effects...)` | the same, with the effects applied in the given order |

The signal is mono, and the stereo calls write it to both channels.

**Effects.** `Synth` does not own an effect. The effects are objects of the project, and they are given to `Synth` when a block is rendered:

```cpp
#include "synth.h"

Synth<FMVoice<16>> synth;
Delay<16> delay;
Reverb<16> reverb;

void audio_callback(int16_t* out) { synth(out, delay, reverb); }

// The same by hand, for a mono block.
void render_mono(sample_t* block) {
    synth.render(block);
    delay.process(block);
    reverb.process(block);
}
```

**Parameters.** The parameters of a voice are its public members and are set with `configure`. The shape of an envelope is shared by all the voices of one type and is set on the type:

```cpp
#include "synth.h"

using Bell = FMVoice<16, ADSR_Ramp>;        // the second argument chooses the envelope
Synth<Bell> synth;

void setup() {
    // attack in s, decay in s, sustain level, release in s
    Bell::carrier_shape.set(0.01f, 0.2f, 0.7f, 0.5f);
    Bell::modulator_shape.set(0.01f, 0.4f, 0.3f, 0.5f);

    synth.configure<Bell>([](auto& voice) {
        voice.ratio = 2;
        voice.fm_index = 3;
        voice.oscillator.set_table(Wavetable::triangle);
    });
}
```

`Shape::set` computes what the envelope needs in advance (for `ADSR_LI` a table of 1025 samples), so it is not meant to be called from the audio callback.

## Extending the engine

A new voice, a new envelope or a new effect is a type that provides what the concept asks for. It is written in the project that uses the engine, and no file of the engine is changed. The three examples below are complete.

### A new voice

A sine that fades by itself, in 2 s while the key is held and in 0.1 s after it has been released. It has no envelope and reuses the `Oscillator` of the engine.

<!-- example: voice -->
```cpp
#include "synth.h"

template <std::size_t BL>
struct Ping {
    static constexpr std::size_t block_length = BL;

    Oscillator oscillator{sample_rate};
    sample_t freq{0}, gain{0};
    sample_t amplitude{0};          // from 1 down to 0
    sample_t factor{1};             // multiplies the amplitude after every sample

    // Factor with which the amplitude falls by 60 dB in the given time.
    static sample_t fall(sample_t seconds) {
        return std::pow(sample_t(0.001), 1 / (seconds * sample_rate));
    }

    void note_on(int note, int velocity) {
        freq = note_to_hz(note);
        gain = velocity_to_gain(velocity);
        oscillator.phase = 0;       // the sine starts from zero, without a click
        amplitude = 1;
        factor = fall(2);
    }

    void note_off() { factor = fall(sample_t(0.1)); }

    void render(sample_t* out) {
        oscillator(out, BL, freq, gain);
        for (std::size_t i{0}; i < BL; ++i) {
            out[i] *= amplitude;
            amplitude *= factor;
        }
    }

    bool active() const { return amplitude > sample_t(0.001); }
    sample_t level() const { return amplitude; }
};

static_assert(Voice<Ping<16>>);

Synth<Ping<16>> synth;
```

`Synth` frees the slot of a `Ping` when `active()` becomes `false`, i.e., when the amplitude has fallen by 60 dB, and takes the quietest released `Ping` first when all the slots are in use. A full-size voice written in the same way is `KarplusStrongVoice` in `karplus_strong.h`.

### A new envelope

An envelope with straight segments. Its `Shape` consists of the four values, so it can be used with `SimpleVoice` and `FMVoice`.

<!-- example: envelope -->
```cpp
#include "synth.h"

template <std::size_t BL>
struct ADSR_Linear {
    struct Shape {
        sample_t attack_s, decay_s, sustain, release_s;
    };
    enum class Stage { idle, attack, decay, sustain, release };

    const Shape* shape;
    Stage stage{Stage::idle};
    sample_t current{0};            // current value
    sample_t target{0};             // value at the end of the segment
    sample_t step{0};               // change per sample
    uint32_t left{0};               // samples until the end of the segment

    explicit ADSR_Linear(Shape& s): shape{&s} {}

    void gate_on(sample_t level) {
        current = level;
        go(Stage::attack, 1, shape->attack_s);
    }

    void gate_off() {
        if (stage != Stage::idle)
            go(Stage::release, 0, shape->release_s);
    }

    void apply(sample_t* buffer) {
        for (std::size_t i{0}; i < BL; ++i) {
            if (left > 0 && --left == 0) {
                current = target;
                if (stage == Stage::attack)
                    go(Stage::decay, shape->sustain, shape->decay_s);
                else
                    stage = (stage == Stage::decay) ? Stage::sustain : Stage::idle;
            } else if (left > 0) {
                current += step;
            }
            buffer[i] *= current;
        }
    }

    bool active() const { return stage != Stage::idle; }
    sample_t level() const { return current; }

private:
    void go(Stage s, sample_t level, sample_t seconds) {
        stage = s;
        target = level;
        left = std::max(uint32_t{1}, static_cast<uint32_t>(seconds * sample_rate));
        step = (level - current) / static_cast<sample_t>(left);
    }
};

static_assert(Envelope<ADSR_Linear<16>>);

Synth<FMVoice<16, ADSR_Linear>> synth;
```

### A new effect

A one-pole low-pass filter.

<!-- example: effect -->
```cpp
#include "synth.h"

template <std::size_t BL>
struct LowPass {
    static constexpr std::size_t block_length = BL;

    sample_t coefficient{1};        // 1 passes everything
    sample_t state{0};

    // Frequency, in Hz, at which the signal is attenuated by 3 dB
    // (for a frequency far below the sample rate).
    void set_cutoff(sample_t hz) {
        coefficient = 1 - std::exp(-two_pi * hz / sample_rate);
    }

    void process(sample_t* block) {
        for (std::size_t i{0}; i < BL; ++i) {
            state = effect_quiet(state + coefficient * (block[i] - state));
            block[i] = state;
        }
    }
};

static_assert(Effect<LowPass<16>>);

Synth<FMVoice<16>> synth;
LowPass<16> low_pass;

void audio_callback(int16_t* out) { synth(out, low_pass); }
```

A value that an effect keeps from one sample to the next and that decays by itself should go through `effect_quiet`, as `state` does here. It replaces a value below 10^-20 by zero. Without it, a decaying value ends among the denormal numbers and never becomes zero.

## The units that are provided

### Voices

| Voice | Description | Parameters |
|-------|-------------|------------|
| `SimpleVoice<BL, Env>` | one oscillator shaped by one envelope | `oscillator.set_table(...)` for the waveform, the envelope shape `shape` |
| `FMVoice<BL, Env>` | two-operator FM: a sine modulator with its own envelope deviates the frequency of the carrier | `ratio` (modulator to carrier frequency), `fm_index` (modulation depth), `oscillator.set_table(...)` for the carrier, the envelope shapes `carrier_shape` and `modulator_shape` |
| `KarplusStrongVoice<BL, MaxDelay>` | plucked string after Karplus and Strong, tuned with a first-order all-pass filter | `ring_s` and `mute_s`, the times of a 60 dB decay while the key is held (4 s) and after its release (0.1 s) |

`Env` is `ADSR_LI` if it is not given. In `FMVoice` the instantaneous frequency of the carrier is limited to the range from -0.49 to 0.49 of the sample rate; below zero the phase of the carrier runs backwards. `MaxDelay` is the length of the delay line of the string in samples, 1024 by default. It bounds the memory of a voice and its lowest pitch (46.9 Hz at 48 kHz); lower notes are played one or more octaves higher.

### Envelopes

Both envelopes have an attack, a decay, a sustain level and a release, with segments of the same exponential form.

| Envelope | How the curve is produced |
|----------|---------------------------|
| `ADSR_LI<BL>` | the whole curve is rendered once into a table of 1025 samples and read back for every sample with linear interpolation |
| `ADSR_Ramp<BL>` | the curve is advanced once per block, and the samples inside a block are a straight line between two consecutive values; the lengths of the segments are rounded to whole blocks |

### Oscillator

Five waveforms: `Wavetable::sine`, `square`, `saw_incr`, `saw_decr` and `triangle`. The sine is read from a table of 1024 samples with linear interpolation. The other four are computed for every sample and corrected at their discontinuities, the square and the sawtooth waves with PolyBLEP and the triangle wave with BLAMP, in order to reduce aliasing.

An oscillator is called in three ways: `oscillator(freq, gain)` returns one sample, `oscillator(out, length, freq, gain)` fills a block with a constant frequency, and `oscillator(out, length, freqs, gain)` fills a block with one frequency per sample, as `FMVoice` needs it.

### Effects

| Effect | Description | Parameters |
|--------|-------------|------------|
| `Delay<BL, MaxDelay>` | feedback delay | `length` in samples (at most `MaxDelay`, 12000 by default), `feedback` (gain from one repetition to the next, below 1), `mix` (gain of the delayed signal in the output) |
| `Reverb<BL>` | reverberator after Schroeder: four comb filters in parallel, two all-pass filters in series | `set_decay(seconds)` (the time of a 60 dB decay, 1.5 s by default), `mix` (gain of the reverberated signal in the output) |

An effect adds its signal to the unprocessed one, and the headroom of `Synth` is computed only from the number of slots. The level of an effect therefore has to be chosen with its `mix` so that the sum stays within [-1, 1]; the 16-bit output limits the signal to this range.

### Memory

The sizes of the objects on the Cortex-M4 with `sample_t = float`, six slots and a block length of 16:

| Object | Bytes |
|--------|------:|
| `Synth<FMVoice<16>>` | 1,584 |
| `Synth<KarplusStrongVoice<16>>` | 25,368 |
| `Synth<FMVoice<16>, KarplusStrongVoice<16>>` | 29,744 |
| `Delay<16>` | 48,016 |
| `Reverb<16>` | 30,468 |

In addition, the five tables of the oscillator take 20,520 bytes together, the two tables from which the envelope curves are rendered take 8,208 bytes, and every envelope shape of `ADSR_LI` takes 4,136 bytes (`SimpleVoice` has one shape, `FMVoice` two). These are shared by all the voices.

## Compile-time configuration

| Define | Default | Meaning |
|--------|---------|---------|
| `SYNTH_N_VOICES` | 6 | number of slots, i.e., of notes that can sound together |
| `SYNTH_HEADROOM` | `1.0 / n_voices` | gain of one voice at full velocity |
| `SYNTH_SAMPLE_USE_DOUBLE` | not set | `sample_t` is `double` instead of `float` |

The block length is the template argument of the voices and of the effects. The remaining constants are in `constants.h`: the sample rate (48 kHz), the length of the fade before a voice is reused (512 samples) and the lengths of the tables.

## What the engine needs from the platform

- A compiler for C++20 and its standard library. The engine includes only `<algorithm>`, `<array>`, `<cmath>`, `<concepts>`, `<cstddef>`, `<cstdint>`, `<numbers>`, `<tuple>`, `<type_traits>`, `<utility>` and `<variant>`.
- The three source files `adsr.cpp`, `oscillator.cpp` and `voice.cpp` in the build.
- A function that is called for every block of audio, and a source of note-on and note-off events. Both are written in the project that uses the engine.

The engine does not need a clock, a heap, exceptions or run-time type information. The tables of the oscillator and of the envelopes are computed when the first object that needs them is constructed, i.e., before `main` for objects with static storage.

## Limits

- The signal is mono.
- The sample rate is a constant of the engine, not a parameter of an object.
- The voice types of a `Synth` are fixed at compile time, and all of them have the same block length.
- A note is identified by its number together with its voice type, so the same note can sound once per type.
- An effect cannot be asked whether it still sounds.
- The headroom does not account for effects.
- The lengths of the six delay lines of `Reverb` are fixed in samples and chosen for 48 kHz.

## Versions

The tag `v1-submitted` marks the engine as it was described in the submitted manuscript. Since then:

- The voices are no longer derived from a base class with virtual functions. `Voice` is a concept, and `Synth` keeps everything about notes, including the fade before a voice is reused.
- The envelope is a concept with two implementations, `ADSR_LI` and `ADSR_Ramp`.
- `KarplusStrongVoice`, a voice without an envelope, was added.
- `Synth` accepts several voice types.
- Effects were added: the `Effect` concept, `Delay` and `Reverb`.
- `FMVoice` stays in tune for a modulation index above 1: the instantaneous frequency of its carrier may become negative, and the phase then runs backwards.
- The engine no longer needs a clock from the platform (`ticks_by_far()` is removed), it requires C++20 instead of C++17, and it no longer uses `M_PI`, which is not a part of ISO C++.

## Tests and measurements

- [`tests/`](tests/README.md): the tests of the engine. `tests/run.sh` builds them on a desktop computer, compares the engine with the version of the tag `v1-submitted`, inspects the code generated for the target processors and compiles every listing of this README.
- [`bench/`](bench/README.md): the measurement firmware for the three boards as patches of the three firmware projects, the scripts that build, record and evaluate it, and the recorded output of the measurements. `python3 bench/boards.py` prints the tables from it.
