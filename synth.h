#ifndef SYNTH_H
#define SYNTH_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>

#include "constants.h"
#include "effect.h"
#include "utils.h"
#include "voice.h"

// Polyphonic synthesizer with n_voices slots.
//
// Synth owns everything about notes: which slot plays which note, the order
// in which notes were started, which slot is given to a new note, and the
// short fade that silences a voice before it is reused. A voice is only
// asked to start, to release, to render a block and to report whether and
// how loudly it still sounds (see the Voice concept in voice.h).
//
// With one voice type, Synth<V>, every slot holds a V. With several,
// Synth<V, More...>, every slot can hold a voice of any of the listed types,
// one at a time, and each note-on says which one it wants: `kind` is the
// position of the type in the list, starting from 0. A slot is then as large
// as the largest of the types. No memory is allocated and no virtual function
// is involved in either case.
//
// Effects (see the Effect concept in effect.h) are not a part of Synth. They
// are given to it when a block is rendered and are applied to the mixed
// signal of all the voices.
template <Voice V, Voice... More>
struct Synth {
    static_assert(((More::block_length == V::block_length) && ...),
                  "the voice types of one Synth must have the same block length");

    static constexpr std::size_t BL = V::block_length;
    static constexpr std::size_t n_kinds = 1 + sizeof...(More);
    static constexpr bool mixed = n_kinds > 1;

    struct None {};
    using Stored = std::conditional_t<mixed, std::variant<V, More...>, V>;
    using Presets = std::conditional_t<mixed, std::tuple<V, More...>, None>;

    struct Slot {
        int note{-1};               // MIDI note being played, -1 if the slot is free
        std::size_t kind{0};        // voice type that plays it
        bool held{false};           // true from note-on until the matching note-off
        uint64_t started_at{0};     // value of note_counter when the note was started

        bool fading{false};         // the voice is being faded out before reuse
        sample_t fade_x{1.0};       // state of the fade curve
        uint32_t fade_left{0};      // samples of fade still to be rendered
        int pending_note{-1};       // note to start once the fade is over, -1 if none
        int pending_velocity{0};
        std::size_t pending_kind{0};
    };

    std::array<Stored, n_voices> voices{};
    std::array<Slot, n_voices> slots{};

    // Only with several voice types: one voice of each type, from which a
    // slot is initialized when it changes its type. Use configure() to set
    // the parameters of a voice type.
    [[no_unique_address]] Presets presets{};

    std::array<sample_t, BL> voice_buffer{};
    std::array<sample_t, BL> mix_buffer{};

    uint64_t note_counter{0};

    // Fade curve: exp(-2u) for u in [0, 1], shifted and scaled to run from
    // 1 to 0, advanced by one multiplication per sample.
    static constexpr sample_t fade_floor = sample_t(0.1353352832366127);    // exp(-2)
    static constexpr sample_t fade_scale = sample_t(1.0) / (sample_t(1.0) - fade_floor);
    sample_t fade_ratio;

    Synth();

    void note_on(int note, int velocity, std::size_t kind = 0);
    void note_off(int note, std::size_t kind = 0);

    void render(sample_t* out);         // BL mono samples

    // BL stereo frames, interleaved, as sample_t or as 16-bit integers. The
    // effects, if there are any, are applied to the mono signal in the given
    // order before it is written to both channels, e.g.,
    //   synth(out, delay, reverb);
    template <Effect... Fx> void operator()(sample_t* out, Fx&... effects);
    template <Effect... Fx> void operator()(int16_t* out, Fx&... effects);

    // Applies f to every voice of type T, e.g.,
    //   synth.configure<FMVoice<16>>([](auto& v) { v.fm_index = 2; });
    template <typename T, typename F>
    void configure(F&& f) {
        if constexpr (mixed) {
            f(std::get<T>(presets));
            for (Stored& stored : voices)
                if (T* voice{std::get_if<T>(&stored)})
                    f(*voice);
        } else {
            for (T& voice : voices)
                f(voice);
        }
    }

private:
    // Calls f with the voice in slot slot_i, whatever its type. With several
    // voice types this is a chain of comparisons on the index of the variant.
    template <typename Self, typename F, std::size_t... I>
    static void visit(Self& self, std::size_t slot_i, F&& f, std::index_sequence<I...>) {
        if constexpr (mixed) {
            auto& stored{self.voices[slot_i]};
            const std::size_t kind{stored.index()};
            ((kind == I ? f(*std::get_if<I>(&stored)) : void()), ...);
        } else {
            f(self.voices[slot_i]);
        }
    }

    template <typename F>
    void visit(std::size_t slot_i, F&& f) { visit(*this, slot_i, f, std::make_index_sequence<n_kinds>{}); }
    template <typename F>
    void visit(std::size_t slot_i, F&& f) const { visit(*this, slot_i, f, std::make_index_sequence<n_kinds>{}); }

    // Makes the slot hold a voice of the given type, copied from its preset.
    template <std::size_t... I>
    void become(std::size_t slot_i, std::size_t kind, std::index_sequence<I...>) {
        ((kind == I ? void(voices[slot_i].template emplace<I>(std::get<I>(presets))) : void()), ...);
    }

    int pick_slot() const;
    void start(std::size_t slot_i, int note, int velocity, std::size_t kind);
    void fade(Slot& slot, sample_t* buffer);
};

template <Voice V, Voice... More>
Synth<V, More...>::Synth():
    fade_ratio{std::exp(sample_t{-2} / static_cast<sample_t>(steal_fade_length - 1))}
{
}

// Chooses the slot for a new note, or -1 if the note has to be dropped.
// A free slot is preferred. Otherwise the quietest voice whose key has
// already been released is taken, the oldest one among equally quiet voices.
// Voices whose key is still held are never taken.
template <Voice V, Voice... More>
int Synth<V, More...>::pick_slot() const {
    int best_free{-1};
    uint64_t best_free_started_at{UINT64_MAX};

    int best_released{-1};
    sample_t best_released_level{1.0};
    uint64_t best_released_started_at{UINT64_MAX};

    for (std::size_t i{0}; i < n_voices; ++i) {
        const Slot& slot{slots[i]};

        if (slot.note == -1) {
            if (slot.started_at < best_free_started_at) {
                best_free = static_cast<int>(i);
                best_free_started_at = slot.started_at;
            }
        } else if (!slot.held && !slot.fading) {
            sample_t level{0.0};
            visit(i, [&level](const auto& voice) { level = voice.level(); });
            const bool quieter{level < best_released_level};
            const bool older{level == best_released_level && slot.started_at < best_released_started_at};

            if (quieter || older) {
                best_released = static_cast<int>(i);
                best_released_level = level;
                best_released_started_at = slot.started_at;
            }
        }
    }

    return best_free != -1 ? best_free : best_released;
}

template <Voice V, Voice... More>
void Synth<V, More...>::start(std::size_t slot_i, int note, int velocity, std::size_t kind) {
    Slot& slot{slots[slot_i]};
    slot.note = note;
    slot.kind = kind;
    slot.held = true;
    slot.started_at = ++note_counter;
    slot.fading = false;
    slot.pending_note = -1;

    if constexpr (mixed) {
        if (voices[slot_i].index() != kind)
            become(slot_i, kind, std::make_index_sequence<n_kinds>{});
    }
    visit(slot_i, [note, velocity](auto& voice) { voice.note_on(note, velocity); });
}

template <Voice V, Voice... More>
void Synth<V, More...>::note_on(int note, int velocity, std::size_t kind) {
    if (kind >= n_kinds)
        return;

    const int slot_i{pick_slot()};
    if (slot_i == -1)
        return;

    Slot& slot{slots[slot_i]};
    if (slot.note == -1) {
        start(static_cast<std::size_t>(slot_i), note, velocity, kind);
    } else {
        // The voice still sounds: fade it out first, then start the new note.
        slot.fading = true;
        slot.fade_x = 1.0;
        slot.fade_left = steal_fade_length;
        slot.pending_note = note;
        slot.pending_velocity = velocity;
        slot.pending_kind = kind;
    }
}

template <Voice V, Voice... More>
void Synth<V, More...>::note_off(int note, std::size_t kind) {
    for (std::size_t i{0}; i < n_voices; ++i) {
        Slot& slot{slots[i]};

        if (slot.pending_note == note && slot.pending_kind == kind) {
            // Released before it started: the fade completes and the slot is freed.
            slot.pending_note = -1;
        } else if (slot.note == note && slot.kind == kind && slot.held) {
            slot.held = false;
            visit(i, [](auto& voice) { voice.note_off(); });
        }
    }
}

template <Voice V, Voice... More>
void Synth<V, More...>::fade(Slot& slot, sample_t* buffer) {
    for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
        sample_t gain{0.0};
        if (slot.fade_left > 0) {
            gain = std::max(sample_t{0}, (slot.fade_x - fade_floor) * fade_scale);
            slot.fade_x *= fade_ratio;
            --slot.fade_left;
        }
        buffer[sample_i] *= gain;
    }
}

template <Voice V, Voice... More>
void Synth<V, More...>::render(sample_t* out) {
    std::fill_n(out, BL, sample_t{0});

    for (std::size_t i{0}; i < n_voices; ++i) {
        Slot& slot{slots[i]};
        if (slot.note == -1)
            continue;

        bool finished{false};
        visit(i, [this, &finished](auto& voice) {
            voice.render(voice_buffer.data());
            finished = !voice.active();
        });

        if (slot.fading) {
            fade(slot, voice_buffer.data());
            finished = finished || slot.fade_left == 0;
        }

        for (std::size_t sample_i{0}; sample_i < BL; ++sample_i)
            out[sample_i] += voice_buffer[sample_i];

        if (finished) {
            if (slot.pending_note != -1) {
                start(i, slot.pending_note, slot.pending_velocity, slot.pending_kind);
            } else {
                slot.note = -1;
                slot.held = false;
                slot.fading = false;
            }
        }
    }
}

template <Voice V, Voice... More>
template <Effect... Fx>
void Synth<V, More...>::operator()(sample_t* out, Fx&... effects) {
    static_assert(((Fx::block_length == BL) && ...),
                  "the effects must have the same block length as the Synth");

    render(mix_buffer.data());
    (effects.process(mix_buffer.data()), ...);

    for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
        out[2 * sample_i] = mix_buffer[sample_i];
        out[2 * sample_i + 1] = mix_buffer[sample_i];
    }
}

template <Voice V, Voice... More>
template <Effect... Fx>
void Synth<V, More...>::operator()(int16_t* out, Fx&... effects) {
    static_assert(((Fx::block_length == BL) && ...),
                  "the effects must have the same block length as the Synth");

    render(mix_buffer.data());
    (effects.process(mix_buffer.data()), ...);

    for (std::size_t sample_i{0}; sample_i < BL; ++sample_i) {
        const int16_t s{sample_t_to_s16(mix_buffer[sample_i])};
        out[2 * sample_i] = s;
        out[2 * sample_i + 1] = s;
    }
}

#endif
