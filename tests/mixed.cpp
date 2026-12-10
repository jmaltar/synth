// Two voice types in one Synth, against the same notes played on a Synth of
// one type. Writes raw mono float files into the directory given as argument.
// Built twice: with -DSYNTH_N_VOICES=4 and with -DSYNTH_N_VOICES=1.
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>
#include "synth.h"
#include "karplus_strong.h"

using FM = FMVoice<16>;
using String = KarplusStrongVoice<16>;
using Simple = SimpleVoice<16>;
constexpr std::size_t fm_kind = 0, string_kind = 1, simple_kind = 2;

// A keyboard split: the rule that maps a key to a voice type lives in the
// caller, the engine only receives the kind. String below note 48, FM voice
// from 48 to 71, oscillator voice from 72 on.
constexpr std::size_t zone(int note) { return note < 48 ? string_kind : note < 72 ? fm_kind : simple_kind; }
constexpr int B = 3000;     // blocks per second at 48 kHz / 16

struct Event { int block; bool on; int note; std::size_t kind; };
using Events = std::vector<Event>;

// Renders the events whose kind passes the filter (-1: all of them). If
// to_kind_0 is set, every event is sent as kind 0, for a Synth of one type.
template <typename S>
void render(S& synth, const Events& events, int n_blocks, const std::string& path, int only_kind = -1, bool to_kind_0 = false) {
    FILE* f{std::fopen(path.c_str(), "wb")};
    float buffer[16];
    std::size_t e{0};
    for (int b{0}; b < n_blocks; ++b) {
        for (; e < events.size() && events[e].block == b; ++e) {
            const Event& ev{events[e]};
            if (only_kind != -1 && ev.kind != static_cast<std::size_t>(only_kind)) continue;
            const std::size_t kind{to_kind_0 ? 0 : ev.kind};
            if (ev.on) synth.note_on(ev.note, 100, kind); else synth.note_off(ev.note, kind);
        }
        synth.render(buffer);
        std::fwrite(buffer, sizeof(float), 16, f);
    }
    std::fclose(f);
}

Events as_kind(Events events, std::size_t kind) {
    for (Event& ev : events) ev.kind = kind;
    return events;
}

template <typename S>
double ns_per_block(S& synth) {
    float buffer[16];
    for (int note : {60, 64, 67, 71}) synth.note_on(note, 100, 0);
    for (int b{0}; b < 3000; ++b) synth.render(buffer);
    double best{1e30}, sink{0};
    for (int run{0}; run < 20; ++run) {
        const auto t0{std::chrono::steady_clock::now()};
        for (int b{0}; b < 100000; ++b) { synth.render(buffer); sink += buffer[0]; }
        const double ns{std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / 100000};
        if (ns < best) best = ns;
    }
    if (sink == 12345.0) std::puts("");
    return best;
}

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const std::string out{argv[1]};

    if (n_voices == 4) {
        // The sequences "steal" and "retrigger" of render.cpp.
        const Events steal{{0,1,60,0},{1,1,64,0},{2,1,67,0},{3,1,71,0},{B,0,67,0},{B+B/4,0,71,0},
                           {B+B/2,1,74,0},{B+B/2+5,1,77,0},{3*B,0,60,0},{3*B,0,64,0},{3*B,0,74,0},{3*B,0,77,0}};
        const Events retrigger{{0,1,60,0},{1,1,64,0},{2,1,67,0},{3,1,71,0},{B,0,67,0},{B+100,1,67,0},{B+105,0,67,0},
                               {2*B,0,60,0},{2*B,0,64,0},{2*B,0,71,0}};
        for (const auto& [name, events] : {std::pair{"steal", steal}, std::pair{"retrigger", retrigger}}) {
            { Synth<FM, String>* s{new Synth<FM, String>}; render(*s, as_kind(events, fm_kind), 6*B, out + "/mixed_fm_" + name + ".f32"); delete s; }
            { Synth<FM>* s{new Synth<FM>}; render(*s, events, 6*B, out + "/mixed_fm_" + name + "_ref.f32"); delete s; }
            { Synth<FM, String>* s{new Synth<FM, String>}; render(*s, as_kind(events, string_kind), 6*B, out + "/mixed_string_" + name + ".f32"); delete s; }
            { Synth<String>* s{new Synth<String>}; render(*s, events, 6*B, out + "/mixed_string_" + name + "_ref.f32"); delete s; }
        }

        // Two FM notes and two string notes at the same time.
        const Events both{{0,1,60,fm_kind},{10,1,67,string_kind},{B/2,1,64,fm_kind},{B/2+10,1,71,string_kind},
                          {2*B,0,60,fm_kind},{2*B,0,67,string_kind},{2*B+B/2,0,64,fm_kind},{2*B+B/2,0,71,string_kind}};
        { Synth<FM, String>* s{new Synth<FM, String>}; render(*s, both, 5*B, out + "/mixed_both.f32"); delete s; }
        { Synth<FM>* s{new Synth<FM>}; render(*s, both, 5*B, out + "/mixed_both_fm.f32", fm_kind, true); delete s; }
        { Synth<String>* s{new Synth<String>}; render(*s, both, 5*B, out + "/mixed_both_string.f32", string_kind, true); delete s; }

        // All four slots held, two of each type; then one more note of each
        // type and a note of a type that does not exist.
        Events held{{0,1,60,fm_kind},{1,1,64,string_kind},{2,1,67,fm_kind},{3,1,71,string_kind},
                    {2*B,0,60,fm_kind},{2*B,0,64,string_kind},{2*B,0,67,fm_kind},{2*B,0,71,string_kind}};
        Events more{held};
        more.insert(more.begin() + 4, {{B/2,1,74,string_kind},{B/2+1,1,76,fm_kind},{B/2+2,1,77,2},{B,0,74,string_kind},{B,0,76,fm_kind}});
        { Synth<FM, String>* s{new Synth<FM, String>}; render(*s, held, 5*B, out + "/mixed_held.f32"); delete s; }
        { Synth<FM, String>* s{new Synth<FM, String>}; render(*s, more, 5*B, out + "/mixed_held_more.f32"); delete s; }

        // Keyboard split with three voice types in one Synth: two keys in the
        // lowest zone, one in the middle and one in the highest.
        Events split{{0,1,40,0},{10,1,43,0},{20,1,55,0},{30,1,76,0},{2*B,0,40,0},{2*B,0,43,0},{2*B,0,55,0},{2*B,0,76,0}};
        for (Event& ev : split) ev.kind = zone(ev.note);
        { auto* s{new Synth<FM, String, Simple>}; render(*s, split, 5*B, out + "/mixed_split.f32"); delete s; }
        { Synth<FM>* s{new Synth<FM>}; render(*s, split, 5*B, out + "/mixed_split_fm.f32", fm_kind, true); delete s; }
        { Synth<String>* s{new Synth<String>}; render(*s, split, 5*B, out + "/mixed_split_string.f32", string_kind, true); delete s; }
        { Synth<Simple>* s{new Synth<Simple>}; render(*s, split, 5*B, out + "/mixed_split_simple.f32", simple_kind, true); delete s; }
        std::printf("sizeof on this computer: Synth<FM, String, Simple> %zu\n", sizeof(Synth<FM, String, Simple>));

        // The same note on both types; the note-off of one type must not release the other.
        {
            Synth<FM, String>* s{new Synth<FM, String>};
            float buffer[16];
            s->note_on(60, 100, fm_kind); s->note_on(60, 100, string_kind);
            for (int b{0}; b < 100; ++b) s->render(buffer);
            s->note_off(60, string_kind);
            std::printf("note 60 on both types, note-off for the string: FM slot held %d, string slot held %d\n", s->slots[0].held, s->slots[1].held);
            s->note_off(60, fm_kind);
            std::printf("then note-off for the FM voice: FM slot held %d, string slot held %d\n", s->slots[0].held, s->slots[1].held);
            delete s;
        }

        // Cost of the dispatch, as an indication only.
        Synth<FM>* one{new Synth<FM>}; Synth<FM, String>* two{new Synth<FM, String>};
        const double ns_one{ns_per_block(*one)}, ns_two{ns_per_block(*two)};
        std::printf("four held FM notes, ns per block of 16 samples on this computer: Synth<FM> %.1f, Synth<FM, String> %.1f\n", ns_one, ns_two);
        std::printf("sizeof on this computer: Synth<FM> %zu, Synth<String> %zu, Synth<FM, String> %zu\n",
                    sizeof(Synth<FM>), sizeof(Synth<String>), sizeof(Synth<FM, String>));
        delete one; delete two;
    }

    if (n_voices == 1) {
        // One slot changes its type while it sounds: FM note 57 held for 1 s,
        // string note 64 pressed 10 ms after the release.
        const Events change{{0,1,57,fm_kind},{B,0,57,fm_kind},{B+30,1,64,string_kind},{2*B,0,64,string_kind}};
        { Synth<FM, String>* s{new Synth<FM, String>}; render(*s, change, 4*B, out + "/mixed_change.f32"); delete s; }
        { Synth<FM>* s{new Synth<FM>}; render(*s, change, 4*B, out + "/mixed_change_fm.f32", fm_kind, true); delete s; }
        // The string note alone, pressed at block 0 and released after the same time.
        const Events alone{{0,1,64,0},{2*B-(B+30+32),0,64,0}};
        { Synth<String>* s{new Synth<String>}; render(*s, alone, 3*B, out + "/mixed_change_string.f32"); delete s; }

        // Parameters set with configure() survive a change of type: FM note
        // with a square carrier, then a string note, then the FM note again.
        const Events again{{0,1,60,fm_kind},{B/2,0,60,fm_kind},{5*B/2,1,64,string_kind},{3*B,0,64,string_kind},
                           {7*B/2,1,60,fm_kind},{4*B,0,60,fm_kind}};
        const auto square{[](auto& v) { v.oscillator.set_table(Wavetable::square); v.fm_index = 2; }};
        { Synth<FM, String>* s{new Synth<FM, String>}; s->configure<FM>(square); render(*s, again, 6*B, out + "/mixed_again.f32"); delete s; }
        { Synth<FM>* s{new Synth<FM>}; s->configure<FM>(square); render(*s, again, 6*B, out + "/mixed_again_fm.f32", fm_kind, true); delete s; }
        { Synth<FM>* s{new Synth<FM>}; render(*s, again, 6*B, out + "/mixed_again_fm_default.f32", fm_kind, true); delete s; }
    }
    return 0;
}
