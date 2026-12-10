Synth<FMVoice<16>, KarplusStrongVoice<16>> synth;

synth.note_on(60, 100, 0);    // FM voice
synth.note_on(67, 100, 1);    // plucked string
synth.note_off(60, 0);
synth.configure<FMVoice<16>>(
    [](auto& voice) { voice.fm_index = 2; });

// plucked string below middle C, FM voice above
constexpr std::size_t zone(int note) {
    return note < 60 ? 1 : 0;
}

void key_pressed(int note, int velocity) {
    synth.note_on(note, velocity, zone(note));
}
