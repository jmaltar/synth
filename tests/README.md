# Tests of the engine

`run.sh` builds small programs against the engine, runs them and prints what it found. It is not a test framework: every check prints the numbers it measured, and the sections below say which lines have to read as they do. The numbers that the README of the engine and the paper give about the engine itself are in this output.

```
./run.sh
```

A run takes about half a minute. The engine is the parent of this directory; `ENGINE=<directory>` selects another one. Binaries and renders go to `build/` in this directory, or to the directory given with `WORK=<directory>`; that directory is deleted and created again by every run. Nothing is written elsewhere.

## What is needed

- `g++` with C++20 (the output below is that of GCC 15), `git`, `python3` with `numpy`.
- For the code of the target processors: `arm-none-eabi-g++` (Cortex-M4 and Cortex-M7) and `xtensa-esp32s3-elf-g++` (ESP32-S3; on the `PATH`, or where ESP-IDF installs it, below `~/.espressif/tools`). Without a compiler, the lines that need it print `not found, skipped`.
- For the comparisons with the submitted engine: the git tag `v1-submitted`. Without it (for example in a downloaded archive) the script says so in its first line and skips them.

## The checks

**1. Submitted engine against the present engine.** Twenty-four note sequences (two voices, three waveforms, four sequences) are rendered with both. The twelve in which no sounding slot gets a new note (`plain`, `drop`) are bit-identical; the other twelve (`retrigger`, `steal`) differ, and check 2 shows where.

```
bit-identical renders: 12 of 24
```

**2. The same, with the new note delayed by one block.** In a copy of the engine a slot that is taken starts its new note one block later, as the submitted engine did. The six sequences in which a slot is taken then differ from the submitted engine only in the 12 ms after the slot is taken.

```
  FMVoice_steal_sine             max|diff| = 4.79e-04   differs only in 1.5000-1.5123 s
```

**3. Envelope curves.** `ADSR_LI` (table) and `ADSR_Ramp` against the exponential curve they approximate: largest difference and largest step between two samples.

```
  carrier, block 16                      0.0390        0.0000             0.00606  0.00048
```

**4. Renders with the ramp envelope.** The sequences of check 1 with `ADSR_Ramp`: peak and largest jump next to those of the table envelope; every line ends with `silent at the end: True`.

**5. Cost of the two envelopes** on this computer, in nanoseconds per sample. The values depend on the computer; the ramp is the cheaper one.

**6. Code for the target processors.** The engine compiled with `-O2` for the Cortex-M4, the Cortex-M7 and the ESP32-S3. For the present engine (`v2`) every line reads

```
vtables 0, indirect calls 0, double-precision library calls 0
```

and the largest stack frame of a function is 176 bytes (18,512 in the submitted engine, which also does not compile for this target as strict ISO C++17).

**7. Plucked-string voice, one held note.** Pitch of the notes 33 to 117 (within 0.4 cents up to note 105), and the time after which the voice frees its slot.

**8. Plucked-string voice in `Synth`.** A sounding voice is taken by a new note (fade of 512 samples, pitch of the new note), a note is dropped when all slots are held, and three note sequences end in silence. Every line that ends in `True` or `False` has to end in `True`; `compiler warnings in karplus_strong.h` is 0.

**9. Several voice types in one `Synth`.** A `Synth` with two types in which only one is played is identical to a `Synth` of that type; two types together, and a keyboard split with three types, differ from the sum of the separate renders by rounding only (`5.2e-08`, `4.5e-08`); a slot changes its type through the fade; `configure()` reaches the voices of one type. The line `to one that is not configured: False` is the only one that has to say `False`.

**10. Effects.** `synth(out, delay, reverb)` against the same steps by hand, the repetitions of the delay, the decay time of the reverberator (`0.50`, `1.50`, `3.00` s for `set_decay` of 0.5, 1.5 and 3), the end of a tail at exactly zero, and the same without the replacement of small values (`effect_quiet`), where the tail ends in subnormal numbers. The line `and to the two effects by hand in the other order: False` has to say `False`. The times per block depend on the computer.

**11. The examples of the README.** Every C++ listing of the README of the engine is compiled alone, and its three extension examples (a voice, an envelope, an effect) are run.

```
  C++ listings in the README: 7; compiled alone without errors: 7 for this computer (warnings with -Wall -Wextra: 0), 7 for the Cortex-M4
```

**12. Compiler messages.** What `g++` reports when a type does not meet a requirement of the engine: a voice without `level()`, voices or effects with different block lengths, a type without `process()` given as an effect, and others (`diagnostics/`). The first line names the missing expression:

```
  a voice without level()                          : no_level.cpp:10: template constraint failure for ...; voice.h:33: the required expression ‘cv.level()’ is invalid
```

The wording of the messages and the line numbers follow the compiler version and the engine sources.

**13. The listings of the paper.** `paper_listings/` holds the C++ listings of the paper, one file each. Every listing is cut into pieces at its empty lines, and every piece has to occur, apart from comments and white space, in the headers of the engine, in a listing of its README, or in `paper_usage.cpp`, which is compiled.

```
  pieces not found in any source: 0 of 34
```

**14. Pitch of the FM voice.** A note of 440 Hz with modulation index 1, 2 and 3. The present engine has its strongest components at 440, 880, 1320 and 1760 Hz for every index. The submitted engine did so only for index 1 (for index 2 the components are at 29, 469, 909 and 1349 Hz).

## Files

| File | Contents |
|------|----------|
| `run.sh` | all the checks |
| `render.cpp`, `envelope_curve.cpp`, `compare.py` | checks 1 to 4 |
| `envelope_cost.cpp` | check 5 |
| `target_v1.cpp`, `target_v2.cpp`, `target_string.cpp`, `target_mixed.cpp`, `target_effects.cpp` | translation units for the target processors (checks 6, 10, 11) |
| `string_voice.cpp`, `string_voice.py` | checks 7 and 8 |
| `mixed.cpp`, `mixed.py` | check 9 |
| `effects.cpp`, `effects.py` | check 10 |
| `readme.py`, `readme_run.cpp`, `envelope_other_shape.cpp` | check 11 |
| `diagnostics/` | one source file per case of check 12 |
| `paper_listings/`, `paper_listings.py`, `paper_usage.cpp` | check 13 |
| `fm_pitch.cpp`, `fm_pitch.py` | check 14 |
