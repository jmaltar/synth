# Measurements on the boards

The measurement ("bench") firmware for the three boards, the scripts that build, record and evaluate it, and the recorded output of the measurements. `boards.py` prints the measurements as tables from `results/`; the times per block and the numbers of voices that the paper gives are taken from them.

| Path | Contents |
|------|----------|
| `shared/synth_bench.h` | the bench firmware, the part that is the same on every board |
| `shared/synth_bench_cortex_m.h` | what the two STM32 ports have in common (cycle counter, stack mark, counters of the USB interrupt) |
| `shared/bench.cmake` | the build options, with the same names and meanings on every board |
| `shared/bench_host.cpp` | the bench compiled for a desktop computer from the same header, with a fake cycle counter; used by the tests and by the build script |
| `patches/` | one patch per firmware project: the port of the board and the calls of the bench |
| `host/bench_build.py` | builds every firmware of the matrix and writes a manifest |
| `host/bench_record.py` | records the serial output of a board with time stamps |
| `host/bench_parse.py` | reads a log, checks it and writes tables |
| `host/run_one.py`, `host/run_matrix.py` | flash, record and parse one build, or all builds of a group |
| `host/audio_check.py` | looks for dropouts in a recording of the line output |
| `host/test_bench.py`, `host/test_audio_check.py` | tests of the format and of the host scripts, without a board |
| `checklists/` | per board: connections, flashing, what a healthy run looks like, how an overload shows; `audio.md`: recording the line output |
| `boards.py` | prints the tables from `results/` |
| `results/` | the logs of the runs and what the parser made of them |

The firmware projects are [stm32f411-synth](https://github.com/jmaltar/stm32f411-synth), [stm32h723-synth](https://github.com/jmaltar/stm32h723-synth) and [esp32-s3-synth](https://github.com/jmaltar/esp32-s3-synth).

## What the firmware measures

A bench firmware is the firmware of the project with one change: where the audio callback calls the synthesizer, it calls `Bench::block(out)`. One build measures one configuration (engine version, voice type, envelope, block length, number of slots, effects, compiler flags). The notes are not received over MIDI; they come from a schedule that is compiled in, so every run of a build plays the same notes in the same blocks. The firmware starts the schedule after reset, prints its results on the UART and ends with a `D` line. It receives nothing.

**The timed call.** In the audio context (the DMA interrupt on the STM32 boards, the audio task on the ESP32-S3), `block()` (1) applies the note events that are due, (2) reads the cycle counter of the processor, (3) calls the engine exactly as the normal firmware does, `synth(out)` or `synth(out, effects...)`, (4) reads the counter again and (5) updates the statistics of the current window. Only step 3 lies between the two readings. All values are cycles of the processor; nothing is subtracted. The cost of reading the counter and of the bookkeeping is measured at start and printed (`timer_ovh`, `stats_ovh`), and the cycles `block()` spends outside the timed call are reported per window (`ovh`).

**Windows.** A scenario is a sequence of windows, each a fixed number of blocks during which the schedule does not change the notes after the first block. For every window the firmware prints one `W` line with the number of blocks (`nb`), the smallest and the largest timed call (`min`, `max`), their sum and sum of squares (`sum`, `sumsq`), the number of notes held (`n`) and of slots that hold a note (`act_min`, `act_max`); one `B` line with a histogram of 32 bins; and one `X` line with the eight largest values and their blocks. Some windows are traced: the first 256 values are printed as they were (`T` lines).

**Did the output keep up?** Four counters and one gauge per window:

| Field | Meaning |
|-------|---------|
| `over` | blocks whose timed call took longer than the nominal block period (`budget`) |
| `late` | blocks that started too long after the previous one |
| `lag` | how far the output hardware had advanced when a block had been rendered, at its largest in the window |
| `miss` | times the hardware sent samples that were not rendered in time |
| `xrun` | events the audio driver itself reports (ESP32-S3) |

What `late`, `lag` and `miss` are on a board depends on how it hands blocks to its DAC; the notes in `checklists/` say it for each board. The parser adds `slip`: the block periods a window took, minus its number of blocks. "The output kept up" in a window means that `over`, `late`, `miss`, `xrun` and `slip` are all 0.

**Printing.** Finished windows wait in a queue and are printed by `Bench::poll()` in the main loop (STM32) or in a task of low priority on the other core (ESP32-S3), never from the audio context. If printing falls behind, windows are dropped and counted (`dropped`), and the parser reports it.

**Memory.** On the STM32 boards the RAM between the static data and the stack pointer is filled with a pattern before the constructors run; `stack_boot` is the deepest stack before `main()`, `stack_run` the deepest since reset, and `ram` and `static` are printed with them. On the ESP32-S3 the firmware prints the smallest free stack of the audio task and the free heap.

**Two engines.** `BENCH_ENGINE=1` builds the same harness around the submitted engine (git tag `v1-submitted`), so that both engines are measured with the same schedule, the same counter and the same statistics.

### Scenarios

Times are fixed in milliseconds and converted to blocks, so a window lasts the same time for every block length. Notes have velocity 100, and all parameters of voices and effects are the defaults of the engine.

| Scenario | What happens | Windows |
|----------|--------------|---------|
| `sweep` | idle; then for every slot one more note is started and held; at the end all notes are released | `I0` 1 s; per note `T` 0.7 s (traced) and, after 0.1 s, `S` 3 s; `R` 1.5 s; `I1` 0.5 s |
| `burst` | all slots started in one block; all released in one block; 0.3 s later all slots taken by new notes while the old ones still sound; released | `I0`, `T`, `S`, `R`, `X`, `S2`, `R2` |
| `together` | for four notes and n = 1 to all slots: n notes started in one block | `F` 20 ms (traced), `G` 100 ms, `R` 50 ms |
| `together_alt` | the same with the voice types alternating | as `together` |
| `typechange` | all slots filled with one voice type and released; 10 ms later one slot or all slots are taken by notes of the other type, or of the same type as the control; eight variants, 50 times each | 40 ms (traced) |
| `tail` | a chord for 1 s, then silence | `C` 1 s, `R` 0 to 5 s, `N` 5 to 10 s, `D1` to `D6` of 5 s each, up to 40 s |
| `long` | `BENCH_LONG_N` notes held for `BENCH_LONG_S` seconds (8 notes, 30 minutes) | `T` 1 s, `L` windows of 60 s, `R` |
| `audio` | for a rising number of voices n: two pure sine voices for 1 s, then n - 2 further voices with velocity 0, i.e., computed and silent, held for `BENCH_AUDIO_S` seconds; for a recording of the line output | `A0` 1 s, `A1` 1 s (traced), `A` in windows of at most 60 s |

Every scenario is repeated three times in a run (`audio` once). Default scenarios: `sweep` and `burst`; the string voice alone `together`; two voice types in one `Synth` `sweep`, `together`, `together_alt`, `typechange`; a build with an effect `sweep`, `tail`.

From the `S` windows of the sweep the parser fits a line, cycles per block = fixed part + n × cycles per voice. With more slots than the board can play, one sweep passes the limit of the board, and the parser reports the largest number of voices up to which the output kept up in every window.

### Output format

Every line of the bench is `SB1 <type> key=value ... *hh`, where `hh` is the exclusive-or of all characters before the `*` as two hexadecimal digits. 115200 baud, 8N1. Lines that do not start with `SB1 ` (boot messages) are not from the bench.

| Type | Contents |
|------|----------|
| `H1` to `H7` | the configuration, once at start: board, processor and its frequency; engine version and the hashes of the engine sources and of `synth_bench.h`; compiler, flags; voice, envelope, block length, slots, effects, `budget`; the state of the board (clocks, caches, interrupt priorities, RAM); the scenarios |
| `W`, `B`, `X` | one window: statistics, histogram, largest values |
| `T` | raw values of a traced window, 16 per line |
| `O` | only with `BENCH_OLD_WINDOW=1`: the free-running window of 3 s that the submitted firmware reported |
| `E` | one repetition of a scenario has ended: windows, blocks, dropped windows, stack |
| `D` | everything has ended; repeated every 10 s |

The comments in `shared/synth_bench.h` describe every field.

## Applying a patch

A patch adds the port of the board (`bench_port.h`) to a firmware project and puts the calls of the bench into its `main.cpp` and build files. Everything it adds to an existing file is inside `#if SYNTH_BENCH` or `if(SYNTH_BENCH)`: without `-DSYNTH_BENCH=ON` a patched project builds its normal firmware.

| Project | Changed | New |
|---------|---------|-----|
| `stm32f411-synth` | `CMakeLists.txt`, `Core/Src/main.cpp`, `Core/Src/stm32f4xx_it.c` | `Core/Inc/bench_port.h` |
| `stm32h723-synth` | `CMakeLists.txt`, `Core/Src/main.cpp`, `Core/Src/stm32h7xx_it.c` | `Core/Inc/bench_port.h` |
| `esp32-s3-synth` | `main/CMakeLists.txt`, `main/main.cpp` | `main/bench_port.h`, `sdkconfig.bench.submitted` |

The patches fit the versions of the three projects that use this version of the engine. Below, `SW` is the directory that holds the engine and the three projects next to each other. We apply the patches to copies, so that the projects stay as they are:

```
mkdir -p ~/bench-projects
for p in stm32f411-synth stm32h723-synth esp32-s3-synth; do
    rsync -a --exclude build $SW/$p/ ~/bench-projects/$p/
    (cd ~/bench-projects/$p && patch -p1 < $SW/synth/bench/patches/$p.patch) || break
done
```

To apply a patch in a project itself and to take it out again:

```
cd $SW/stm32f411-synth
patch -p1 --dry-run < ../synth/bench/patches/stm32f411-synth.patch     # every line must be "checking file ..."
patch -p1 < ../synth/bench/patches/stm32f411-synth.patch
patch -p1 -R < ../synth/bench/patches/stm32f411-synth.patch            # also removes the files the patch created
```

Use `patch`, not `git apply`: three of the patched files of the STM32 projects have CRLF line ends, and the patches keep them.

## Building

```
python3 host/test_bench.py          # 0 failures expected, about 30 s
python3 host/bench_build.py --projects ~/bench-projects --engine $SW/synth --out ~/bench-builds
```

`bench_build.py` builds every build of the matrix for every board into `<out>/<board>/<id>/` and writes `<out>/manifest.csv`: per build its options, the sizes of the linked program, `sizeof` of the synthesizer and of the effects, whether the flags that the firmware will report agree with the command lines of the build system, the duration of its schedule (`run_s`), the SHA-256 of the ELF file and the command that flashes it. Nothing is flashed, and the projects and the engine are only read. It needs what the projects need (`arm-none-eabi-gcc`, CMake and Ninja for the two STM32 projects, ESP-IDF for the ESP32-S3) and `g++`.

- `--list` prints the matrix without building: 142 builds, 52 for the STM32F411, 50 for the STM32H723, 40 for the ESP32-S3.
- `--boards`, `--groups` and `--only <regular expression>` select builds. The groups are `required` and `plan` (the main matrix), `optional` (sensitivity and control builds), `fit` (two voice types and effects in the RAM of the STM32F411) and `audio` (the builds for the recording of the line output).
- `--define NAME=VALUE` changes an option of the selected builds and needs `--suffix=<text>`, which is appended to their ids, for example `--only '^CORE-fm-li-16$' --define BENCH_SLOTS=60 --define BENCH_SCENARIOS=sweep --suffix=-limit`.
- The submitted engine is built from a copy of the tag `v1-submitted` in `<out>/engine-v1`, and the engine without `effect_quiet` (the builds `EXT-B-NQ-*`) from a copy in `<out>/engine-v2-noquiet` in which that one function returns its argument.

The names of the builds: `CORE-<voice>-<envelope>-<block length>` is the plain synthesizer with 16 slots (`fmvirt`: the FM voice rendered through one virtual call per block); `V1U` is the submitted engine with the same flags, `V1S` with the flags of the submitted firmware; `EXT-A` are the builds with six slots, the string voice and two voice types; `EXT-B` those with effects (`NQ`: without `effect_quiet`); `CACHE` and `AXI` change the caches and the placement of the data on the STM32H723; `OPT` changes one option of the compiler or of the board. The defaults are engine v2, `-O2` on every file, no `-ffast-math`, no link-time optimization, `-std=c++20`, `float`, the FM voice with `ADSR_LI`, a block of 16, 16 slots and no effect.

The options are listed, with their meanings, at the top of `shared/bench.cmake`. A single build by hand:

```
cmake -S ~/bench-projects/stm32f411-synth -B <build directory> -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE=~/bench-projects/stm32f411-synth/cmake/gcc-arm-none-eabi.cmake \
      -DSYNTH_DIR=$SW/synth -DSYNTH_BENCH=ON -DBENCH_DIR=$SW/synth/bench/shared \
      -DBENCH_ID=my-run -DBENCH_ENV=RAMP -DBENCH_BL=64
idf.py -C ~/bench-projects/esp32-s3-synth -B <build directory> -D IDF_TARGET=esp32s3 -D SDKCONFIG=<build directory>/sdkconfig \
      -D SYNTH_DIR=$SW/synth -D SYNTH_BENCH=ON -D BENCH_DIR=$SW/synth/bench/shared -D BENCH_ID=my-run build
```

## Flashing, recording and parsing

The connections of each board, its flash command and what its output must look like are in `checklists/`. One run by hand, for an STM32 board:

```
python3 host/bench_record.py <serial port> logs/<board>/<id>.log        # first: the recorder
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
    -c 'program <out>/stm32f411/<id>/stm32f411-synth.elf verify reset exit'   # then, in a second terminal: flash
python3 host/bench_parse.py logs/<board>/<id>.log --manifest <out>/manifest.csv \
    --fit <id>.fit.csv --limit <id>.limit.csv
```

- The reset at the end of the flash command starts the firmware and with it the run. The recorder writes every received line with two time stamps, checks the checksum of every bench line, ends by itself at the `D` line and does not overwrite a log. On the ESP32-S3 the order is the other way round: flash with no program on the port, then start the recorder with `--reset-esp32`.
- `bench_parse.py` checks the run (checksums, missing lines, dropped windows, histogram against statistics, the hash of the engine against the manifest) and ends with a line that counts the problems; its exit status is 1 if it found any. `--fit` writes the fixed part and the cycles per voice of the sweep, `--limit` the largest number of voices the output kept up with, `--csv` one row per window, `--summary` the windows combined over the repetitions, `--latex` a table fragment, `--traces` the raw traces.
- `run_one.py <board> <id>` does the three steps for one build of the manifest, and `run_matrix.py <board> <group>[,<group>...]` for all builds of the given groups that have no finished run yet (`--dry-run` lists them and the time they take). They read `BENCH_OUT` (default `~/bench-builds`) and write to `BENCH_RESULTS` (default `~/bench-results`), in the layout of `results/`; the docstring of `run_one.py` names the other settings. With `--audio`, `run_one.py` also records the line output (`checklists/audio.md`).

A run is good if the recorder ends at the `D` line, the parser reports 0 problems and `dropped=0`. In a build that is meant to stay below the limit of the board, `over`, `late`, `miss` and `xrun` are 0 in every window.

### The largest number of voices

1. The sweep of a `CORE` build gives the cycles per voice and from them the number of voices at 100 % of the block period (`voices_at_100_pct` in the `.fit.csv`).
2. A sweep that goes some voices beyond that number is built with `--define BENCH_SLOTS=<n> --define BENCH_SCENARIOS=sweep --suffix=-limit`. `bench_parse.py --limit` prints up to which number of voices the output kept up in every window of all three repetitions, and what failed first above it. If the number equals the number of slots, the limit was not reached.
3. The `AUDIO` builds repeat this with a recording: two audible sines under a load of silent voices, with `--define BENCH_AUDIO_FROM=<n> --define BENCH_AUDIO_S=600 --suffix=-long<n>` for ten minutes at one number of voices. `audio_check.py` looks for breaks in the sines (`checklists/audio.md`).

On the STM32 boards nothing is printed while the audio interrupt takes all the time, so a sweep must not go more than about 15 voices beyond the limit, or windows are dropped. On the ESP32-S3 a block takes about a quarter longer while the task that prints is busy on the other core; its limit builds therefore hold the output back with `BENCH_PRINT_BELOW` while many voices sound, and all numbers of that board hold for a core 0 that is otherwise idle.

## Results

`results/<board>/` holds, for every finished run, the log as it was recorded (`<id>.log.xz`) and the output of `bench_parse.py` for it: `<id>.parse.txt` (what the parser printed), `<id>.fit.csv` and `<id>.limit.csv`. 170 runs: 65 on the STM32H723, 55 on the STM32F411, 50 on the ESP32-S3; 58 MB of logs, 7.7 MB packed.

```
python3 boards.py                   # the tables, from results/
unxz -k results/*/*.log.xz          # the logs as text, next to the packed ones
python3 host/bench_parse.py results/stm32f411/CORE-fm-li-16.log --fit fit.csv --limit limit.csv
```

`boards.py` reads the packed logs directly; the parser needs them unpacked. Per board `boards.py` prints the fitted cost of every build, the largest numbers of voices, where the time of a block varies, the long run, the ten-minute runs at the limit, the blocks in which slots change their voice type, and the cost of the effects.

About the logs:

- A log is the output of the board, line by line, with the time stamps of the recorder in front. Its first line is written by the recorder; in it the serial number of the USB adapter is replaced by `SERIAL`. Nothing else is changed.
- Builds that are not rows of the matrix have a suffix: `-limit` and `-limit2` (a sweep beyond the limit), `-together` (the scenario `together` with more slots), `-long<n>` (ten minutes at n voices), `-around<n>` (the scenario `audio` with n - 1, n and n + 1 voices). The header lines `H5` and `H7` of a log state the slots, the scenarios and every other option of its build.
- `engine_sha` in the line `H2` is a hash of the engine sources: `e7cec1cfe1c3` for the present engine, `c10a8373c4f5` for the tag `v1-submitted`, `fc22234e28ff` for the copy without `effect_quiet`. The function `engine_sha()` of `host/bench_build.py` computes it for a directory. `engine_git` reads `v1-submitted-dirty` because the firmware was built from a working tree; in the six recorded runs of the ESP32-S3 of 11 December 2026 it reads `v1-submitted-1-g664ccf4`, the published commit of the same sources.
- `bench_sha` is a hash of `synth_bench.h`. The file in `shared/` is `b5816cdaa549`, the one of the last runs. The other runs carry `b6101a705817`, the header before the option `BENCH_PRINT_BELOW` was added; with its default of 0 that option changes nothing in the audio context.
- For six runs the parser reports problems, and `boards.py` names them in the first line of each board. STM32H723, `CORE-fm-ramp-16-together`: one line arrived with a wrong checksum, so two windows lack their `X` line. STM32F411, `FIT-fmks-li-delay`, `FIT-fmks-li-reverb` and `FIT-fmks-ramp-both-d6000`: one window was dropped, since the queue of these builds holds two windows. `OPT-double-fm-li-16` on the STM32F411 and on the ESP32-S3: the log has no `D` line, i.e., the run did not reach its end.
- The recordings of the line output are not in this repository. For the ten-minute runs at the limit and for the runs around the limit of the ESP32-S3, what `audio_check.py --skip-start 2` printed for the recording is `<id>.steady.audio.txt`.
