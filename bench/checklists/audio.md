# Recording the line output and looking for dropouts

The cycle counts of a run say whether every block was rendered in time. A recording of the line output of the DAC says the same from the outside: a block that reaches the DAC late breaks the sound. `host/audio_check.py` finds these breaks in a recording.

## What is recorded

The `AUDIO-*` builds play the scenario `audio`. For every number of voices n, from `audio_from` to the number of slots:

| Time | What sounds | Window in the log |
|------|-------------|-------------------|
| 1 s | two pure sine voices, notes 69 and 76 (440 Hz and 659.26 Hz), velocity 127 | `A0` |
| 1 s | the n - 2 load voices are started in one block, with velocity 0: they are computed and silent | `A1` (traced) |
| `audio_s` seconds (10) | the same n voices | `A`, in windows of at most 60 s |
| 2.5 s | all released: 1.5 s of release, then silence | none |

- The recording therefore holds one stretch of two steady sines per number of voices, with silence between them. A block that reaches the DAC late, twice or not at all breaks both sines.
- In the FM builds the sines are FM voices with the modulation index set to zero, and the load voices are FM voices with the normal index and gain 0. In `AUDIO-simple-li-16` all voices are simple voices, whose waveform is the sine. The gain is one multiplication per sample in the engine, so a silent voice is computed like a sounding one.
- The `AUDIO` builds are compiled with the engine option `SYNTH_HEADROOM=0.25` (the header reports `headroom_ppm=250000`). Each sine then has an amplitude of 0.2 of full scale while it is held, whatever the number of slots.
- All load voices start in one block. With the table envelope a voice costs more while its envelope moves than when it is held, so the second after the start is heavier than the rest of a stretch. To judge the held voices alone, leave it out with `--skip-start 2`.

## Connect and record

Connect the line output of the PCM5102 module to a line input of an audio interface. One channel is enough: the firmware writes the same samples to left and right. Leave the board connected as for the other runs (UART, USB).

```
arecord -D hw:CARD=USB,DEV=0 -f S32_LE -r 48000 -c 2 -d <seconds> rec/<board>/<id>.wav
```

- The name of the ALSA device is that of the interface (`arecord -l`). `audio_check.py` reads WAV files of 16, 24 and 32 bits and 32-bit float.
- Order for one run: start `arecord`, start `bench_record.py` for the same build, then flash or reset the board. `run_one.py --audio` does this and ends the recording 3 s after the recorder.
- The run time of a build is in the column `run_s` of the manifest. A run that goes above the limit of an STM32 board lasts longer, because the schedule is counted in blocks.
- A peak between -20 and -3 dB of full scale is fine. At 0 dB the script refuses the recording as clipped.
- 48 kHz is the nominal rate of the boards. The clocks of board and interface differ; the script measures their ratio from the sines and needs no common clock.

## Check

```
python3 host/audio_check.py rec/<board>/<id>.wav --log logs/<board>/<id>.log
```

With `--log` the script reads `audio_from` and the number of steps from the header in the log and complains if it finds another number of stretches. Without a log give `--from <n>`.

The output for `AUDIO-fm-li-16` on the STM32F411, which holds 2 to 16 voices for 10 s each (the stretches with 4 to 9 and with 12 to 16 voices are left out here):

```
rec/stm32f411/AUDIO-fm-li-16.wav: 252.1 s, 48000 Hz, 32 bits, 2 channels; channel 1 is used, peak -18.6 dB of full scale
clock of the board / clock of the recording: 1.000036 (+36 ppm); one block of 16 samples is 15.999 samples of the recording

 #  voices   from (s)  length (s)  sines (Hz)                 level (dBFS)  residual (dB)  glitches  bursts  minor
 1       2       7.38        9.79  440.016, 659.279                  -27.9          -77.5         0       0      0
 2       3      21.88        9.79  440.016, 659.279                  -27.9          -77.5         0       0      0
 9      10     123.42        9.93  440.016, 659.279                  -27.9          -77.6         0       0      0
10      11     138.18       10.78  409.660, 613.824, 2179.243, 3613.931        -27.9              -      1685    1685      0
      glitches at 138.1824, 138.1864, 138.1921, 138.1984, 138.2060, 138.2084, 138.2177, 138.2231 s and 1677 more; largest burst +6.8 dB relative to the signal

9 of 15 stretches have no glitch; in these the residual is at most -77.4 dB relative to the signal
```

- `glitches` must be 0 for every number of voices the board is said to play. `bursts` are the single breaks that could be told apart. A block that was sent twice breaks the sines where it starts and where it ends; the two breaks are 16 samples apart and count as one glitch. `minor` counts bursts that are above the noise and below `--min-level` (-40 dB relative to the signal); they are not glitches.
- With glitches, further lines say whether the bursts lie on the grid of the blocks: how closely the positions of all bursts of the stretch agree modulo the block length, and the distances between neighbouring bursts in blocks. On the STM32 boards a late block makes the DMA send the 16 samples of two blocks before. On the ESP32-S3 a buffer that was not refilled is 240 samples of 30 ms before.
- `--clean-up-to N` makes the expectation explicit: no glitch with up to N voices, at least one in every stretch with more; the exit status is 1 if this does not hold.
- `--json <file>` writes the whole result.

## The largest number of voices, by log and by recording

The statement "the board plays n voices" rests on three things at the same n, in a run of ten minutes (`AUDIO-...-long<n>`):

1. In the log: `over=0 late=0 miss=0 xrun=0` in every `A` window, and no problem from `bench_parse.py`.
2. In the log: the largest block (`max`) below the block period (`budget`).
3. In the recording: `glitches` = 0.

## Limits of the method

- A break smaller than -40 dB relative to the signal is not counted. A stale block of the STM32 boards or a stale buffer of the ESP32-S3 shifts the phase of both sines by a large part of a period, so it is far above that.
- The position of a burst is known to about two samples, not to the sample: the filters of the DAC and of the audio interface spread a break over some tens of samples.
- The recording does not say where a block of the board starts. The script can only test whether the bursts agree with each other modulo the block length.
- The method says nothing about the silent voices, only that the output was continuous while they were computed.
