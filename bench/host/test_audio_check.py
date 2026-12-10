#!/usr/bin/env python3
"""Tests audio_check.py on recordings that are made here, without a board.

The signal is not a formula: bench_host.cpp is compiled with the scenario
"audio" and writes the 16-bit samples the firmware would send to the DAC
(6 slots: 2 to 6 voices, five stretches of sound). From it the recordings
are made:

  clean        the samples as they are
  repeated     blocks of 16 samples replaced by the block of two blocks
               before, as the DMA of the STM32 boards sends it when a
               callback was too late: 5 in the stretch with 5 voices, 40 in
               the stretch with 6
  zeroed       the same blocks set to zero
  offset       no glitch; the clock of the board 100 ppm fast, and noise at
               -90 dB of full scale added
  lost         blocks played twice at the same places (the output is one
               block longer each time, as it is when the engine renders one
               block fewer than the DAC plays), then the 100 ppm and the
               noise: a glitch as the audio interface would record it
  f411         no glitch; a sample rate 0.35 % below the nominal one
               (47,831.6 Hz, which an STM32F411 gives if its I2S clock is
               not set for exactly 48 kHz), and the noise
  buffer       ESP32-S3: DMA buffers of 240 samples replaced by the buffer
               of 1440 samples before, 3 in the last stretch; 100 ppm, noise

Each is written as a 24-bit stereo WAV file (the second channel holds only
noise) and given to audio_check.py. Expected: no glitch in clean, offset and
f411; in the others exactly the glitches that were put in, in the right
stretches, at the right times, with distances that are multiples of the
block length.

    test_audio_check.py [--engine <engine directory>] [--keep <directory>]

Python 3 with numpy; needs g++.
"""

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RATE = 48000
BLOCK = 16
failures = []


def check(condition, text):
    print(("ok    " if condition else "FAIL  ") + text)
    if not condition:
        failures.append(text)


def render(engine, bench_dir, directory):
    """The samples of the scenario audio, mono, as float in [-1, 1)."""
    binary = directory / "bench_host_audio"
    sources = [engine / n for n in ("adsr.cpp", "oscillator.cpp", "voice.cpp")]
    subprocess.run(["g++", "-std=c++20", "-O2", "-DSYNTH_N_VOICES=6", "-DBENCH_SCENARIOS=BENCH_AUDIO",
                    "-DBENCH_AUDIO_S=10", "-DSYNTH_HEADROOM=0.25", "-I", str(engine), "-I", str(bench_dir),
                    str(bench_dir / "bench_host.cpp"), *[str(s) for s in sources], "-o", str(binary)], check=True)
    pcm = directory / "audio.pcm"
    with open(directory / "audio.log", "w") as log:
        subprocess.run([str(binary), "fake", str(pcm)], stdout=log, check=True)
    samples = np.fromfile(pcm, dtype="<i2").reshape(-1, 2)
    assert np.array_equal(samples[:, 0], samples[:, 1])
    return samples[:, 0].astype(np.float64) / 32768.0, directory / "audio.log"


def through_dac(x):
    """x after a filter like the interpolation filter of an audio DAC (and
    the filter of the converter that records it): a linear-phase low-pass of
    95 taps, pass band up to 0.44 of the sample rate. It leaves the sines as
    they are and spreads every break over some tens of samples, before and
    after it, which is what makes a recorded glitch different from a
    computed one."""
    n = np.arange(-47, 48)
    kernel = 2 * 0.47 * np.sinc(2 * 0.47 * n) * np.kaiser(95, 9.0)
    return np.convolve(x, kernel / kernel.sum(), mode="same")


def resample(x, ratio):
    """x as an audio interface records it when the clock that plays x is
    `ratio` times as fast as the clock of the interface: sample m of the
    recording is x at the position m * ratio, by interpolation with a
    windowed sinc of 64 taps. Sample 0 stays sample 0."""
    half = 32
    count = int(len(x) / ratio)
    x = np.concatenate((np.zeros(half), x, np.zeros(half + 2)))
    out = np.empty(count)
    taps = np.arange(-half + 1, half + 1)
    window_beta = 12.0
    for start in range(0, count, 100000):
        m = np.arange(start, min(count, start + 100000))
        position = m * ratio + half
        base = np.floor(position).astype(np.int64)
        fraction = position - base
        distance = taps[None, :] - fraction[:, None]
        kernel = np.sinc(distance) * np.i0(window_beta * np.sqrt(np.clip(1 - (distance / half) ** 2, 0, 1))) \
            / np.i0(window_beta)
        out[start:start + len(m)] = np.sum(x[base[:, None] + taps[None, :]] * kernel, axis=1)
    return out


def write_wav(path, left, rng, noise_db=None):
    """24-bit stereo; the second channel is a quiet noise, as an input with
    nothing connected would give."""
    if noise_db is not None:
        left = left + rng.normal(0.0, 10 ** (noise_db / 20), len(left))
    right = rng.normal(0.0, 10 ** (-95 / 20), len(left))
    frames = np.stack([left, right], axis=1)
    integers = np.clip(np.round(frames * 8388608.0), -8388608, 8388607).astype("<i4")
    data = integers.view(np.uint8).reshape(-1, 4)[:, :3].tobytes()
    header = b"RIFF" + (36 + len(data)).to_bytes(4, "little") + b"WAVEfmt " + (16).to_bytes(4, "little") \
        + (1).to_bytes(2, "little") + (2).to_bytes(2, "little") + RATE.to_bytes(4, "little") \
        + (RATE * 6).to_bytes(4, "little") + (6).to_bytes(2, "little") + (24).to_bytes(2, "little") \
        + b"data" + len(data).to_bytes(4, "little")
    Path(path).write_bytes(header + data)


def other_formats(directory, left):
    """The same samples as files of the other formats an audio interface or
    a recording program writes; returns the names of those that
    audio_check.read_wav does not read back to within one step of 16 bits."""
    sys.path.insert(0, str(HERE))
    import audio_check
    frames = np.stack([left, np.zeros(len(left))], axis=1)

    def header(code, bits, extensible=False):
        width = bits // 8
        fmt = (0xFFFE if extensible else code).to_bytes(2, "little") + (2).to_bytes(2, "little") \
            + RATE.to_bytes(4, "little") + (RATE * 2 * width).to_bytes(4, "little") \
            + (2 * width).to_bytes(2, "little") + bits.to_bytes(2, "little")
        if extensible:      # size of the extension, valid bits, channel mask, sub-format (code + fixed GUID tail)
            fmt += (22).to_bytes(2, "little") + (24).to_bytes(2, "little") + (3).to_bytes(4, "little") \
                + code.to_bytes(2, "little") + bytes.fromhex("000000001000800000aa00389b71")
        return fmt

    def integers(bits):
        scale = float(1 << (bits - 1))
        return np.clip(np.round(frames * scale), -scale, scale - 1)

    files = {
        "s16": (header(1, 16), integers(16).astype("<i2").tobytes(), False),
        "s32, as arecord -f S32_LE writes it": (header(1, 32), integers(32).astype("<i4").tobytes(), False),
        "float32": (header(3, 32), frames.astype("<f4").tobytes(), False),
        "s32 with the extensible header": (header(1, 32, True), integers(32).astype("<i4").tobytes(), False),
        "s16 with a data length of 0, as a recording that was killed has": (header(1, 16),
                                                                            integers(16).astype("<i2").tobytes(), True),
    }
    wrong = []
    for name, (fmt, data, broken) in files.items():
        path = directory / "format.wav"
        size = 0 if broken else len(data)
        path.write_bytes(b"RIFF" + (4 + 8 + len(fmt) + 8 + size).to_bytes(4, "little") + b"WAVEfmt "
                         + len(fmt).to_bytes(4, "little") + fmt + b"data" + size.to_bytes(4, "little") + data)
        rate, samples, _ = audio_check.read_wav(str(path))
        if rate != RATE or samples.shape != frames.shape or np.max(np.abs(samples[:, 0] - left)) > 1.01 / 32768:
            wrong.append(name)
    return wrong, len(files)


def run_check(path, *options):
    result = Path(str(path) + ".json")
    process = subprocess.run([sys.executable, str(HERE / "audio_check.py"), str(path), "--json", str(result),
                              *options], stdout=subprocess.PIPE, text=True)
    report = json.loads(result.read_text()) if result.exists() else None
    return process.returncode, process.stdout, report


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--engine", default=str(HERE.parent.parent),
                        help="directory of the engine (default: the one this file is in)")
    parser.add_argument("--bench-dir", default=str(HERE.parent / "shared"))
    parser.add_argument("--keep", help="directory for the recordings and reports (default: a temporary one)")
    parser.add_argument("--show", action="store_true", help="print the output of audio_check.py for every recording")
    args = parser.parse_args()
    engine, bench_dir = Path(args.engine).resolve(), Path(args.bench_dir).resolve()

    with tempfile.TemporaryDirectory() as temporary:
        directory = Path(args.keep).resolve() if args.keep else Path(temporary)
        directory.mkdir(parents=True, exist_ok=True)
        rng = np.random.default_rng(20261206)
        clean, log = render(engine, bench_dir, directory)

        # Where the stretches are, from the schedule: 250 ms of settling,
        # then per step 1 s + 1 s + 10 s of sound and 2.5 s of release and
        # silence. Glitches are put between 3 s and 11 s after the start
        # of a stretch, on block boundaries, at least 12 blocks apart.
        step = int(14.5 * RATE)
        stretch_start = [int(0.25 * RATE) + i * step for i in range(5)]

        def places(stretch, count, unit=BLOCK):
            first = (stretch_start[stretch] + 3 * RATE) // unit
            last = (stretch_start[stretch] + 11 * RATE) // unit
            chosen = set()
            while len(chosen) < count:
                candidate = int(rng.integers(first, last))
                if all(abs(candidate - c) >= max(12, 2400 // unit) for c in chosen):
                    chosen.add(candidate)
            return sorted(chosen)

        blocks = {3: places(3, 5), 4: places(4, 40)}           # stretch index: block numbers
        buffers = {4: places(4, 3, unit=240)}

        repeated, zeroed = clean.copy(), clean.copy()
        for numbers in blocks.values():
            for k in numbers:
                repeated[k * BLOCK:(k + 1) * BLOCK] = clean[(k - 2) * BLOCK:(k - 1) * BLOCK]
                zeroed[k * BLOCK:(k + 1) * BLOCK] = 0.0
        pieces, at = [], 0
        for k in sorted(k for numbers in blocks.values() for k in numbers):
            pieces += [clean[at:k * BLOCK], clean[(k - 2) * BLOCK:(k - 1) * BLOCK]]
            at = k * BLOCK
        lost = np.concatenate(pieces + [clean[at:]])
        stale = clean.copy()
        for k in buffers[4]:
            stale[k * 240:(k + 1) * 240] = clean[k * 240 - 1440:(k + 1) * 240 - 1440]

        fast = 1.0 + 100e-6                 # the board's clock is 100 ppm fast
        f411 = 47831.6 / 48000.0
        recordings = {
            "clean": (clean, None),
            "repeated": (repeated, None),
            "zeroed": (zeroed, None),
            "offset": (resample(through_dac(clean), fast), -90.0),
            "lost": (resample(through_dac(lost), fast), -90.0),
            "f411": (resample(through_dac(clean), f411), -90.0),
            "buffer": (resample(through_dac(stale), fast), -90.0),
        }
        reports = {}
        for name, (samples, noise) in recordings.items():
            path = directory / f"{name}.wav"
            write_wav(path, samples, rng, noise)
            status, output, report = run_check(path, "--log", str(log))
            reports[name] = report
            if args.show:
                print(f"----- {name}\n{output}")
            check(status == 0 and report is not None and len(report["stretches"]) == 5
                  and [s["voices"] for s in report["stretches"]] == [2, 3, 4, 5, 6],
                  f"{name}: five stretches, 2 to 6 voices, read from the 24-bit file")

        def glitches(name):
            return [s["glitches"] for s in reports[name]["stretches"]]

        def residual(name):
            return max(s["residual_db"] for s in reports[name]["stretches"])

        # ---- no glitch where none was put in
        check(glitches("clean") == [0] * 5 and residual("clean") < -85,
              f"clean: no glitch; residual {residual('clean'):.1f} dB (16-bit samples)")
        check(glitches("offset") == [0] * 5 and -78 < residual("offset") < -74
              and abs(reports["offset"]["clock_ratio"] - fast) < 3e-6,
              f"offset: no glitch at +100 ppm with noise at -90 dB of full scale; residual {residual('offset'):.1f} dB, "
              f"clock ratio {reports['offset']['clock_ratio']:.6f}")
        check(glitches("f411") == [0] * 5 and abs(reports["f411"]["clock_ratio"] - f411) < 3e-6
              and abs(reports["f411"]["block_samples"] - BLOCK / f411) < 1e-3,
              f"f411: no glitch at 47,831.6 Hz; clock ratio {reports['f411']['clock_ratio']:.6f}, "
              f"block {reports['f411']['block_samples']:.3f} samples")

        # ---- every glitch that was put in, and no other
        for name, ratio in (("repeated", 1.0), ("zeroed", 1.0), ("lost", fast)):
            report = reports[name]
            check(glitches(name) == [0, 0, 0, 5, 40],
                  f"{name}: 5 glitches with 5 voices, 40 with 6, none before ({glitches(name)})")
            # Times: the glitches of the stretch with 5 voices. The wrong
            # block starts at `expected` and ends one block later; the time
            # reported is that of the larger of the two breaks if they were
            # recorded as one burst, else that of the first.
            expected = [k * BLOCK for k in blocks[3]]
            if name == "lost":      # every block played twice before it moves the rest by one block
                expected = [(e + i * BLOCK) / ratio for i, e in enumerate(expected)]
            found = [t * RATE for t in report["stretches"][3]["glitch_times_s"]]
            off = max(min(abs(f - e), abs(f - e - BLOCK / ratio)) for f, e in zip(found, expected)) \
                if len(found) == len(expected) else 1e9
            check(off <= 3, f"{name}: the glitches are where they were put, to {off:.1f} samples")
            grid = report["stretches"][4]["spacing"]
            check(grid is not None and grid["together"] > 0.9 and grid["together_chance"] < 1e-9
                  and grid["on_grid"] >= 0.9 * grid["distances"],
                  f"{name}: the {grid['bursts']} bursts agree modulo the block ({report['block_samples']:.3f} "
                  f"samples) to {grid['together']:.2f}; {grid['on_grid']} of {grid['distances']} distances between "
                  f"neighbours are multiples of the block")
            clean_part = max(s["residual_db"] for s in report["stretches"][:3])
            check(clean_part < (-85 if name != "lost" else -74),
                  f"{name}: residual in the stretches without glitches {clean_part:.1f} dB")
        report = reports["buffer"]
        check(glitches("buffer")[:4] == [0, 0, 0, 0] and report["stretches"][4]["bursts"] == 6
              and report["stretches"][4]["glitches"] == 6,
              f"buffer: 3 stale DMA buffers are 6 breaks, 240 samples apart in pairs ({glitches('buffer')})")
        grid = report["stretches"][4]["spacing"]
        check(grid is not None and grid["common_blocks"][:1] == [15] and grid["together"] > 0.9,
              f"buffer: the most frequent distance between bursts is 15 blocks ({grid['common_blocks']}); the bursts "
              f"agree modulo the block to {grid['together']:.2f}")

        # ---- the check that is meant to be used on the bench
        status, output, _ = run_check(directory / "lost.wav", "--log", str(log), "--clean-up-to", "4")
        check(status == 0 and "as expected" in output, "lost: --clean-up-to 4 holds (exit status 0)")
        status, output, _ = run_check(directory / "lost.wav", "--log", str(log), "--clean-up-to", "5")
        check(status == 1 and "NOT AS EXPECTED: 5 voices: 5 glitches" in output,
              "lost: --clean-up-to 5 does not hold (exit status 1)")
        status, output, _ = run_check(directory / "clean.wav", "--from", "2", "--clean-up-to", "6")
        check(status == 0, "clean: --clean-up-to 6 holds")

        wrong, count = other_formats(directory, clean[:RATE])
        check(not wrong, f"read_wav reads {count} other formats (16 and 32 bits, float, extensible header, "
                         f"data length 0){': NOT ' + ', '.join(wrong) if wrong else ''}")

        # ---- inputs that cannot be used
        loud = np.clip(clean * 4.0, -1.0, 1.0 - 2 ** -23)
        write_wav(directory / "clipped.wav", loud, rng)
        status, output, _ = run_check(directory / "clipped.wav", "--from", "2")
        check(status == 2 and "clipped" in output, "a clipped recording is refused (exit status 2)")
        write_wav(directory / "silent.wav", np.zeros(RATE * 5), rng)
        status, output, _ = run_check(directory / "silent.wav")
        check(status == 2 and "no stretch of sound" in output, "a recording without sound is refused (exit status 2)")
        other = 0.2 * np.sin(2 * np.pi * 1000.0 * np.arange(RATE * 8) / RATE)
        write_wav(directory / "other.wav", other, rng, -90.0)
        status, output, _ = run_check(directory / "other.wav")
        check(status == 2 and "not within 3 per cent" in output,
              "a recording of another signal (1 kHz) is reported (exit status 2)")
        write_wav(directory / "short.wav", clean[:int(40 * RATE)], rng)
        status, output, _ = run_check(directory / "short.wav", "--log", str(log))
        check(status == 2 and "3 stretches of sound were found, the firmware played 5" in output,
              "a recording with fewer stretches than the log has steps is reported (exit status 2)")

    print(f"{len(failures)} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
