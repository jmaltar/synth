#!/usr/bin/env python3
"""Looks for dropouts in a recording of the line output of a board.

The recording is made while the bench firmware plays its scenario "audio"
(synth_bench.h): for a rising number of voices n, two (or one, or three)
pure sine voices at fixed notes are held for some seconds, while the other
n - 2 voices are computed and silent; between two steps there is a second of
silence. If the board does not render a block in time, the DAC gets a block
again that it has already played (STM32: the 16 samples of two blocks
before; ESP32-S3: a DMA buffer of 240 samples of 30 ms before), and the
sines have a break at a block boundary.

The clock of the board's DAC and the clock of the audio interface differ, so
no reference signal is subtracted. Instead, for every stretch of sound:

  1. The frequencies of the sines are estimated from the recording itself.
  2. The recording is passed through the short filter that cancels sines of
     exactly these frequencies, whatever their amplitudes and phases are:
     for one sine of w radians per sample, y[n] = x[n] - 2 cos(w) x[n-1] +
     x[n-2]; for several, these filters one after the other. What remains is
     noise, except where a sine breaks: there the output of the filter is a
     burst as large as the signal, a few samples long.
  3. A burst counts as a glitch if it is larger than --threshold times the
     noise of the filtered signal and larger than --min-level dB relative to
     the signal. Bursts that are at most two and a half blocks apart are one
     glitch (a block that was played twice breaks the sine where it starts
     and where it ends). The position of a burst is the position of its
     largest sample: the filters of the DAC and of the audio interface
     spread a break over some tens of samples, before and after it, so the
     first sample above the limit is not where the break is.
  4. The level of everything that is not the sines is measured where there
     is no burst: the sines are fitted to blocks of 2048 samples by least
     squares and subtracted. It is reported in dB relative to the signal.

Reported per stretch: its position, the number of voices if it is known
(--from, or --log), the frequencies and levels of the sines, the ratio of
the two clocks (measured frequency over nominal frequency), the residual
level, the number of glitches and of bursts, the times of the first
glitches, and whether the bursts lie on the grid of the blocks (--block
samples of the board, converted with the clock ratio): the share of the
distances between neighbouring bursts that are multiples of the block
length, and how closely the positions of all bursts of the stretch agree
modulo the block length (1 = all at the same place within a block; the
probability of the value for bursts at random places is printed with it).
The recording does not say where a block of the board starts, so only the
agreement among the bursts can be tested.

Examples:
    audio_check.py h723_fm.wav --from 2
    audio_check.py f411_fm.wav --log logs/stm32f411/AUDIO-fm-li-16.log --clean-up-to 9

Exit status: 0; 1 if --clean-up-to is given and does not hold; 2 if the
recording cannot be used (no sound found, clipped input, sines that are not
the tones of the firmware, another number of stretches than the log has
steps).

Python 3 with numpy. scipy is not needed.
"""

import argparse
import json
import math
import struct
import sys

import numpy as np

TONE_NOTES = (69, 76, 83)       # tone_notes in synth_bench.h


def note_hz(note):
    return 440.0 * 2.0 ** ((note - 69) / 12.0)


# ---------------------------------------------------------------------------
# Reading the recording

def read_wav(path):
    """Returns (sample rate, samples as float64 in [-1, 1], shape (frames,
    channels), bits). PCM of 16, 24 or 32 bits and 32-bit float are read,
    also with the extensible header that audio interfaces of 24 bits get."""
    with open(path, "rb") as f:
        head = f.read(12)
        if len(head) < 12 or head[:4] != b"RIFF" or head[8:] != b"WAVE":
            raise ValueError(f"{path} is not a WAV file")
        fmt, data_at, data_bytes = None, None, None
        while True:
            chunk = f.read(8)
            if len(chunk) < 8:
                break
            name, size = chunk[:4], struct.unpack("<I", chunk[4:])[0]
            if name == b"fmt ":
                fmt = f.read(size)
            elif name == b"data":
                data_at, data_bytes = f.tell(), size
                break
            else:
                f.seek(size, 1)
            if size % 2:
                f.seek(1, 1)
        if fmt is None or data_at is None:
            raise ValueError(f"{path}: no fmt or no data chunk")
        code, channels, rate, _, align, bits = struct.unpack("<HHIIHH", fmt[:16])
        if code == 0xFFFE and len(fmt) >= 26:       # extensible: the real code is in the sub-format
            code = struct.unpack("<H", fmt[24:26])[0]
        f.seek(0, 2)
        available = f.tell() - data_at
        # A recording that was stopped by a signal can carry a length of 0
        # or of 0xFFFFFFFF; then everything up to the end of the file is data.
        if data_bytes == 0 or data_bytes > available:
            data_bytes = available
        frames = data_bytes // align
        f.seek(data_at)
        raw = np.frombuffer(f.read(frames * align), dtype=np.uint8)

    width = align // channels
    if code == 1 and bits == 16 and width == 2:
        samples = raw.view("<i2").astype(np.float64) / 32768.0
    elif code == 1 and width == 3:
        b = raw.reshape(-1, 3).astype(np.int32)
        value = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
        samples = (value - ((value & 0x800000) << 1)).astype(np.float64) / 8388608.0
    elif code == 1 and width == 4:
        samples = raw.view("<i4").astype(np.float64) / 2147483648.0
    elif code == 3 and width == 4:
        samples = raw.view("<f4").astype(np.float64)
    else:
        raise ValueError(f"{path}: format code {code} with {bits} bits is not supported")
    return rate, samples.reshape(-1, channels), bits


# ---------------------------------------------------------------------------
# Stretches of sound

def find_stretches(x, rate, min_seconds, quietest_sound_db=-60.0):
    """Returns the stretches in which the tones sound, as (first sample,
    last sample + 1), found from the level in frames of 10 ms: the level is
    above a quarter of the usual level of the loud frames; pauses shorter
    than 0.3 s do not end a stretch. A recording whose loud frames are below
    quietest_sound_db of full scale holds no sound."""
    frame = rate // 100
    count = len(x) // frame
    level = np.sqrt(np.mean(x[:count * frame].reshape(count, frame) ** 2, axis=1))
    if count == 0 or level.max() <= 0:
        return [], level, frame
    loud = level[level > 0.1 * level.max()]
    usual = float(np.median(loud))
    if usual < 10 ** (quietest_sound_db / 20):
        return [], level, frame
    active = level > 0.25 * usual
    # close short pauses
    edges = np.flatnonzero(np.diff(np.concatenate(([0], active.astype(np.int8), [0]))))
    starts, ends = list(edges[0::2]), list(edges[1::2])
    merged = []
    for s, e in zip(starts, ends):
        if merged and s - merged[-1][1] < 30:
            merged[-1][1] = e
        else:
            merged.append([s, e])
    stretches = [(s * frame, e * frame) for s, e in merged if (e - s) * frame >= min_seconds * rate]
    return stretches, level, frame


def stationary_part(x, start, end, rate, level, frame, skip_start, skip_end):
    """The part of a stretch in which the tones have their sustain level:
    from skip_start seconds after its start to skip_end seconds before the
    last frame whose level is still within 10 per cent of the usual level
    (after it the release has begun)."""
    frames = level[start // frame:end // frame]
    usual = float(np.median(frames))
    steady = np.flatnonzero(frames > 0.9 * usual)
    last = start + (int(steady[-1]) + 1) * frame if len(steady) else end
    first = start + int(skip_start * rate)
    last = last - int(skip_end * rate)
    return (first, last) if last - first >= rate else None


# ---------------------------------------------------------------------------
# The sines

def find_tones(x, rate, tones, low=100.0, high=6000.0):
    """Frequencies of the strongest spectral lines between low and high, by
    interpolation of the peaks of a windowed spectrum. If tones is 0, the
    lines within 20 dB of the strongest one are taken, at most four."""
    n = min(len(x), 1 << 17)
    spectrum = np.abs(np.fft.rfft(x[:n] * np.hanning(n)))
    hz_per_bin = rate / n
    spectrum[:int(low / hz_per_bin)] = 0
    spectrum[int(high / hz_per_bin):] = 0
    found = []
    top = None
    for _ in range(tones if tones else 4):
        k = int(np.argmax(spectrum))
        if spectrum[k] <= 0 or k < 1 or k + 1 >= len(spectrum):
            break
        if top is None:
            top = spectrum[k]
        elif not tones and spectrum[k] < 0.1 * top:
            break
        a, b, c = np.log(spectrum[k - 1:k + 2] + 1e-300)
        offset = 0.5 * (a - c) / (a - 2 * b + c)
        found.append((k + offset) * hz_per_bin)
        spectrum[max(0, k - 12):k + 13] = 0
    return sorted(found)


def fit_blocks(x, first, rate, freqs, block, most=None):
    """Least-squares fit of the sines (and a constant) to consecutive blocks
    of x, which starts at sample `first` of the recording. Returns the complex
    amplitude of every sine in every block, and the residual. At most `most`
    blocks are fitted."""
    count = len(x) // block
    if most is not None:
        count = min(count, most)
    amplitudes = np.zeros((count, len(freqs)), dtype=complex)
    residual = np.zeros((count, block))
    offsets = np.arange(block)
    design = np.ones((block, 2 * len(freqs) + 1))
    for i in range(count):
        t = (first + i * block + offsets) / rate
        for j, f in enumerate(freqs):
            design[:, 2 * j] = np.cos(2 * np.pi * f * t)
            design[:, 2 * j + 1] = np.sin(2 * np.pi * f * t)
        target = x[i * block:(i + 1) * block]
        solution = np.linalg.lstsq(design, target, rcond=None)[0]
        residual[i] = target - design @ solution
        amplitudes[i] = solution[0:-1:2] - 1j * solution[1:-1:2]
    return amplitudes, residual


def refine_tones(x, first, rate, freqs, block=2048, rounds=3):
    """Corrects the frequencies from the drift of the fitted phases from
    block to block. The median is used, so that a break in a sine, which is
    a jump of its phase, does not count."""
    freqs = list(freqs)
    for _ in range(rounds):
        amplitudes, _ = fit_blocks(x, first, rate, freqs, block, most=1500)      # at most a minute
        if len(amplitudes) < 3:
            break
        for j in range(len(freqs)):
            step = np.angle(amplitudes[1:, j] * np.conj(amplitudes[:-1, j]))
            freqs[j] += float(np.median(step)) / (2 * np.pi * block / rate)
    return freqs


def cancel_filter(freqs, rate):
    """Coefficients of the filter that cancels sines of these frequencies."""
    h = np.array([1.0])
    for f in freqs:
        h = np.convolve(h, [1.0, -2.0 * math.cos(2 * math.pi * f / rate), 1.0])
    return h


def clusters(indices, gap):
    """Groups rising indices: a new group starts where two neighbours are
    more than gap apart. Returns (first, last) of every group."""
    if len(indices) == 0:
        return []
    breaks = np.flatnonzero(np.diff(indices) > gap)
    firsts = np.concatenate(([indices[0]], indices[breaks + 1]))
    lasts = np.concatenate((indices[breaks], [indices[-1]]))
    return list(zip(firsts.tolist(), lasts.tolist()))


def analyse(x, first, last, rate, args, noise_cap=None):
    """Everything about one stationary part x[first:last]."""
    part = x[first:last]
    signal_rms = float(np.sqrt(np.mean(part ** 2)))
    freqs = find_tones(part, rate, args.tones)
    if not freqs:
        return None
    freqs = refine_tones(part, first, rate, freqs)

    # 2. cancel the sines
    h = cancel_filter(freqs, rate)
    weighted = np.convolve(part, h, mode="valid") / np.linalg.norm(h)
    noise = 1.4826 * float(np.median(np.abs(weighted)))
    if noise_cap is not None:
        noise = min(noise, noise_cap)
    noise = max(noise, 1e-12)

    # 3. bursts and glitches
    limit = max(args.threshold * noise, signal_rms * 10 ** (args.min_level / 20))
    magnitude = np.abs(weighted)
    above = np.flatnonzero(magnitude > limit)
    order = len(h) - 1
    bursts = clusters(above, order + 6)
    # Bursts above the noise that do not reach --min-level: counted, not glitches.
    low = clusters(np.flatnonzero(magnitude > args.threshold * noise), order + 6)
    minor = sum(1 for a, b in low if magnitude[a:b + 1].max() <= limit)
    # Index i of the filtered signal is made of the samples first + i to
    # first + i + order of the recording; a break between two samples gives
    # its largest output when it is in the middle of these.
    at = [b[0] + int(np.argmax(magnitude[b[0]:b[1] + 1])) for b in bursts]
    positions = np.array([first + i + order / 2 for i in at], dtype=float)
    peaks = np.array([float(magnitude[i]) for i in at])

    return {"signal_rms": signal_rms, "freqs": freqs, "noise": noise, "bursts": bursts, "positions": positions,
            "peaks": peaks, "minor": minor, "order": order}


def residual_level(x, first, last, rate, freqs, bursts, order, block=2048):
    """Level of what is left when the fitted sines are subtracted, in the
    blocks that hold no burst and do not touch one, relative to the level of
    the signal in the same blocks, in dB. None if no block is free of bursts."""
    part = x[first:last]
    amplitudes, residual = fit_blocks(part, first, rate, freqs, block)
    count = len(residual)
    clean = np.ones(count, dtype=bool)
    for b0, b1 in bursts:
        clean[max(0, (b0 + order) // block - 1):(b1 + order) // block + 2] = False
    if not clean.any():
        return None, 0, [0.0] * len(freqs)
    signal = part[:count * block].reshape(count, block)[clean]
    level = 10 * math.log10(max(float(np.mean(residual[clean] ** 2)), 1e-30) / float(np.mean(signal ** 2)))
    tone_levels = [20 * math.log10(max(float(np.median(np.abs(amplitudes[clean, j]))), 1e-15))
                   for j in range(len(freqs))]
    return level, int(clean.sum()), tone_levels


def glitch_groups(positions, peaks, block_samples):
    """Bursts that are at most two and a half blocks apart are one glitch.
    Returns per glitch the indices of its bursts, without those that are
    below 0.3 of the largest burst of the glitch (ringing of the filters of
    the DAC and of the audio interface next to a break)."""
    groups = []
    for i, p in enumerate(positions):
        if groups and p - positions[groups[-1][-1]] <= 2.5 * block_samples:
            groups[-1].append(i)
        else:
            groups.append([i])
    return [[i for i in g if peaks[i] >= 0.3 * max(peaks[j] for j in g)] for g in groups]


def spacing(positions, block_samples, tolerance=2.0, longest=200):
    """Do the bursts lie on the grid of the blocks? Two measures.

    Distances between neighbouring bursts, compared with multiples of the
    block length (in samples of the recording); only distances of at most
    `longest` blocks are used. And the positions of all bursts modulo the
    block length: `together` is the length of the mean of the unit vectors
    with these phases, 1 if all bursts are at the same place within a block,
    about 0.9 / sqrt(number of bursts) for places at random; `together_chance`
    is the probability of a value at least as large for places at random
    (Rayleigh test, exp(-n r^2))."""
    count = len(positions)
    if count < 2:
        return None
    phase = 2 * np.pi * np.mod(positions, block_samples) / block_samples
    together = float(np.abs(np.mean(np.exp(1j * phase))))
    result = {"bursts": int(count), "together": together, "together_chance": float(math.exp(-count * together ** 2)),
              "distances": 0, "on_grid": 0, "median_off": None,
              "chance": min(1.0, (2 * tolerance + 1) / block_samples), "common_blocks": []}
    distances = np.diff(positions)
    distances = distances[distances <= longest * block_samples]
    if len(distances):
        blocks = distances / block_samples
        off = np.abs(blocks - np.round(blocks)) * block_samples
        values, counts = np.unique(np.round(blocks).astype(int), return_counts=True)
        result.update({"distances": int(len(distances)), "on_grid": int(np.sum(off <= tolerance)),
                       "median_off": float(np.median(off)),
                       "common_blocks": [int(v) for v in values[np.argsort(-counts, kind="stable")][:4]]})
    return result


# ---------------------------------------------------------------------------

def steps_from_log(path):
    """First number of voices and number of steps of the scenario audio,
    from the header of a bench log."""
    first, slots = None, None
    with open(path, errors="replace") as f:
        for line in f:
            at = line.find("SB1 H")
            if at < 0:
                continue
            for token in line[at:].split():
                if token.startswith("audio_from="):
                    first = int(token[11:])
                elif token.startswith("slots="):
                    slots = int(token[6:])
            if first is not None and slots is not None:
                break
    if first is None or slots is None:
        raise ValueError(f"{path}: audio_from= and slots= were not found in the header")
    return first, slots - first + 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", help="WAV file: 16, 24 or 32 bits, or 32-bit float")
    parser.add_argument("--channel", default="auto", help="channel to use, counted from 1; auto: the loudest")
    parser.add_argument("--block", type=int, default=16, help="block length of the firmware in samples (bl= in its header)")
    parser.add_argument("--tones", type=int, default=0, help="number of sines; 0: found from the spectrum")
    parser.add_argument("--from", dest="first_n", type=int, default=None,
                        help="number of voices of the first stretch (audio_from= in the header of the firmware)")
    parser.add_argument("--log", help="bench log of the same run; --from is read from its header, and the number "
                                      "of stretches is compared with the number of steps")
    parser.add_argument("--threshold", type=float, default=8.0,
                        help="a burst is this many times the noise of the filtered signal (default 8)")
    parser.add_argument("--min-level", type=float, default=-40.0,
                        help="and at least this many dB relative to the level of the signal (default -40)")
    parser.add_argument("--skip-start", type=float, default=0.5, help="seconds left out at the start of a stretch")
    parser.add_argument("--skip-end", type=float, default=0.3, help="seconds left out before the release")
    parser.add_argument("--min-seconds", type=float, default=3.0, help="shortest stretch of sound that is analysed")
    parser.add_argument("--clean-up-to", type=int, default=None, metavar="N",
                        help="expect no glitch in the stretches with up to N voices and at least one in every "
                             "stretch with more; exit status 1 otherwise")
    parser.add_argument("--json", help="also write the result to this file")
    args = parser.parse_args()

    try:
        rate, samples, bits = read_wav(args.recording)
    except (OSError, ValueError) as error:
        print(f"audio_check: {error}", file=sys.stderr)
        return 2
    if args.channel == "auto":
        channel = int(np.argmax(np.sqrt(np.mean(samples ** 2, axis=0))))
    else:
        channel = int(args.channel) - 1
    x = samples[:, channel]
    peak = float(np.max(np.abs(x))) if len(x) else 0.0
    print(f"{args.recording}: {len(x) / rate:.1f} s, {rate} Hz, {bits} bits, {samples.shape[1]} channels; "
          f"channel {channel + 1} is used, peak {20 * math.log10(max(peak, 1e-12)):.1f} dB of full scale")
    usable = True
    if peak >= 0.999:
        print("PROBLEM: the input is clipped; lower the gain of the audio interface and record again")
        usable = False

    first_n, expected_steps = args.first_n, None
    if args.log:
        first_n, expected_steps = steps_from_log(args.log)

    stretches, level, frame = find_stretches(x, rate, args.min_seconds)
    parts = []
    for start, end in stretches:
        part = stationary_part(x, start, end, rate, level, frame, args.skip_start, args.skip_end)
        if part is not None:
            parts.append(part)
    if not parts:
        print("PROBLEM: no stretch of sound was found")
        return 2
    if expected_steps is not None and len(parts) != expected_steps:
        print(f"PROBLEM: {len(parts)} stretches of sound were found, the firmware played {expected_steps} steps; "
              f"the numbers of voices below may be wrong")
        usable = False

    # First pass, to learn the noise of the cleanest stretch and the ratio
    # of the clocks where nothing is broken. In a stretch that is full of
    # glitches neither can be measured.
    first_pass = [analyse(x, a, b, rate, args) for a, b in parts]
    if any(r is None for r in first_pass):
        print("PROBLEM: no sine was found in a stretch of sound")
        return 2
    quietest = min(r["noise"] / r["signal_rms"] for r in first_pass)

    results = []
    for index, (a, b) in enumerate(parts):
        r = analyse(x, a, b, rate, args, noise_cap=4 * quietest * first_pass[index]["signal_rms"])
        nominal = [note_hz(n) for n in TONE_NOTES[:len(r["freqs"])]]
        ratio = float(np.mean([f / g for f, g in zip(r["freqs"], nominal)])) if len(nominal) == len(r["freqs"]) else 1.0
        results.append({"r": r, "first": a, "last": b, "ratio": ratio})
    if any(abs(e["ratio"] - 1) > 0.03 for e in results):
        print("PROBLEM: the sines found are not within 3 per cent of the tones of the bench firmware "
              f"({', '.join(f'{note_hz(n):.1f}' for n in TONE_NOTES)} Hz); the clock ratio and the grid of the "
              "blocks below mean nothing")
        usable = False
    clean_ratios = [e["ratio"] for e in results if not e["r"]["bursts"]]
    clock_ratio = float(np.median(clean_ratios)) if clean_ratios else float(np.median([e["ratio"] for e in results]))
    block_samples = args.block / clock_ratio

    report = {"recording": args.recording, "rate": rate, "bits": bits, "channel": channel + 1, "peak": peak,
              "clock_ratio": clock_ratio, "clock_ratio_from_clean_stretches": bool(clean_ratios),
              "block_samples": block_samples, "stretches": []}
    print(f"clock of the board / clock of the recording: {clock_ratio:.6f} "
          f"({(clock_ratio - 1) * 1e6:+.0f} ppm{'' if clean_ratios else '; from stretches with glitches, not reliable'}); "
          f"one block of {args.block} samples is {block_samples:.3f} samples of the recording")
    print()
    print(" #  voices   from (s)  length (s)  sines (Hz)                 level (dBFS)  residual (dB)  "
          "glitches  bursts  minor")
    for index, entry in enumerate(results):
        r, a, b = entry["r"], entry["first"], entry["last"]
        residual, clean_blocks, tone_levels = residual_level(x, a, b, rate, r["freqs"], r["bursts"], r["order"])
        groups = glitch_groups(r["positions"], r["peaks"], block_samples)
        kept = [i for g in groups for i in g]
        grid = spacing(r["positions"][kept], block_samples)
        n = first_n + index if first_n is not None else None
        item = {
            "index": index + 1, "voices": n, "from_s": a / rate, "seconds": (b - a) / rate,
            "freqs": r["freqs"], "tone_levels_dbfs": tone_levels, "clock_ratio": entry["ratio"],
            "signal_dbfs": 20 * math.log10(r["signal_rms"]), "residual_db": residual, "clean_blocks": clean_blocks,
            "filtered_noise_db": 20 * math.log10(r["noise"] / r["signal_rms"]),
            "glitches": len(groups), "bursts": len(kept), "minor": r["minor"],
            "glitch_times_s": [float(r["positions"][g[0]]) / rate for g in groups[:50]],
            "largest_burst_db": 20 * math.log10(float(r["peaks"].max()) / r["signal_rms"]) if len(kept) else None,
            "spacing": grid,
        }
        report["stretches"].append(item)
        print(f"{index + 1:2}  {'' if n is None else n:>6}  {a / rate:9.2f}  {(b - a) / rate:10.2f}  "
              f"{', '.join(f'{f:.3f}' for f in r['freqs']):26} {item['signal_dbfs']:12.1f}  "
              f"{'-' if residual is None else f'{residual:.1f}':>13}  {len(groups):8}  {len(kept):6}  "
              f"{r['minor']:5}")
        if groups:
            times = ", ".join(f"{t:.4f}" for t in item["glitch_times_s"][:8])
            more = f" and {len(groups) - 8} more" if len(groups) > 8 else ""
            print(f"      glitches at {times} s{more}; largest burst {item['largest_burst_db']:+.1f} dB "
                  f"relative to the signal")
        if grid:
            print(f"      grid of the blocks: the {grid['bursts']} bursts agree modulo the block to "
                  f"{grid['together']:.2f} (1 = same place in the block; for places at random a value this large "
                  f"has probability {grid['together_chance']:.1e})")
            if grid["distances"]:
                print(f"      distances between neighbouring bursts: {grid['on_grid']} of {grid['distances']} are "
                      f"within 2 samples of a multiple of the block (by chance {100 * grid['chance']:.0f} %); "
                      f"median distance from a multiple {grid['median_off']:.2f} samples; most frequent distances "
                      f"in blocks: {', '.join(str(c) for c in grid['common_blocks'])}")

    print()
    clean = [s for s in report["stretches"] if s["glitches"] == 0]
    if clean:
        worst = max(s["residual_db"] for s in clean if s["residual_db"] is not None)
        print(f"{len(clean)} of {len(report['stretches'])} stretches have no glitch; in these the residual is at most "
              f"{worst:.1f} dB relative to the signal")
    else:
        print(f"every one of the {len(report['stretches'])} stretches has glitches")
    status = 0 if usable else 2
    if args.clean_up_to is not None:
        if first_n is None:
            print("PROBLEM: --clean-up-to needs --from or --log")
            status = 2
        else:
            wrong = [s for s in report["stretches"]
                     if (s["voices"] <= args.clean_up_to) != (s["glitches"] == 0)]
            for s in wrong:
                print(f"NOT AS EXPECTED: {s['voices']} voices: {s['glitches']} glitches")
            if not wrong:
                print(f"as expected: no glitch with up to {args.clean_up_to} voices, glitches with more")
            status = max(status, 1 if wrong else 0)
    report["status"] = status
    if args.json:
        with open(args.json, "w") as f:
            json.dump(report, f, indent=1)
    return status


if __name__ == "__main__":
    sys.exit(main())
