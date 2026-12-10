#!/usr/bin/env python3
"""Checks of the plucked-string voice from the renders made by run.sh."""
import sys
import numpy as np

out = sys.argv[1]
fs, BL = 48000, 16
rd = lambda name: np.fromfile(f"{out}/{name}.f32", dtype=np.float32).astype(np.float64)
blocks = lambda name: [int(v) for v in open(f"{out}/{name}.txt").read().split()]
hz = lambda note: 440.0 * 2 ** ((note - 69) / 12)

def pitch(x, target, start, dur):
    """Frequency of the spectral peak closest to target, in Hz."""
    seg = x[start:start + int(dur * fs)]
    n = 1 << 21
    X = np.abs(np.fft.rfft(seg * np.hanning(len(seg)), n)); f = np.fft.rfftfreq(n, 1 / fs)
    band = (f > target * 0.94) & (f < target * 1.06)
    k = np.nonzero(band)[0][0] + np.argmax(X[band])
    a, b, c = np.log(X[k - 1]), np.log(X[k]), np.log(X[k + 1])
    return (k + 0.5 * (a - c) / (a - 2 * b + c)) * fs / n
cents = lambda f, target: 1200 * np.log2(f / target)

print("== 7. Plucked-string voice, one held note: pitch and the time after which the slot is freed ==")
print(f"  {'note':>4s} {'target Hz':>10s} {'measured Hz':>12s} {'error, cents':>13s} {'without tuning filter':>22s} {'slot freed after, s':>20s}")
for note in (33, 45, 57, 69, 81, 93, 105, 117):
    x = rd(f"string_{note}"); t = hz(note); freed = blocks(f"string_{note}")[1] * BL / fs
    m = pitch(x, t, int(0.005 * fs), min(2.0, max(0.02, 0.6 * freed)))
    period = fs / t; untuned = fs / (round(period - 0.5) + 0.5)
    print(f"  {note:4d} {t:10.2f} {m:12.2f} {cents(m, t):+13.2f} {cents(untuned, t):+16.2f} cents {freed:20.3f}")
x = rd("string_24"); m = pitch(x, hz(36), int(0.005 * fs), 2.0)
print(f"  note 24 ({hz(24):.2f} Hz, below the lowest pitch of the delay line, {fs / 1024:.1f} Hz) sounds at {m:.2f} Hz")
for name, off in (("string_released_57", 1.0), ("string_released_105", 0.05)):
    x = rd(name); note, b = blocks(name)
    print(f"  note {note} released after {off} s: slot freed {b * BL / fs - off:.3f} s later, all samples after that are zero: {bool(np.all(x[(b + 1) * BL:] == 0))}")
note, b = blocks("string_uniform_105")
print(f"  for comparison, the first version of the voice (uniform noise as the excitation), note 105 held: slot freed after {b * BL / fs:.3f} s")

print("\n== 8. Plucked-string voice: a sounding voice is taken by a new note; a note is dropped ==")
ref, x = rd("string_steal_ref"), rd("string_steal")
on = (3000 + 30) * BL                      # sample at which the second note is pressed
start = blocks("string_steal")[0] * BL     # sample at which it starts to sound
gain = np.abs(x[:1000]).max()
fade = slice(on, start)
print(f"  one slot, note 57 released at 1.000 s, note 64 pressed at {on / fs:.4f} s while the string is at {np.abs(ref[on:on + 240]).max() / gain:.3f} of its initial amplitude")
print(f"  identical to the render without the second note before that: {bool(np.all(x[:on] == ref[:on]))}")
print(f"  second note starts {start - on} samples ({(start - on) / fs * 1000:.1f} ms) later")
print(f"  during the fade no sample is larger than in the render without the second note: {bool(np.all(np.abs(x[fade]) <= np.abs(ref[fade])))}")
print(f"  largest sample in the last block of the fade, relative to the initial amplitude: {np.abs(x[start - BL:start]).max() / gain:.1e}")
m = pitch(x, hz(64), start + int(0.005 * fs), 1.0)
print(f"  pitch of the second note: {m:.2f} Hz, error {cents(m, hz(64)):+.2f} cents")
a, b = rd("string_drop"), rd("string_held")
print(f"  four slots, four held notes and a fifth one pressed: identical to the render without the fifth note: {bool(np.all(a == b))}")
for sc in ("plain", "retrigger", "drop"):
    a = rd(f"string_{sc}")
    print(f"  four slots, sequence '{sc}': peak {np.abs(a).max():.4f}, silent at the end: {bool(np.all(a[-4800:] == 0))}")
