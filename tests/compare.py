#!/usr/bin/env python3
"""Checks 1 to 4: compares the renders produced by run.sh.

Without renders of the submitted engine (v1_*.f32) the checks 1 and 2 are skipped.
"""
import glob, os, sys
import numpy as np

out = sys.argv[1]
fs = 48000.0
rd = lambda p: np.fromfile(p, dtype=np.float32).astype(np.float64)

have_v1 = bool(glob.glob(f"{out}/v1_*.f32"))
skipped = "  no tag v1-submitted in this repository, skipped"

print("== 1. Submitted engine (v1) against the present engine with the table envelope ==")
identical, differing = 0, []
for f1 in sorted(glob.glob(f"{out}/v1_*.f32")):
    name = os.path.basename(f1)[3:-4]
    a, b = rd(f1), rd(f"{out}/v2_ADSR_LI_{name}.f32")
    d = np.abs(a - b)
    if d.max() == 0.0:
        identical += 1
    else:
        differing.append((name, d.max(), np.abs(np.diff(a)).max(), np.abs(np.diff(b)).max()))
print(f"bit-identical renders: {identical} of {identical + len(differing)}" if have_v1 else skipped)
for name, m, ja, jb in differing:
    print(f"  differs: {name:30s} max|diff| = {m:.2e}   largest sample-to-sample jump: v1 {ja:.4f}, present {jb:.4f}")

print("\n== 2. The same, with the new note delayed by one block in the present engine ==")
if not have_v1:
    print(skipped)
for f1 in sorted(glob.glob(f"{out}/v1_*_steal_*.f32")):
    name = os.path.basename(f1)[3:-4]
    a, b = rd(f1), rd(f"{out}/v2delay_{name}.f32")
    d = np.abs(a - b); idx = np.nonzero(d > 1e-6)[0]
    print(f"  {name:30s} max|diff| = {d.max():.2e}   differs only in {idx[0]/fs:.4f}-{idx[-1]/fs:.4f} s")

print("\n== 3. Envelope curves: table (ADSR_LI), ramp (ADSR_Ramp) and the ideal curve ==")
def c(u): return (np.exp(-2 * u) - np.exp(-2)) / (1 - np.exp(-2))
def ideal(a, d, s, r, hold, n):
    t = (np.arange(n) + 1) / fs
    y = np.zeros(n)
    if hold >= a + d:
        A = t <= a; D = (t > a) & (t <= a + d); S = (t > a + d) & (t <= hold); R = (t > hold) & (t <= hold + r)
        y[A] = 1 - c(t[A] / a); y[D] = s + (1 - s) * c((t[D] - a) / d); y[S] = s; y[R] = s * c((t[R] - hold) / r)
    else:
        A = t <= hold; R = (t > hold) & (t <= hold + r); lvl = 1 - c(hold / a)
        y[A] = 1 - c(t[A] / a); y[R] = lvl * c((t[R] - hold) / r)
    return y
cases = [("carrier, block 16", "li16_car", "rp16_car", (0.1, 0.1, 0.8, 1.5, 1.0)),
         ("carrier, ramp at block 64", "li16_car", "rp64_car", (0.1, 0.1, 0.8, 1.5, 1.0)),
         ("modulator, block 16", "li16_mod", "rp16_mod", (0.2, 0.5, 0.7, 0.3, 1.0)),
         ("released in attack, block 16", "li16_early", "rp16_early", (0.1, 0.1, 0.8, 1.5, 0.05))]
print(f"  {'case':30s} {'|table-ideal|':>14s} {'|ramp-ideal|':>13s} {'largest step table':>19s} {'ramp':>8s}")
for name, li, rp, args in cases:
    a, b = rd(f"{out}/{li}.f32"), rd(f"{out}/{rp}.f32"); n = min(a.size, b.size); a, b = a[:n], b[:n]; y = ideal(*args, n)
    print(f"  {name:30s} {np.abs(a - y).max():14.4f} {np.abs(b - y).max():13.4f} {np.abs(np.diff(a)).max():19.5f} {np.abs(np.diff(b)).max():8.5f}")
a = rd(f"{out}/li16_car.f32"); j = np.abs(np.diff(a)).argmax()
print(f"  largest step of the table envelope: sample {j + 1} (t = {(j + 1) / fs * 1000:.1f} ms), {a[j]:.5f} -> {a[j + 1]:.5f}")
hold = int(1.0 * fs); span = int(0.1 * fs) + int(0.1 * fs) + int(1.5 * fs)
print(f"  table envelope, carrier: at the sustain level from sample {int(np.argmax(a == np.float32(0.8))) + 1} on (attack + decay = {int(0.2 * fs)} samples), "
      f"zero from sample {int(np.nonzero(a)[0][-1]) + 2 - hold} after the release of the key on (release = {int(1.5 * fs)} samples)")
print(f"  table envelope, carrier: 1024 points for {span} samples, i.e., one point every {span / 1024:.1f} samples ({span / 1024 / fs * 1000:.2f} ms); "
      f"half a block of 16 samples: {8 / fs * 1000:.3f} ms")

print("\n== 4. Renders with the ramp envelope ==")
for f in sorted(glob.glob(f"{out}/v2_ADSR_Ramp_*_sine.f32")):
    name = os.path.basename(f)[13:-4]
    b, a = rd(f), rd(f.replace("ADSR_Ramp", "ADSR_LI"))
    print(f"  {name:26s} peak table {np.abs(a).max():.4f} ramp {np.abs(b).max():.4f}   largest jump table {np.abs(np.diff(a)).max():.4f} ramp {np.abs(np.diff(b)).max():.4f}   silent at the end: {bool(np.all(b[-4800:] == 0))}")
