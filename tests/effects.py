#!/usr/bin/env python3
"""Checks of the effects (delay, reverberator) from the renders made by run.sh."""
import sys
import numpy as np

out, nofloor = sys.argv[1], sys.argv[2]
fs, BL = 48000, 16
rd = lambda name, d=out: np.fromfile(f"{d}/{name}.f32", dtype=np.float32)
txt = dict(line.split() for line in open(f"{out}/effects.txt"))
times = lambda path: {k: float(v) for k, v in (line.split() for line in open(path))}
subnormal = lambda x: int(((np.abs(x) > 0) & (np.abs(x) < np.finfo(np.float32).tiny)).sum())
last = lambda x: int(np.nonzero(x)[0][-1])

print("== 10. Effects: a feedback delay and a reverberator on the mixed signal ==")
dry, off, chain, hand, rev = (rd(n) for n in ("fx_dry", "fx_off", "fx_chain", "fx_hand", "fx_hand_reversed"))
print("  a chord of three FM notes, held for 1 s, four slots:")
print(f"    synth(out, delay, reverb) with both effects at mix 0: identical to render(): {bool(np.all(off == dry))}, left and right channel differ in {txt['off_channels_differ']} samples")
print(f"    synth(out, delay, reverb) identical to render() followed by delay.process() and reverb.process(): {bool(np.all(chain == hand))}")
print(f"    and to the two effects by hand in the other order: {bool(np.all(chain == rev))} (largest difference {np.abs(chain.astype(np.float64) - rev).max():.1e})")
print(f"    16-bit output with the effects differs from the converted float output in {txt['s16_differ']} samples")
freed = int(txt["freed_at"]) * BL
after = np.abs(chain[freed:freed + fs // 10]).max()
print(f"    all slots are free {freed / fs:.3f} s after the start; the dry signal is zero from there on: {bool(np.all(dry[freed:] == 0))}")
print(f"    largest sample of the output with the effects in the following 0.1 s: {after:.4f} ({after / np.abs(chain).max():.2f} of its peak)")
print(f"    last non-zero sample of the output with the effects: {last(chain) / fs:.3f} s, i.e., {(last(chain) - freed) / fs:.3f} s after the slots were freed; subnormal samples: {subnormal(chain)}")
print(f"    peak without effects {np.abs(dry).max():.3f}, with the delay and the reverberator {np.abs(chain).max():.3f}")

print("  delay, one sample of 1 as the input:")
for name, length, feedback, mix in (("fx_delay_default", 12000, 0.4, 0.3), ("fx_delay_1000", 1000, 0.5, 0.25)):
    x = rd(name).astype(np.float64); nz = np.nonzero(x)[0][1:]
    k = np.arange(1, len(nz) + 1)
    expected = np.float32(mix) * np.float64(np.float32(feedback)) ** (k - 1)
    print(f"    length {length}, feedback {feedback}, mix {mix}: {len(nz)} repetitions, all at multiples of {length} samples: {bool(np.all(nz == k * length))}, "
          f"largest relative error of their amplitudes {np.abs(x[nz] / expected - 1).max():.1e}, last one at {nz[-1] / fs:.3f} s with {x[nz[-1]]:.1e}, zero after it")
print(f"    length set to 50000 with a delay line of 12000 samples: identical to length 12000: {bool(np.all(rd('fx_delay_too_long') == rd('fx_delay_default')))}")

def t60(h):
    """Time of a 60 dB fall, from the slope of the remaining energy between -5 and -35 dB."""
    energy = np.cumsum(h[::-1].astype(np.float64) ** 2)[::-1]
    db = 10 * np.log10(energy[energy > 0] / energy[0])
    i = np.nonzero((db < -5) & (db > -35))[0]
    return -60 / (np.polyfit(i / fs, db[i], 1)[0])

print("  reverberator, one sample of 1 as the input, mix 1:")
x = rd("fx_reverb_default"); nz = np.nonzero(x)[0]
print(f"    first reverberated sample: number {nz[1]} with {x[nz[1]]:.4f} (expected: {1427} with 0.25 * 0.7 * 0.7 = 0.1225)")
print(f"    without a call to set_decay() identical to set_decay(1.5): {bool(np.all(x[:len(rd('fx_reverb_1.5'))] == rd('fx_reverb_1.5')))}")
print(f"    {'set_decay, s':>14s} {'measured, s':>12s} {'last non-zero sample, s':>24s} {'subnormal samples':>18s}")
for seconds in ("0.5", "1.5", "3.0"):
    x = rd(f"fx_reverb_{seconds}"); wet = x.copy(); wet[0] = 0
    print(f"    {seconds:>14s} {t60(wet):12.2f} {last(x) / fs:24.3f} {subnormal(x):18d}")
x = rd("fx_reverb_0"); wet = x.copy(); wet[0] = 0
print(f"    set_decay(0), i.e., only the all-pass filters ring: {t60(wet):.2f} s, last non-zero sample at {last(x) / fs:.3f} s")

print("  the same without the replacement of small values by zero (effect_quiet), 40 s of the chord:")
x = rd("fx_chain", nofloor); sub = (np.abs(x) > 0) & (np.abs(x) < np.finfo(np.float32).tiny)
print(f"    subnormal samples in the output: {int(sub.sum())}, the first one at {np.nonzero(sub)[0][0] / fs:.2f} s; samples in the last second that are not zero: {int(np.count_nonzero(x[-fs:]))}, the largest of them {np.abs(x[-fs:]).max():.1e}")

a, b = times(f"{out}/effects_time.txt"), times(f"{nofloor}/effects_time.txt")
print("  ns per block of 16 samples on this computer (median of five), as built / without effect_quiet:")
print(f"    delay, noise as the input:                  {a['delay']:6.1f} / {b['delay']:6.1f}")
print(f"    reverberator, noise as the input:           {a['reverb']:6.1f} / {b['reverb']:6.1f}")
print(f"    four held FM notes, Synth alone:            {a['synth']:6.1f} / {b['synth']:6.1f}")
print(f"    four held FM notes, delay and reverberator: {a['synth_effects']:6.1f} / {b['synth_effects']:6.1f}")
ta, tb = (np.loadtxt(f"{d}/effects_tail.txt") for d in (out, nofloor))
print(f"  reverberator 20 to 22 s after an impulse, ns per block, smallest and largest of {len(ta)} runs: as built {ta.min():.1f} to {ta.max():.1f}, without effect_quiet {tb.min():.1f} to {tb.max():.1f}")
print(f"  sizeof on this computer: Delay<16> {txt['sizeof_delay']}, Reverb<16> {txt['sizeof_reverb']}")
