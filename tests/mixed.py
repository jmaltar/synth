#!/usr/bin/env python3
"""Checks of a Synth with two voice types from the renders made by run.sh."""
import sys
import numpy as np

out = sys.argv[1]
fs, BL, B = 48000, 16, 3000
rd = lambda name: np.fromfile(f"{out}/{name}.f32", dtype=np.float32)
same = lambda a, b: bool(a.size == b.size and np.all(a == b))

print("  only one of the two types is played: identical to a Synth of that type alone")
for kind in ("fm", "string"):
    for sc in ("steal", "retrigger"):
        print(f"    {kind:6s} {sc:10s} {same(rd(f'mixed_{kind}_{sc}'), rd(f'mixed_{kind}_{sc}_ref'))}")

x = rd("mixed_both").astype(np.float64)
ref = rd("mixed_both_fm").astype(np.float64) + rd("mixed_both_string").astype(np.float64)
print(f"  two FM notes and two string notes together: largest difference from the sum of the two separate renders {np.abs(x - ref).max():.1e} (peak {np.abs(x).max():.3f})")

x = rd("mixed_split").astype(np.float64)
parts = [rd(f"mixed_split_{k}").astype(np.float64) for k in ("string", "fm", "simple")]
print("  keyboard split, three voice types in one Synth (string below note 48, FM voice from 48 to 71, oscillator voice from 72 on), keys 40, 43, 55, 76:")
print(f"    largest difference from the sum of the three separate renders {np.abs(x - sum(parts)).max():.1e} (peak {np.abs(x).max():.3f}; peaks of the three zones alone {', '.join(f'{np.abs(p).max():.3f}' for p in parts)})")

print(f"  all slots held, a further note of each type and a note of a type that does not exist: nothing changes: {same(rd('mixed_held'), rd('mixed_held_more'))}")

x, fm, string = rd("mixed_change"), rd("mixed_change_fm"), rd("mixed_change_string")
on = (B + 30) * BL; start = on + 512
print(f"  one slot, FM note released at 1.000 s, string note pressed at {on / fs:.4f} s while the FM voice still sounds:")
print(f"    identical to the FM voice alone before that: {same(x[:on], fm[:on])}")
print(f"    during the fade no sample is larger than for the FM voice alone: {bool(np.all(np.abs(x[on:start]) <= np.abs(fm[on:start])))}")
print(f"    last sample of the fade: {abs(x[start - 1]):.1e} (the FM voice alone at that sample: {abs(fm[start - 1]):.3f})")
print(f"    from {start / fs:.4f} s on identical to the string voice alone: {same(x[start:], string[:x.size - start])}")

x, ref, default = rd("mixed_again"), rd("mixed_again_fm"), rd("mixed_again_fm_default")
first, third = x[:5 * B // 2 * BL], x[7 * B // 2 * BL:]
print("  parameters set with configure() (square carrier, modulation index 2), FM note, string note, the FM note again:")
print(f"    first FM note identical to a Synth<FM> configured in the same way: {same(first, ref[:first.size])}, to one that is not configured: {same(first, default[:first.size])}")
print(f"    FM note after the slot has been a string identical to the first one: {same(third, first)}")
