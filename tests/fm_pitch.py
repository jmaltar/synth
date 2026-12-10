#!/usr/bin/env python3
"""Strongest components of the second half of a held FM note of 440 Hz (both envelopes in the sustain)."""
import sys
import numpy as np
fs = 48000
for name in sys.argv[1:]:
    y = np.fromfile(name, dtype=np.float32).astype(float)[fs:]
    n = len(y)
    s = np.abs(np.fft.rfft(y * np.hanning(n)))
    f = np.fft.rfftfreq(n, 1 / fs)
    peaks = []
    for i in np.argsort(s)[::-1]:
        if f[i] > 20 and all(abs(f[i] - p) > 20 for p in peaks):
            peaks.append(f[i])
        if len(peaks) == 4:
            break
    off = max(min(abs(p - k * 440) for k in range(1, 40)) for p in peaks)
    label = name.rsplit("/", 1)[-1].replace(".f32", "").replace("fm_pitch_", "")
    engine, index = label.split("_")
    print(f"  {engine}, index {index}: strongest components at {', '.join(f'{p:.0f}' for p in sorted(peaks))} Hz; "
          f"largest distance from a harmonic (440, 880, ... Hz): {off:.0f} Hz")
