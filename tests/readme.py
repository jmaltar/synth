#!/usr/bin/env python3
"""The C++ listings of the engine README.

  readme.py extract <README.md> <dir>   writes every listing to <dir>/readme_<name>.cpp
  readme.py report <dir>                prints what the three examples did when run.sh ran them
  readme.py diagnose                    reduces the messages of g++ on stdin to where the
                                        error is reported and which requirement failed
"""
import re
import sys
import numpy as np

fs, BL = 48000, 16

def extract(readme, out):
    text = open(readme).read()
    n = 0
    for m in re.finditer(r"(?:<!-- example: (\w+) -->\n)?```cpp\n(.*?)```", text, flags=re.S):
        n += 1
        name = m.group(1) or str(n)
        open(f"{out}/readme_{name}.cpp", "w").write(m.group(2))
        print(name)

def report(out):
    rd = lambda name: np.fromfile(f"{out}/{name}.f32", dtype=np.float32).astype(np.float64)
    txt = dict(line.split() for line in open(f"{out}/readme_run.txt"))
    seconds = lambda key: int(txt[key]) * BL / fs

    print("  a new voice (Ping), one slot, note 69:")
    x = rd("readme_ping_held")
    seg = x[:fs]; n = 1 << 21
    X = np.abs(np.fft.rfft(seg * np.hanning(len(seg)), n)); k = int(np.argmax(X))
    a, b, c = np.log(X[k - 1]), np.log(X[k]), np.log(X[k + 1])
    print(f"    pitch {(k + 0.5 * (a - c) / (a - 2 * b + c)) * fs / n:.2f} Hz, first sample {x[0]:.1e}")
    freed = int(txt["ping_held_freed"]) * BL
    print(f"    key held: slot freed after {freed / fs:.3f} s, all samples after that are zero: {bool(np.all(x[freed:] == 0))}")
    x = rd("readme_ping_released"); freed = int(txt["ping_released_freed"]) * BL
    expected = 0.1 * (3 - 3 * 0.5 / 2) / 3
    print(f"    key released after 0.5 s: slot freed {freed / fs - 0.5:.3f} s later (expected from the two decay times: {expected:.3f} s), all samples after that are zero: {bool(np.all(x[freed:] == 0))}")

    print("  a new envelope (ADSR_Linear), attack 0.1 s, decay 0.2 s, sustain 0.5, release 0.3 s, key released at 0.5 s:")
    x = rd("readme_envelope")
    t = np.arange(1, len(x) + 1) / fs
    ideal = np.interp(t, [0, 0.1, 0.3, 0.5, 0.8, 10], [0, 1, 0.5, 0.5, 0, 0])
    print(f"    largest difference from the straight segments: {np.abs(x - ideal).max():.1e}")
    print(f"    value 1 reached at {(np.argmax(x >= 1) + 1) / fs:.4f} s, zero from {(np.nonzero(x)[0][-1] + 2) / fs:.4f} s on, active() false from {seconds('envelope_idle'):.4f} s on")
    print(f"    in FMVoice through Synth, key released at 1.0 s, release 1.5 s: slot freed {seconds('envelope_synth_freed') - 1.0:.3f} s later")

    print("  a new effect (LowPass):")
    x, y = rd("readme_lowpass_in"), rd("readme_lowpass_out")
    rms = lambda v: np.sqrt(np.mean(v[fs // 2:] ** 2))
    print(f"    sine of 1000 Hz with set_cutoff(1000): {20 * np.log10(rms(y) / rms(x)):.2f} dB")
    x = rd("readme_lowpass_impulse")
    print(f"    one sample of 1 as the input with set_cutoff(1000): sum of the output {x.sum():.4f}, last non-zero sample at {np.nonzero(x)[0][-1] / fs * 1000:.1f} ms, subnormal samples: {int(((np.abs(x) > 0) & (np.abs(x) < np.finfo(np.float32).tiny)).sum())}")
    print(f"    with the coefficient 1, one FM note through synth(out, filter): largest difference from synth(out) {txt['lowpass_identity_difference']} (peak {txt['lowpass_identity_peak']})")

def diagnose():
    error = requirement = None
    for line in sys.stdin:
        m = re.match(r".*?([\w.]+):(\d+):\d+: (error|note): (.*)", line)
        if not m:
            continue
        if m.group(3) == "error" and error is None:
            error = f"{m.group(1)}:{m.group(2)}: error: {m.group(4).split(' for ')[0]}"
        if "required expression" in m.group(4) and requirement is None:
            requirement = f"{m.group(1)}:{m.group(2)}: {m.group(4)}"
    print(f"{error}; {requirement}")

if __name__ == "__main__":
    if sys.argv[1] == "extract":
        extract(sys.argv[2], sys.argv[3])
    elif sys.argv[1] == "report":
        report(sys.argv[2])
    else:
        diagnose()
