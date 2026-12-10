#!/usr/bin/env python3
"""Tests the output format and the host scripts together, without a board.

bench_host.cpp is compiled from the same header as the firmware, for several
configurations, and run with its fake cycle counter: every call of the engine
then "takes" 500 cycles, plus 1000 per sounding voice, plus the block number
modulo 16, and the period between two blocks is the nominal one. The log it
writes is read with bench_parse.py and compared with what these rules give.
The recorder is tested through a pseudo-terminal.

    test_bench.py [--engine <engine directory>] [--bench-dir ../shared]

Python 3 with numpy; needs g++.
"""

import argparse
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bench_parse      # noqa: E402

CONFIGURATIONS = {
    # name: (definitions, expected scenario runs)
    "fm": (["-DSYNTH_N_VOICES=16", "-DBENCH_REPS=2"], 4),
    "fm_ramp_64": (["-DSYNTH_N_VOICES=16", "-DBENCH_ENV=BENCH_RAMP", "-DBENCH_BL=64", "-DBENCH_REPS=1"], 2),
    "fm_virtual": (["-DSYNTH_N_VOICES=4", "-DBENCH_VOICE=BENCH_FM_VIRTUAL", "-DBENCH_REPS=1"], 2),
    "ks": (["-DSYNTH_N_VOICES=6", "-DBENCH_VOICE=BENCH_KS", "-DBENCH_REPS=1"], 1),
    "fm_ks": (["-DSYNTH_N_VOICES=6", "-DBENCH_VOICE=BENCH_FM_KS", "-DBENCH_REPS=1", "-DBENCH_TC_REPS=3"], 6),
    "fx": (["-DSYNTH_N_VOICES=6", "-DBENCH_FX=BENCH_BOTH", "-DBENCH_REPS=1", "-DBENCH_OLD_WINDOW=1"], 2),
    "long": (["-DSYNTH_N_VOICES=6", "-DBENCH_SCENARIOS=BENCH_LONG", "-DBENCH_LONG_S=120", "-DBENCH_LONG_N=4"], 1),
    # More slots than the fake board can play: a call "takes" 500 + 1000 n
    # cycles of a period of 32000, so 31 voices fit and 32 do not.
    "overload": (["-DSYNTH_N_VOICES=36", "-DBENCH_REPS=1", "-DBENCH_SCENARIOS=BENCH_SWEEP", "-DBENCH_QUEUE=80"], 1),
    "audio": (["-DSYNTH_N_VOICES=34", "-DBENCH_SCENARIOS=BENCH_AUDIO", "-DBENCH_AUDIO_FROM=29", "-DBENCH_AUDIO_S=70",
               "-DSYNTH_HEADROOM=0.25"], 1),
    "simple_48": (["-DSYNTH_N_VOICES=48", "-DBENCH_VOICE=BENCH_SIMPLE", "-DBENCH_REPS=1"], 2),
    "simple_130": (["-DSYNTH_N_VOICES=130", "-DBENCH_VOICE=BENCH_SIMPLE", "-DBENCH_REPS=1", "-DBENCH_QUEUE=300",
                    "-DBENCH_SCENARIOS=(BENCH_SWEEP|BENCH_BURST|BENCH_AUDIO)", "-DBENCH_AUDIO_FROM=129",
                    "-DBENCH_AUDIO_S=2"], 3),
}

failures = []


def check(condition, text):
    print(("ok    " if condition else "FAIL  ") + text)
    if not condition:
        failures.append(text)


def build_and_run(name, definitions, engine, bench_dir, directory):
    binary = directory / f"bench_host_{name}"
    sources = [engine / n for n in ("adsr.cpp", "oscillator.cpp", "voice.cpp")]
    subprocess.run(["g++", "-std=c++20", "-O2", "-Wall", "-Wextra", *definitions, "-I", str(engine),
                    "-I", str(bench_dir), str(bench_dir / "bench_host.cpp"), *[str(s) for s in sources],
                    "-o", str(binary)], check=True)
    log = directory / f"{name}.log"
    with open(log, "w") as f:
        subprocess.run([str(binary), "fake"], stdout=f, check=True)
    return log


def test_configuration(name, definitions, expected_runs, engine, bench_dir, directory):
    log = build_and_run(name, definitions, engine, bench_dir, directory)
    runs, problems, bad = bench_parse.read_log(str(log))
    check(len(runs) == 1 and bad == 0, f"{name}: one run, every checksum right")
    run = runs[0]
    bench_parse.check_run(run, problems)
    check(not problems, f"{name}: no inconsistency ({problems[:2]})")
    check(len(run["ends"]) == expected_runs, f"{name}: {expected_runs} scenario runs ({len(run['ends'])})")
    check(run["done"] is not None and run["done"]["dropped"] == 0, f"{name}: done, no window dropped")

    run["reference_period"] = bench_parse.reference_period(run)
    rows = [bench_parse.window_row(run, run["windows"][w]) for w in run["order"]]
    budget = run["header"]["budget"]
    check(budget == 96000000 * run["header"]["bl"] // 48000, f"{name}: nominal period {budget} cycles")
    # The rule of the fake counter, window by window. The number of sounding
    # voices is known where it did not change during the window.
    wrong = 0
    steady = [r for r in rows if r["act_min"] == r["act_max"]]
    for r in steady:
        base = 500 + 1000 * r["act_min"]
        if not (base <= r["min"] and r["max"] <= base + 15 and abs(r["mean"] - (base + 7.5)) < 8):
            wrong += 1
        # The next block starts one nominal period after the last one, or
        # when the last one has ended, if it took longer.
        period = budget if base + 15 <= budget else base + 7.5
        if r["nb"] > 1 and abs(r["period_mean"] - period) > 0.5:
            wrong += 1
        # over, miss and the lag follow from the duration in the same way.
        if (r["over"] > 0) != (base > budget) or (r["miss"] > 0) != (base >= budget) or \
                r["lag"] != (base + (15 if r["nb"] >= 16 else 0)) * run["header"]["bl"] // budget:
            wrong += 1
    check(len(steady) > 0 and wrong == 0, f"{name}: {len(steady)} windows follow the rule of the fake counter")

    fitted = bench_parse.fit(run, rows)
    if fitted is not None:
        check(abs(fitted["slope"] - 1000) < 0.01 and abs(fitted["intercept"] - 507.5) < 0.1,
              f"{name}: fitted line {fitted['intercept']:.2f} + {fitted['slope']:.2f} n")
    return run, rows, log


def test_recorder(log, directory):
    """Sends a log through a pseudo-terminal and records it."""
    master, slave = os.openpty()
    recorded = directory / "recorded.log"
    lines = Path(log).read_bytes().splitlines(keepends=True)[:400]
    lines.append(b"SB1 D done=1 windows=0 dropped=0 trace_skipped=0 blocks=1 *00\r\n")   # checksum fixed below
    body = lines[-1].rpartition(b" *")[0]
    value = 0
    for byte in body:
        value ^= byte
    lines[-1] = body + b" *%02X\r\n" % value

    def feed():
        for line in lines:
            os.write(master, line)

    recorder = subprocess.Popen([sys.executable, str(Path(__file__).resolve().parent / "bench_record.py"),
                                 os.ttyname(slave), str(recorded), "--timeout", "20"],
                                stderr=subprocess.PIPE, text=True)
    import time
    time.sleep(0.5)
    thread = threading.Thread(target=feed)
    thread.start()
    _, errors = recorder.communicate(timeout=30)
    thread.join()
    os.close(master)
    os.close(slave)
    check(recorder.returncode == 0, f"recorder: ended at the D line with status 0 ({errors.strip().splitlines()[-1][:80]})")
    written = recorded.read_text().splitlines()[1:]
    sent = [l.decode().rstrip("\r\n") for l in lines]
    check([w.split("\t", 2)[2] for w in written] == sent, f"recorder: {len(written)} lines recorded as sent")
    runs, problems, bad = bench_parse.read_log(str(recorded))
    check(len(runs) == 1 and bad == 0, "recorder: the recorded log is read by the parser")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--engine", default=str(Path(__file__).resolve().parent.parent.parent),
                        help="directory of the engine (default: the one this file is in)")
    parser.add_argument("--bench-dir", default=str(Path(__file__).resolve().parent.parent / "shared"))
    args = parser.parse_args()
    engine, bench_dir = Path(args.engine).resolve(), Path(args.bench_dir).resolve()

    with tempfile.TemporaryDirectory() as temporary:
        directory = Path(temporary)
        results = {}
        for name, (definitions, expected_runs) in CONFIGURATIONS.items():
            results[name] = test_configuration(name, definitions, expected_runs, engine, bench_dir, directory)

        # Numbers of windows: sweep has 2 + 2 per slot + 1, burst 6.
        run, rows, log = results["fm"]
        check(len(rows) == 2 * ((3 + 2 * 16) + 7), f"fm: {len(rows)} windows in two repetitions of sweep and burst")
        run, rows, _ = results["fx"]
        chord = [r for r in rows if r["scn"] == "tail" and r["win"] == "C"]
        late = [r for r in rows if r["scn"] == "tail" and r["win"] == "D6"]
        check(len(chord) == 1 and chord[0]["nz"] > 0, "fx: the chord window has non-zero samples")
        check(len(late) == 1 and late[0]["nz"] == 0 and late[0]["den"] == 0,
              "fx: 35 s after the chord the output is exactly zero (effect_quiet is on)")
        check(len(run["old"]) > 10, f"fx: {len(run['old'])} free-running 3 s windows (O lines)")
        run, rows, _ = results["fm_ks"]
        labels = {r["win"] for r in rows if r["scn"] == "typechange"}
        check(labels == {"AB1", "ABN", "BA1", "BAN", "AA1", "AAN", "BB1", "BBN"}, "fm_ks: the eight type-change windows")
        run, rows, _ = results["long"]
        check(sum(1 for r in rows if r["win"] == "L") == 2 and all(r["act_min"] == 4 for r in rows if r["win"] == "L"),
              "long: two windows of 60 s with four voices")

        # The largest number of voices. The fake board plays 31.
        for name in ("overload", "audio", "simple_48"):
            run, rows, _ = results[name]
            found = {l["scn"]: l for l in bench_parse.limit(run, rows)}
            scenario = "audio" if name == "audio" else "sweep"
            l = found[scenario]
            check(l["kept_up_to"] == 31 and l["first_failure"] == 32 and "over=" in l["what_failed"]
                  and "miss=" in l["what_failed"] and "slip=" in l["what_failed"],
                  f"{name}: kept up with 31 voices, not with 32 ({l['what_failed'][:60]})")
        run, rows, _ = results["simple_48"]
        check(any(r["late"] > 0 for r in rows if r["act_min"] >= 48) and
              all(r["late"] == 0 for r in rows if r["act_max"] <= 47),
              "simple_48: blocks are late from 48 voices on (a call longer than 1.5 periods)")
        check(sorted(r["note"] for r in rows if r["scn"] == "sweep" and r["win"] == "T") == list(range(24, 72))
              and [r["note"] for r in results["fm"][1] if r["scn"] == "sweep" and r["win"] == "T"][:3] == [48, 50, 52],
              "simple_48: with more than 40 slots the notes are one semitone apart from 24; with 16 slots 48, 50, ...")
        run, rows, _ = results["simple_130"]
        check([r["note"] for r in rows if r["scn"] == "sweep" and r["win"] == "T"] == [24 + k % 100 for k in range(130)]
              and [r["act_max"] for r in rows if r["scn"] == "sweep" and r["win"] == "S"] == list(range(1, 131))
              and all(r["act_min"] == 130 for r in rows if r["scn"] == "burst" and r["win"] in ("S", "S2"))
              and [r["act_min"] for r in rows if r["scn"] == "audio" and r["win"] == "A"] == [129, 130],
              "simple_130: with more than 100 slots every note-on still gets a slot (sweep 1 to 130 voices, burst "
              "130, audio 129 and 130), the notes start again after 100")
        run, rows, _ = results["fm"]
        found = bench_parse.limit(run, rows)
        check(found[0]["first_failure"] == "" and found[0]["kept_up_to"] == 16,
              "fm: 16 voices are kept up with and the limit is not reached")
        run, rows, _ = results["audio"]
        steps = sorted({r["n"] for r in rows if r["win"] == "A"})
        check(steps == [29, 30, 31, 32, 33, 34] and sum(1 for r in rows if r["win"] == "A") == 12
              and {r["nb"] for r in rows if r["win"] == "A"} == {180000, 30000},
              "audio: steps 29 to 34, each held for 70 s in windows of 60 s and 10 s")
        check(all(r["act_max"] == 2 for r in rows if r["win"] == "A0") and
              all(r["act_min"] == r["n"] for r in rows if r["win"] == "A"),
              "audio: two tones first, then n sounding voices")
        check(run["header"]["headroom_ppm"] == 250000, "audio: the header reports the headroom of the engine build")

        # Damaged logs. Every kind of damage must be reported, and the
        # damaged line must not be used.
        log = results["fm"][2]
        text = Path(log).read_text().splitlines(keepends=True)
        clean_windows = len(results["fm"][1])

        def damaged_log(change, name):
            lines = list(text)
            change(lines)
            path = directory / f"damaged_{name}.log"
            path.write_text("".join(lines))
            runs, problems, bad = bench_parse.read_log(str(path))
            for run in runs:
                bench_parse.check_run(run, problems)
            return runs, problems, bad

        def index_of(lines, prefix, nth=0):
            return [i for i, l in enumerate(lines) if l.startswith(prefix)][nth]

        def change_digit(lines):
            i = index_of(lines, "SB1 W ")
            lines[i] = lines[i].replace("min=", "min=9", 1)
        runs, problems, bad = damaged_log(change_digit, "digit")
        check(bad == 1 and len(runs[0]["windows"]) == clean_windows - 1
              and any("W lines are missing (windows 0)" in p for p in problems),
              "damaged: a changed digit is a wrong checksum; the line is ignored and the gap is reported")

        def cut_short(lines):
            i = index_of(lines, "SB1 W ", 3)
            lines[i] = lines[i][:len(lines[i]) // 2] + "\n"
        runs, problems, bad = damaged_log(cut_short, "short")
        check(bad == 1 and any("W lines are missing (windows 3)" in p for p in problems),
              "damaged: a line that was cut short is rejected and its window reported as missing")

        def merge(lines):
            i = index_of(lines, "SB1 W ", 5)
            lines[i] = lines[i].rstrip("\r\n")[:-20] + lines[i + 1]
            del lines[i + 1]
        runs, problems, bad = damaged_log(merge, "merged")
        check(bad == 1 and any("windows 5" in p for p in problems) and any("window 5" in p and "missing" in p for p in problems),
              "damaged: two lines run together are rejected")

        def lose_w(lines):
            del lines[index_of(lines, "SB1 W ", 7)]
        runs, problems, bad = damaged_log(lose_w, "lost_w")
        check(bad == 0 and any("1 W lines are missing (windows 7)" in p for p in problems)
              and any("B line of window 7, whose W line is missing" in p for p in problems),
              "damaged: a lost W line is reported as a gap, with its orphaned B and X lines")

        def lose_b(lines):
            del lines[index_of(lines, "SB1 B ", 2)]
        runs, problems, bad = damaged_log(lose_b, "lost_b")
        check(any("window 2 has no histogram line" in p for p in problems), "damaged: a lost B line is reported")

        def lose_t(lines):
            del lines[index_of(lines, "SB1 T ", 4)]
        runs, problems, bad = damaged_log(lose_t, "lost_t")
        check(any("has a gap (values 64 to 79 are missing)" in p for p in problems)
              and any("is incomplete (240 of 256 values)" in p for p in problems),
              "damaged: a lost T line is reported as a hole in the trace, and the trace is not used")

        def lose_e(lines):
            del lines[index_of(lines, "SB1 E ", 1)]
        runs, problems, bad = damaged_log(lose_e, "lost_e")
        check(any("the E line is missing" in p for p in problems), "damaged: a lost E line is reported")

        def lose_h5(lines):
            del lines[index_of(lines, "SB1 H5 ")]
        runs, problems, bad = damaged_log(lose_h5, "lost_h5")
        check(any("header field budget is missing" in p for p in problems), "damaged: a lost header line is reported")

        def lose_d(lines):
            del lines[index_of(lines, "SB1 D ")]
        runs, problems, bad = damaged_log(lose_d, "lost_d")
        check(any("no D line" in p for p in problems), "damaged: a log that ends early is reported as incomplete")

        def right_checksum_wrong_content(lines):
            # A line whose checksum is right but which lacks a field: remove
            # " over=0" and put it back as text that has the same checksum
            # contribution but is no field (the same characters, reordered).
            i = index_of(lines, "SB1 W ", 9)
            assert " over=0 " in lines[i]
            lines[i] = lines[i].replace(" over=0 ", " revo=0 ", 1)
        runs, problems, bad = damaged_log(right_checksum_wrong_content, "malformed")
        check(bad == 0 and any("malformed (no over=)" in p for p in problems)
              and len(runs[0]["windows"]) == clean_windows - 1,
              "damaged: a line with the right checksum and a missing field is reported as malformed and ignored")

        def noise_between(lines):
            i = index_of(lines, "SB1 W ", 11)
            lines.insert(i, "E (5123) task_wdt: Task watchdog got triggered.\n")
            lines.insert(i, "\x00\xff garbage SB1 W w=999 nb=12 *ZZ\n")
        runs, problems, bad = damaged_log(noise_between, "noise")
        check(bad == 1 and len(runs[0]["windows"]) == clean_windows,
              "damaged: lines that are not from the bench are skipped; noise that looks like a bench line is rejected")

        # Tables.
        summary = bench_parse.summarize(results["fm"][1])
        table = bench_parse.latex_table(results["fm"][0], summary, "sweep", "S")
        check(table.count(r"\\") == 2 + 16 and r"\SI{" in table and r"\num{" in table, "LaTeX fragment: 16 lines with \\SI and \\num")
        check(all(s["reps"] == 2 for s in summary), "summary: every window combined over two repetitions")

        test_recorder(log, directory)

    print(f"{len(failures)} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
