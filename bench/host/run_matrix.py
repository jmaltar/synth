#!/usr/bin/env python3
"""Runs the builds of the given groups on one board, one after the other.

    run_matrix.py <board> <group>[,<group>...] [--skip REGEX] [--no-audio] [--dry-run]

The builds are those of the manifest in the output directory of bench_build.py (BENCH_OUT, default
~/bench-builds); the results go to BENCH_RESULTS (default ~/bench-results), see run_one.py.
Writes one line per run to <results>/<board>/matrix_status.txt. A build with a finished run is skipped;
the partial log of an interrupted run is set aside and the build is run again. Stops if a flash fails.
With --skip the builds whose id matches the regular expression are left out.
With --no-audio the builds of the group audio run without a recording of the line output
(two boards can then be measured at the same time; each board has its own directory).
"""
import csv, os, re, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.expanduser(os.environ.get("BENCH_OUT", "~/bench-builds"))
RESULTS = os.path.expanduser(os.environ.get("BENCH_RESULTS", "~/bench-results"))
board, groups = sys.argv[1], sys.argv[2].split(",")
rows = [r for r in csv.DictReader(open(os.path.join(OUT, "manifest.csv")))
        if r["board"] == board and r["status"] == "ok" and r["group"] in groups]
unknown = [a for a in sys.argv[3:] if a not in ("--skip", "--dry-run", "--no-audio") and sys.argv[sys.argv.index(a) - 1] != "--skip"]
if unknown:
    sys.exit(f"unknown arguments: {unknown} (usage: run_matrix.py <board> <groups> [--skip REGEX] [--no-audio] [--dry-run])")
if "--skip" in sys.argv:
    skip = re.compile(sys.argv[sys.argv.index("--skip") + 1])
    rows = [r for r in rows if not skip.search(r["id"])]
rows.sort(key=lambda r: groups.index(r["group"]))
if "--dry-run" in sys.argv:
    todo = [r["id"] for r in rows if not os.path.exists(os.path.join(RESULTS, board, r["id"] + ".parse.txt"))]
    print(f"{len(rows)} builds selected, {len(todo)} without a finished run:", " ".join(todo))
    print(f"about {sum(float(r['run_s']) + 12 for r in rows if r['id'] in todo) / 60:.0f} min")
    sys.exit(0)
os.makedirs(os.path.join(RESULTS, board), exist_ok=True)
status = open(os.path.join(RESULTS, board, "matrix_status.txt"), "a", buffering=1)
for r in rows:
    log = os.path.join(RESULTS, board, r["id"] + ".log")
    if os.path.exists(log[:-4] + ".parse.txt"):
        continue                      # this build has a finished run
    if os.path.exists(log):           # a run that was interrupted: set its partial log aside
        os.makedirs(os.path.join(RESULTS, board, "discarded"), exist_ok=True)
        os.replace(log, os.path.join(RESULTS, board, "discarded", r["id"] + time.strftime("-interrupted-%H%M%S.log")))
    cmd = [sys.executable, os.path.join(HERE, "run_one.py"), board, r["id"]] + (["--audio"] if r["group"] == "audio" and "--no-audio" not in sys.argv else [])
    out = subprocess.run(cmd, capture_output=True, text=True)
    text = " | ".join((out.stdout + out.stderr).strip().splitlines())
    status.write(f"{time.strftime('%H:%M:%S')} {r['id']}: {text}\n")
    if "flash: Verified OK" not in text:
        status.write("stopped: flash failed\n"); sys.exit(1)
status.write("finished\n")
