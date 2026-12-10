#!/usr/bin/env python3
"""Reads logs of the bench firmware and writes tables.

Input: one or more log files, as recorded by bench_record.py (every line
preceded by two time stamps and tabs) or as the firmware sent them. A file
may contain several runs; a run starts with the header line H1.

Output, each only if its option is given:

  --csv FILE       one row per window: the configuration from the header, the
                   position in the scenario, and the statistics of the timed
                   call (cycles, microseconds, per cent of the block period)
  --summary FILE   the same windows of the repetitions of a scenario
                   combined: mean of the means, smallest minimum, largest
                   maximum, and the range of the means between repetitions
  --fit FILE       for every run: the line fitted to the steady-state mean
                   (scenario sweep, window S) against the number of voices,
                   i.e., the cost of the empty call and the cost per voice
  --latex FILE     a LaTeX table fragment per run (siunitx: \\num and \\SI)
  --traces DIR     the raw traces, one text file per trace
  --limit FILE     for every run and every scenario that raises the number of
                   voices (sweep, audio): the largest number of voices up to
                   which the output kept up in every window, and what failed
                   first above it

With --manifest FILE (the manifest.csv that bench_build.py wrote), the header
of every run is compared with the row of its build: the build must exist for
the board, and the hash of the engine sources must be the same.

A summary of what was read, and every inconsistency found, goes to the
standard output. The exit status is 1 if a line had a wrong checksum or was
malformed, lines are missing (a window number that was skipped, a window
without its histogram, a trace with a hole, a scenario whose E line counts
more windows than were read), a window was dropped by the firmware, or a
check failed.

"The output kept up" in a window means: over = 0 (no timed call longer than
the nominal block period), late = 0, miss = 0 and xrun = 0 (see
synth_bench.h), and slip = 0. slip is computed here: the time the window
took, in block periods of the board's own audio clock, minus its number of
blocks. On the STM32 boards the block period is constant in CPU cycles, so
a slip of one means that the callback was not called for one block. On the
ESP32-S3 the audio task runs up to one ring of DMA buffers ahead of the
output, so a slip counts only if it is larger than that ring.

Per cent of the block period is given twice: of the nominal period
(block length / 48000 Hz, in cycles of the nominal CPU clock: budget=), and
of the period the firmware measured between the starts of two blocks.

Python 3 with numpy.
"""

import argparse
import csv
import os
import shlex
import sys

import numpy as np

INTEGER_FIELDS_HEX_PREFIX = "0x"
FORMAT_VERSION = 2      # fmt= in the header line H1; format_version in synth_bench.h


def checksum_ok(line):
    body, star, digits = line.rpartition(" *")
    if not star or len(digits) != 2:
        return False
    value = 0
    for byte in body.encode("ascii", "replace"):
        value ^= byte
    try:
        return value == int(digits, 16)
    except ValueError:
        return False


# Fields that are names or hashes. They stay text even if they consist of
# digits only.
TEXT_FIELDS = {"id", "engine_sha", "bench_sha", "engine_git", "wrapper_git", "cc", "idf"}


def parse_fields(body):
    """key=value pairs of one line; values in double quotes may contain
    spaces. Numbers become int."""
    fields = {}
    for token in shlex.split(body):
        key, equals, value = token.partition("=")
        if not equals:
            continue
        if key in TEXT_FIELDS:
            fields[key] = value
        elif value.isdigit():
            fields[key] = int(value)
        elif value.startswith(INTEGER_FIELDS_HEX_PREFIX):
            try:
                fields[key] = int(value, 16)
            except ValueError:
                fields[key] = value
        else:
            fields[key] = value
    return fields


# What a line of each type must contain to be used; a line that passes the
# checksum and lacks one of them is reported and ignored.
REQUIRED = {
    "W": ("w", "scn", "rep", "step", "win", "n", "note", "act_min", "act_max", "b0", "nb", "min", "max", "max_blk",
          "sum", "sumsq", "over", "late", "xrun", "lag", "miss", "ovh", "per_min", "per_max", "per_sum", "pre",
          "pre_cyc", "cn", "csum", "cmax", "den", "nz", "ev", "ev_cyc"),
    "B": ("w", "hlo", "hw", "hu", "ho", "bins"),
    "X": ("w",),
    "T": ("w", "i", "of"),
    "O": ("b1", "nb", "min", "max", "sum", "act"),
    "E": ("scn", "rep", "windows", "blocks", "dropped"),
    "D": ("done", "windows", "dropped", "blocks"),
}
TEXT_IN_LINE = {"W": ("scn", "win"), "E": ("scn",)}
KINDS = set(REQUIRED) | {f"H{i}" for i in range(1, 8)}


def malformed(kind, fields):
    """None, or what is wrong with the fields of a line of the given type."""
    for key in REQUIRED.get(kind, ()):
        if key not in fields:
            return f"no {key}="
        if key not in TEXT_IN_LINE.get(kind, ()) and key != "bins" and not isinstance(fields[key], int):
            return f"{key}= is not a number"
    return None


def read_log(path):
    """Returns (runs, problems). A run is a dict with the keys header,
    windows, traces, ends, old, done."""
    runs, problems = [], []
    run = None
    bad = 0
    with open(path, errors="replace") as f:
        for number, raw in enumerate(f, 1):
            line = raw.rstrip("\r\n")
            start = line.find("SB1 ")
            if start < 0:
                continue
            line = line[start:]
            if not checksum_ok(line):
                bad += 1
                problems.append(f"{path}:{number}: wrong checksum, line ignored")
                continue
            body = line.rpartition(" *")[0]
            parts = body.split(" ", 2)
            kind = parts[1] if len(parts) > 1 else ""
            try:
                fields = parse_fields(parts[2] if len(parts) > 2 else "")
            except ValueError as error:     # shlex: a quote that is not closed
                problems.append(f"{path}:{number}: line of type {kind} cannot be read ({error}), ignored")
                continue
            if kind not in KINDS:
                problems.append(f"{path}:{number}: unknown line type '{kind}', ignored")
                continue
            wrong = malformed(kind, fields)
            if wrong:
                problems.append(f"{path}:{number}: line of type {kind} is malformed ({wrong}), ignored")
                continue

            if kind == "H1":
                run = {"file": path, "header": {}, "windows": {}, "order": [], "traces": {}, "trace_length": {},
                       "ends": [], "old": [], "done": None}
                runs.append(run)
            if run is None:
                problems.append(f"{path}:{number}: line before the header (H1), ignored")
                continue

            if kind.startswith("H"):
                run["header"].update(fields)
            elif kind == "W":
                if fields["w"] in run["windows"]:
                    problems.append(f"{path}:{number}: window {fields['w']} is reported twice; the first one is kept")
                    continue
                run["windows"][fields["w"]] = fields
                run["order"].append(fields["w"])
            elif kind in ("B", "X"):
                window = run["windows"].get(fields["w"])
                if window is None:
                    problems.append(f"{path}:{number}: {kind} line of window {fields['w']}, whose W line is missing")
                    continue
                try:
                    if kind == "B":
                        window["bins"] = [int(v) for v in str(fields["bins"]).split(",")]
                        window.update({k: fields[k] for k in ("hlo", "hw", "hu", "ho")})
                    elif "top" in fields:
                        window["top"] = [tuple(int(v) for v in item.split("@"))
                                         for item in str(fields["top"]).split(",")]
                except ValueError:
                    problems.append(f"{path}:{number}: {kind} line of window {fields['w']} is malformed, ignored")
            elif kind == "T":
                try:
                    values = [int(v) for v in str(fields.get("v", "")).split(",") if v != ""]
                except ValueError:
                    problems.append(f"{path}:{number}: T line of window {fields['w']} is malformed, ignored")
                    continue
                trace = run["traces"].setdefault(fields["w"], [])
                if fields["i"] != len(trace):
                    problems.append(f"{path}:{number}: trace of window {fields['w']} has a gap "
                                    f"(values {len(trace)} to {fields['i'] - 1} are missing)")
                    trace.extend([None] * max(0, fields["i"] - len(trace)))
                trace.extend(values)
                run["trace_length"][fields["w"]] = fields["of"]
            elif kind == "E":
                run["ends"].append(fields)
            elif kind == "O":
                run["old"].append(fields)
            elif kind == "D":
                run["done"] = fields
    return runs, problems, bad


def percentile_from_histogram(window, fraction):
    """Upper edge of the histogram bin in which the given fraction of the
    blocks is reached; nan if it lies outside the histogram."""
    if "bins" not in window:
        return float("nan")
    counts = np.array([window["hu"]] + window["bins"] + [window["ho"]], dtype=float)
    total = counts.sum()
    if total == 0:
        return float("nan")
    index = int(np.searchsorted(np.cumsum(counts), fraction * total))
    if index == 0 or index == len(counts) - 1:
        return float("nan")
    return float(window["hlo"] + index * window["hw"])


def reference_period(run):
    """The block period of the board's own audio clock in CPU cycles: the
    median of the mean period of the windows of at least 1000 blocks in
    which nothing was late. nan if there is no such window."""
    periods = [w["per_sum"] / (w["nb"] - 1) for w in run["windows"].values()
               if w["nb"] >= 1000 and w["over"] == 0 and w["late"] == 0 and w["miss"] == 0 and w["xrun"] == 0]
    return float(np.median(periods)) if periods else float("nan")


def slip_allowed(header):
    """Block periods by which the time of a window may differ from its
    number of blocks without anything being wrong."""
    if header.get("lag_unit") == "dma_buffers":
        # The audio task is between 0 and one ring of DMA buffers ahead.
        ring_frames = header.get("i2s_desc_num", 6) * header.get("i2s_frame_num", 240)
        return 0.5 + ring_frames / max(1, header.get("bl", 16))
    return 0.5


def kept_up(row):
    """Empty if the output kept up in the window; otherwise what did not."""
    reasons = [f"{key}={row[key]}" for key in ("over", "late", "miss", "xrun") if row[key]]
    if row["slip"] == row["slip"] and abs(row["slip"]) > row["slip_allowed"]:
        reasons.append(f"slip={row['slip']:.1f}")
    return " ".join(reasons)


def window_row(run, window):
    """The numbers of one window, derived from what the firmware sent."""
    header = run["header"]
    f_cpu = float(header.get("f_cpu", 0)) or float("nan")
    budget = float(header.get("budget", 0)) or float("nan")
    nb = window["nb"]
    mean = window["sum"] / nb if nb else float("nan")
    variance = window["sumsq"] / nb - mean * mean if nb else float("nan")
    period = window["per_sum"] / (nb - 1) if nb > 1 and window["per_sum"] else float("nan")
    reference = run.get("reference_period", float("nan"))
    slip = (window["per_sum"] - (nb - 1) * reference) / reference if nb > 1 else float("nan")
    clean_mean = window["csum"] / window["cn"] if window.get("cn") else float("nan")
    microseconds = 1e6 / f_cpu
    row = {
        "file": os.path.basename(run["file"]),
        "id": header.get("id", ""), "board": header.get("board", ""),
        "engine": header.get("engine", ""), "engine_sha": header.get("engine_sha", ""),
        "voice": header.get("voice", ""), "env": header.get("env", ""), "bl": header.get("bl", ""),
        "slots": header.get("slots", ""), "fx": header.get("fx", ""), "quiet": header.get("quiet", ""),
        "opt": header.get("opt", ""), "icache": header.get("icache", ""), "dcache": header.get("dcache", ""),
        "w": window["w"], "scn": window["scn"], "rep": window["rep"], "step": window["step"],
        "win": window["win"], "n": window["n"], "note": window["note"],
        "act_min": window["act_min"], "act_max": window["act_max"], "nb": nb,
        "min": window["min"], "mean": mean, "max": window["max"],
        "std": float(np.sqrt(max(variance, 0.0))),
        "p50": percentile_from_histogram(window, 0.5), "p99": percentile_from_histogram(window, 0.99),
        "max_blk": window["max_blk"],
        "over": window["over"], "late": window["late"], "xrun": window["xrun"],
        "lag": window["lag"], "lag_limit": header.get("lag_limit", ""), "miss": window["miss"],
        "slip": slip, "slip_allowed": slip_allowed(header), "ovh": window["ovh"],
        "pre": window["pre"], "pre_cyc": window["pre_cyc"], "clean_mean": clean_mean, "clean_max": window["cmax"],
        "den": window["den"], "nz": window["nz"], "ev": window["ev"], "ev_cyc": window["ev_cyc"],
        "budget": budget, "period_mean": period, "period_min": window["per_min"], "period_max": window["per_max"],
        "mean_us": mean * microseconds, "min_us": window["min"] * microseconds, "max_us": window["max"] * microseconds,
        "pct_mean": 100.0 * mean / budget, "pct_max": 100.0 * window["max"] / budget,
        "pct_mean_measured": 100.0 * mean / period,
    }
    row["not_kept_up"] = kept_up(row)
    return row


def check_run(run, problems):
    """Checks that do not need a second source: the lines of one window
    must agree with each other."""
    name = f"{os.path.basename(run['file'])} ({run['header'].get('id', '?')})"
    if run["done"] is None:
        problems.append(f"{name}: no D line; the run is incomplete")
    elif run["done"].get("dropped", 0):
        problems.append(f"{name}: the firmware dropped {run['done']['dropped']} windows (queue full)")
    for required in ("id", "board", "f_cpu", "budget", "bl", "engine_sha", "lag_limit", "late_limit", "scenarios"):
        if required not in run["header"]:
            problems.append(f"{name}: header field {required} is missing (a header line was lost)")
    if run["header"].get("fmt") != FORMAT_VERSION:
        problems.append(f"{name}: format version fmt={run['header'].get('fmt')}, this script reads {FORMAT_VERSION}")
    # Gaps. The firmware numbers the windows from 0 without holes. A number
    # that is not in the log was lost on the way, or the firmware dropped the
    # window itself because its queue was full (it counts these).
    numbers = sorted(run["windows"])
    last = run["done"]["windows"] if run["done"] is not None else (numbers[-1] + 1 if numbers else 0)
    missing = sorted(set(range(last)) - set(numbers))
    if missing:
        text = ", ".join(str(m) for m in missing[:10]) + (" ..." if len(missing) > 10 else "")
        dropped = run["done"].get("dropped", 0) if run["done"] is not None else 0
        problems.append(f"{name}: {len(missing)} W lines are missing (windows {text}); "
                        f"the firmware reports {dropped} dropped records")
    if run["order"] != sorted(run["order"]):
        problems.append(f"{name}: the windows are not in rising order")
    for w, length in run["trace_length"].items():
        if len(run["traces"][w]) != length or None in run["traces"][w]:
            problems.append(f"{name}: the trace of window {w} is incomplete "
                            f"({sum(v is not None for v in run['traces'][w])} of {length} values)")
            del run["traces"][w]
    if run["header"].get("lag_unit") == "dma_buffers" and "i2s_desc_num" not in run["header"]:
        problems.append(f"{name}: header field i2s_desc_num is missing")
    # On the two STM32 boards the header gives the size of the RAM, the end
    # of the static data and the deepest stack before main(). A stack that
    # reached the static data has overwritten them.
    header = run["header"]
    if all(isinstance(header.get(key), int) for key in ("ram", "static", "stack_boot")):
        room = header["ram"] - header["static"]
        deepest = max([header["stack_boot"]] + [end.get("stack_run", 0) for end in run["ends"]
                                                if isinstance(end.get("stack_run", 0), int)])
        if deepest + 16 >= room:
            problems.append(f"{name}: the stack ({deepest} bytes) reached the static data "
                            f"({room} bytes between them and the top of the RAM); the results are not valid")
    for w, window in run["windows"].items():
        if window["nb"] == 0:
            problems.append(f"{name}: window {w} is empty")
            continue
        mean = window["sum"] / window["nb"]
        if not window["min"] <= mean <= window["max"]:
            problems.append(f"{name}: window {w}: min <= mean <= max does not hold")
        if "bins" in window:
            total = sum(window["bins"]) + window["hu"] + window["ho"]
            if total != window["nb"]:
                problems.append(f"{name}: window {w}: the histogram holds {total} blocks, nb={window['nb']}")
        else:
            problems.append(f"{name}: window {w} has no histogram line")
        if "top" not in window:
            problems.append(f"{name}: window {w} has no X line")
        elif window["top"] and window["top"][0][0] != window["max"]:
            problems.append(f"{name}: window {w}: the largest value of X is not max")
        if (window["max"] > run["header"].get("budget", 0)) != (window["over"] > 0):
            problems.append(f"{name}: window {w}: over={window['over']} does not agree with max and budget")
        if window["cn"] + window["pre"] != window["nb"]:
            problems.append(f"{name}: window {w}: cn + pre != nb")
        if w in run["traces"]:
            trace = run["traces"][w]
            if len(trace) >= window["nb"]:
                part = trace[:window["nb"]]
                if min(part) != window["min"] or max(part) != window["max"] or sum(part) != window["sum"]:
                    problems.append(f"{name}: window {w}: the trace and the statistics disagree")
    windows_reported = sum(end["windows"] for end in run["ends"])
    if run["done"] is not None and windows_reported != len(run["windows"]) + run["done"].get("dropped", 0):
        problems.append(f"{name}: the E lines count {windows_reported} windows, {len(run['windows'])} were read "
                        f"(an E line or W lines are missing)")
    # Every repetition of every scenario ends with an E line.
    seen = [(end["scn"], end["rep"]) for end in run["ends"]]
    for scenario in {w["scn"] for w in run["windows"].values()}:
        reps = {w["rep"] for w in run["windows"].values() if w["scn"] == scenario}
        for r in sorted(reps):
            if (scenario, r) not in seen and run["done"] is not None:
                problems.append(f"{name}: scenario {scenario}, repetition {r}: the E line is missing")


def limit(run, rows):
    """For every scenario that raises the number of voices: the largest
    number of voices up to which the output kept up in every window of every
    repetition, and the first number above it with what failed there."""
    header = run["header"]
    results = []
    for scenario in ("sweep", "together", "audio"):
        by_n = {}
        for r in rows:
            # A window counts for the largest number of voices that sounded
            # in it (after a release that is more than the notes held).
            if r["scn"] == scenario:
                by_n.setdefault(max(r["n"], r["act_max"]), []).append(r)
        if not by_n:
            continue
        good, first_bad, why = None, None, ""
        for n in sorted(by_n):
            failed = [r for r in by_n[n] if r["not_kept_up"]]
            if failed:
                first_bad = n
                why = "; ".join(sorted({f"window {r['win']}: {r['not_kept_up']}" for r in failed}))
                break
            good = n
        # In the scenario audio every step starts with a window of the tones
        # alone (A0); it is checked like the others, but two voices are not
        # a number of voices that the step tried.
        tested = sorted(n for n in by_n if any(r["win"] != "A0" for r in by_n[n])) or sorted(by_n)
        at_good = by_n.get(good, [])
        results.append({
            "file": os.path.basename(run["file"]), "id": header.get("id", ""), "board": header.get("board", ""),
            "voice": header.get("voice", ""), "env": header.get("env", ""), "bl": header.get("bl", ""),
            "slots": header.get("slots", ""), "scn": scenario, "n_first": tested[0], "n_last": tested[-1],
            "kept_up_to": "" if good is None else good,
            "max_pct_there": max((r["pct_max"] for r in at_good), default=float("nan")),
            "lag_there": max((r["lag"] for r in at_good), default=""), "lag_limit": header.get("lag_limit", ""),
            "first_failure": "" if first_bad is None else first_bad, "what_failed": why,
            "limit_reached": "yes" if first_bad is not None else "no: every number of voices that was tried is kept up with",
        })
    return results


def check_manifest(run, manifest, problems):
    """Compares the header of a run with the row of its build in the manifest
    of bench_build.py: the firmware that ran must be the one that was built."""
    header = run["header"]
    name = f"{os.path.basename(run['file'])} ({header.get('id', '?')})"
    row = manifest.get((str(header.get("board")), str(header.get("id"))))
    if row is None:
        problems.append(f"{name}: no build {header.get('id')} for the board {header.get('board')} in the manifest")
        return
    if row.get("status") != "ok":
        problems.append(f"{name}: the manifest says that this build failed")
    if row.get("engine_sha") and row["engine_sha"] != str(header.get("engine_sha")):
        problems.append(f"{name}: engine_sha is {header.get('engine_sha')}, the manifest has {row['engine_sha']}")
    if row.get("fits") == "NO":
        problems.append(f"{name}: the manifest says that the RAM left for the stack is too small for this build")


def read_manifest(path):
    with open(path, newline="") as f:
        return {(row["board"], row["id"]): row for row in csv.DictReader(f)}


def summarize(rows):
    """Combines the same window of the repetitions of a scenario."""
    groups = {}
    for row in rows:
        key = (row["file"], row["id"], row["board"], row["scn"], row["step"], row["win"], row["n"], row["note"])
        groups.setdefault(key, []).append(row)
    summary = []
    for key, members in groups.items():
        means = np.array([m["mean"] for m in members])
        first = members[0]
        budget = first["budget"]
        summary.append({
            "file": key[0], "id": key[1], "board": key[2], "scn": key[3], "step": key[4], "win": key[5],
            "n": key[6], "note": key[7], "reps": len(members), "nb": int(np.sum([m["nb"] for m in members])),
            "act_min": min(m["act_min"] for m in members), "act_max": max(m["act_max"] for m in members),
            "min": int(np.min([m["min"] for m in members])), "mean": float(means.mean()),
            "max": int(np.max([m["max"] for m in members])),
            "mean_range": float(means.max() - means.min()),
            "std": float(np.sqrt(np.mean([m["std"] ** 2 for m in members]))),
            "over": int(np.sum([m["over"] for m in members])), "late": int(np.sum([m["late"] for m in members])),
            "xrun": int(np.sum([m["xrun"] for m in members])), "miss": int(np.sum([m["miss"] for m in members])),
            "lag": int(np.max([m["lag"] for m in members])), "ovh": int(np.max([m["ovh"] for m in members])),
            "not_kept_up": " | ".join(sorted({m["not_kept_up"] for m in members if m["not_kept_up"]})),
            "pre": int(np.sum([m["pre"] for m in members])),
            "den": int(np.sum([m["den"] for m in members])), "nz": int(np.sum([m["nz"] for m in members])),
            "mean_us": float(np.mean([m["mean_us"] for m in members])),
            "min_us": float(np.min([m["min_us"] for m in members])),
            "max_us": float(np.max([m["max_us"] for m in members])),
            "pct_mean": 100.0 * float(means.mean()) / budget,
            "pct_min": 100.0 * float(np.min([m["min"] for m in members])) / budget,
            "pct_max": 100.0 * float(np.max([m["max"] for m in members])) / budget,
            "pct_mean_measured": float(np.nanmean([m["pct_mean_measured"] for m in members])),
        })
    return summary


def fit(run, rows):
    """Least-squares line through the steady-state means of the sweep:
    mean = intercept + slope * voices."""
    points = [(r["n"], r["mean"]) for r in rows if r["scn"] == "sweep" and r["win"] == "S"
              and r["act_min"] == r["act_max"] == r["n"]]
    idle = [r["mean"] for r in rows if r["scn"] == "sweep" and r["win"] in ("I0", "I1")]
    if len(set(n for n, _ in points)) < 2:
        return None
    n = np.array([p[0] for p in points], dtype=float)
    mean = np.array([p[1] for p in points], dtype=float)
    slope, intercept = np.polyfit(n, mean, 1)
    residual = mean - (intercept + slope * n)
    header = run["header"]
    f_cpu, budget, block_length = float(header["f_cpu"]), float(header["budget"]), float(header["bl"])
    return {
        "file": os.path.basename(run["file"]), "id": header.get("id", ""), "board": header.get("board", ""),
        "engine": header.get("engine", ""), "voice": header.get("voice", ""), "env": header.get("env", ""),
        "bl": header.get("bl", ""), "points": len(points), "n_max": int(n.max()),
        "intercept": float(intercept), "slope": float(slope),
        "idle_mean": float(np.mean(idle)) if idle else float("nan"),
        "residual_max": float(np.abs(residual).max()),
        "slope_per_sample": float(slope / block_length),
        "slope_us": float(slope / f_cpu * 1e6), "slope_pct": float(100.0 * slope / budget),
        "intercept_us": float(intercept / f_cpu * 1e6), "intercept_pct": float(100.0 * intercept / budget),
        "voices_at_100_pct": float((budget - intercept) / slope) if slope > 0 else float("nan"),
    }


def latex_escape(text):
    return str(text).replace("_", r"\_").replace("%", r"\%").replace("&", r"\&").replace("#", r"\#")


def latex_table(run, summary, scenario, window):
    """A tabular fragment for one run: one line per number of voices."""
    header = run["header"]
    lines = [r for r in summary if r["scn"] == scenario and r["win"] == window
             and r["file"] == os.path.basename(run["file"]) and r["id"] == header.get("id", "")]
    if not lines:
        return ""
    lines.sort(key=lambda r: (r["note"], r["n"], r["step"]))
    out = []
    out.append(f"% {latex_escape(header.get('id', ''))} on {header.get('board', '')}: engine {header.get('engine', '')} "
               f"({header.get('engine_sha', '')}), {header.get('voice', '')}/{header.get('env', '')}, "
               f"block {header.get('bl', '')}, {header.get('slots', '')} slots, effects {header.get('fx', '')}, "
               f"flags {header.get('opt', '')}")
    out.append(f"% scenario {scenario}, window {window}, {lines[0]['reps']} repetitions; "
               f"nominal period \\SI{{{header.get('budget', 0)}}}{{cycles}} at "
               f"\\SI{{{float(header.get('f_cpu', 0)) / 1e6:g}}}{{\\mega\\hertz}}; source {os.path.basename(run['file'])}")
    out.append(r"\begin{tabular}{rrrrrrr}")
    out.append(r"\toprule")
    out.append(r"Voices & Mean & Min & Max & Mean & Mean & Max \\")
    out.append(r" & (cycles) & (cycles) & (cycles) & (time) & (of period) & (of period) \\")
    out.append(r"\midrule")
    for r in lines:
        out.append(f"{r['n']} & \\num{{{r['mean']:.0f}}} & \\num{{{r['min']}}} & \\num{{{r['max']}}} & "
                   f"\\SI{{{r['mean_us']:.1f}}}{{\\micro\\second}} & \\SI{{{r['pct_mean']:.1f}}}{{\\percent}} & "
                   f"\\SI{{{r['pct_max']:.1f}}}{{\\percent}} \\\\")
    out.append(r"\bottomrule")
    out.append(r"\end{tabular}")
    return "\n".join(out) + "\n"


def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        for row in rows:
            writer.writerow({k: (f"{v:.3f}" if isinstance(v, float) else v) for k, v in row.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="+", help="log files")
    parser.add_argument("--csv", help="write one row per window")
    parser.add_argument("--summary", help="write the windows combined over the repetitions")
    parser.add_argument("--fit", help="write the fitted cost per voice of every run")
    parser.add_argument("--latex", help="write LaTeX table fragments")
    parser.add_argument("--latex-scenario", default="sweep")
    parser.add_argument("--latex-window", default="S")
    parser.add_argument("--traces", help="directory for the raw traces")
    parser.add_argument("--limit", help="write the largest number of voices that was kept up with, per run")
    parser.add_argument("--manifest", help="manifest.csv of bench_build.py; every run is compared with its build")
    parser.add_argument("--quiet", action="store_true", help="print only the problems")
    args = parser.parse_args()
    manifest = read_manifest(args.manifest) if args.manifest else None

    all_rows, all_fits, all_runs, all_limits, problems, bad_total = [], [], [], [], [], 0
    for path in args.logs:
        try:
            runs, log_problems, bad = read_log(path)
        except OSError as error:
            problems.append(f"{path}: cannot be read ({error.strerror})")
            continue
        problems += log_problems
        bad_total += bad
        if not runs:
            problems.append(f"{path}: no run found (no H1 line)")
        for run in runs:
            check_run(run, problems)
            if manifest is not None:
                check_manifest(run, manifest, problems)
            run["reference_period"] = reference_period(run)
            rows = [window_row(run, run["windows"][w]) for w in run["order"]]
            run["rows"] = rows
            limits = limit(run, rows)
            all_limits += limits
            all_rows += rows
            all_runs.append(run)
            fitted = fit(run, rows)
            if fitted:
                all_fits.append(fitted)
            if not args.quiet:
                header = run["header"]
                print(f"{os.path.basename(path)}: id={header.get('id')} board={header.get('board')} "
                      f"engine={header.get('engine')} ({header.get('engine_sha')}) voice={header.get('voice')} "
                      f"env={header.get('env')} bl={header.get('bl')} slots={header.get('slots')} "
                      f"fx={header.get('fx')} quiet={header.get('quiet')} opt=\"{header.get('opt')}\": "
                      f"{len(rows)} windows, {len(run['traces'])} traces, {len(run['ends'])} scenario runs, "
                      f"{'done' if run['done'] else 'NOT done'}")
                if fitted:
                    print(f"    sweep, steady state: {fitted['intercept']:.0f} + {fitted['slope']:.0f} cycles per voice "
                          f"({fitted['slope_pct']:.2f} % of the nominal period per voice, "
                          f"largest residual {fitted['residual_max']:.0f} cycles)")
                for l in limits:
                    if l["first_failure"] == "":
                        print(f"    {l['scn']}: the output kept up for every number of voices tried "
                              f"({l['n_first']} to {l['n_last']}); the limit was not reached")
                    else:
                        print(f"    {l['scn']}: the output kept up with up to {l['kept_up_to']} voices "
                              f"(largest block {l['max_pct_there']:.1f} % of the nominal period); "
                              f"with {l['first_failure']}: {l['what_failed']}")

    summary = summarize(all_rows)
    if args.csv:
        write_csv(args.csv, all_rows)
    if args.summary:
        write_csv(args.summary, summary)
    if args.fit:
        write_csv(args.fit, all_fits)
    if args.limit:
        write_csv(args.limit, all_limits)
    if args.latex:
        with open(args.latex, "w") as f:
            for run in all_runs:
                f.write(latex_table(run, summary, args.latex_scenario, args.latex_window))
                f.write("\n")
    if args.traces:
        os.makedirs(args.traces, exist_ok=True)
        for run in all_runs:
            for w, trace in run["traces"].items():
                window = run["windows"].get(w, {})
                name = (f"{os.path.splitext(os.path.basename(run['file']))[0]}_{run['header'].get('id', 'x')}_"
                        f"w{w}_{window.get('scn', 'x')}_{window.get('win', 'x')}_n{window.get('n', 'x')}"
                        f"_rep{window.get('rep', 'x')}.txt")
                np.savetxt(os.path.join(args.traces, name), np.array(trace, dtype=np.int64), fmt="%d")

    for problem in problems:
        print("PROBLEM: " + problem)
    if not args.quiet:
        print(f"{len(all_runs)} runs, {len(all_rows)} windows, {bad_total} lines with a wrong checksum, "
              f"{len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
