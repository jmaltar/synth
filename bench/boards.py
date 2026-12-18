#!/usr/bin/env python3
"""The measurements on the boards as tables, read from the results of the bench.

    boards.py [<directory of the results>]       (default: results/ next to this file)

For every board directory (stm32h723, stm32f411, esp32-s3) the script reads, per
run, the three files the parser of the bench wrote next to the log:
<id>.parse.txt (its last line counts the problems), <id>.fit.csv (cost of a block
as a line through the numbers of voices of the sweep: fixed part and cycles per
voice) and <id>.limit.csv (largest number of voices the output kept up with).
It prints them as tables. For the two builds with two voice types
(EXT-A-fmks-li, EXT-A-fmks-ramp) it also reads the windows of the scenario
typechange from the log itself: six slots filled with one voice type and
released, then one slot or all six taken by notes of the other type (or of the
same type, as the control), 50 times each. For the ten-minute runs at the
limit (AUDIO-*-long<n>) it prints the held windows and what audio_check.py
found in the recording (<id>.steady.audio.txt). For the builds with effects
(EXT-B-*, six slots) it reads the windows of the scenario tail and the RAM that
the firmware reports. It measures nothing itself: the
numbers are those of the logs recorded from the boards. A log is read as
<id>.log or, if that file does not exist, as <id>.log.xz.
"""
import csv, glob, lzma, os, re, sys

root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")

def log_exists(log):
    return os.path.exists(log) or os.path.exists(log + ".xz")

def open_log(log):
    if os.path.exists(log):
        return open(log, errors="replace")
    return lzma.open(log + ".xz", "rt", errors="replace")

for board in ("stm32h723", "stm32f411", "esp32-s3"):
    d = os.path.join(root, board)
    parsed = sorted(glob.glob(os.path.join(d, "*.parse.txt")))
    if not parsed:
        print(f"{board}: no finished run"); continue
    bad = []
    for p in parsed:
        last = (open(p, errors="replace").read().strip().splitlines() or [""])[-1]
        m = re.search(r"(\d+) problems", last)
        if not m or m.group(1) != "0":
            bad.append(f"{os.path.basename(p)[:-10]} ({last.split(', ')[-1] if m else 'no summary line'})")
    print(f"{board}: {len(parsed)} finished runs, {len(parsed) - len(bad)} with 0 problems by the parser"
          + (": not " + ", ".join(bad) if bad else ""))
    fits = []
    for f in sorted(glob.glob(os.path.join(d, "*.fit.csv"))):
        fits += list(csv.DictReader(open(f)))
    if fits:
        print(f"  {'build':30s} {'engine':6s} {'voice':6s} {'env':4s} {'block':>5s} {'fixed':>8s} {'per voice':>9s} {'us':>7s} {'% period':>8s} {'voices at 100 %':>15s}")
        for r in fits:
            print(f"  {r['id']:30s} {r['engine']:6s} {r['voice']:6s} {r['env']:4s} {r['bl']:>5s} {float(r['intercept']):8.0f} {float(r['slope']):9.0f} "
                  f"{float(r['slope_us']):7.3f} {float(r['slope_pct']):8.3f} {float(r['voices_at_100_pct']):15.1f}")
        # The same numbers as differences: the two envelopes, a virtual call, the submitted engine.
        cost = {r["id"]: float(r["slope"]) for r in fits}
        diff = lambda a, b: f"{100 * (cost[a] / cost[b] - 1):+.1f} %" if a in cost and b in cost else "n/a"
        print("  cycles per voice, compared:")
        for bl in ("16", "64"):
            print(f"    block of {bl}: ramp against table envelope {diff(f'CORE-fm-ramp-{bl}', f'CORE-fm-li-{bl}')} (FM voice), "
                  f"{diff(f'CORE-simple-ramp-{bl}', f'CORE-simple-li-{bl}')} (simple voice); "
                  f"FM voice through one virtual call per block against the same voice without it {diff(f'CORE-fmvirt-li-{bl}', f'CORE-fm-li-{bl}')}; "
                  f"present engine against the submitted one with the same flags {diff(f'CORE-fm-li-{bl}', f'V1U-fm-{bl}')} (FM voice, table envelope)")
        pct = {r["id"]: float(r["slope_pct"]) for r in fits}
        if "CORE-fm-li-16" in pct and "CORE-fm-li-64" in pct:
            print(f"    FM voice, table envelope, time per sample with blocks of 64 against blocks of 16: {100 * (pct['CORE-fm-li-64'] / pct['CORE-fm-li-16'] - 1):+.1f} %")
        for a, b, what in (("OPT-double-fm-li-16", "CORE-fm-li-16", "double against float"), ("CACHE-off-fm-li-16", "CORE-fm-li-16", "both caches off against on"),
                           ("CACHE-ionly-fm-li-16", "CORE-fm-li-16", "instruction cache only against both"), ("CACHE-donly-fm-li-16", "CORE-fm-li-16", "data cache only against both")):
            if a in cost and b in cost:
                print(f"    FM voice, table envelope, {what}: {cost[a]:.0f} against {cost[b]:.0f} cycles per voice ({cost[a] / cost[b]:.2f} times)")
        if all(k in cost for k in ("EXT-A-fmks-li", "EXT-A-fm-li", "EXT-A-fmks-ramp", "EXT-A-fm-ramp")):
            print(f"    FM voice in a Synth of two voice types (FM voice and plucked string) against the same voice in a Synth of one, six slots: "
                  f"{diff('EXT-A-fmks-li', 'EXT-A-fm-li')} (table envelope), {diff('EXT-A-fmks-ramp', 'EXT-A-fm-ramp')} (ramp)")
        six = [r for r in fits if r["id"] == "EXT-A-fm-li"]
        if six:
            held6 = float(six[0]["intercept"]) + 6 * float(six[0]["slope"])
            print(f"    six held FM voices, table envelope, six slots (line of EXT-A-fm-li): {held6:.0f} cycles, {held6 / (float(six[0]['slope']) / float(six[0]['slope_pct'])):.1f} % of the period")
    limits = []
    for f in sorted(glob.glob(os.path.join(d, "*.limit.csv"))):
        limits += [r for r in csv.DictReader(open(f)) if r["limit_reached"] == "yes"]
    if limits:
        print(f"  largest number of voices the output kept up with (runs that went beyond it):")
        print(f"  {'build':30s} {'scenario':9s} {'slots':>5s} {'kept up to':>10s} {'largest block there':>19s}  fails with")
        for r in limits:
            print(f"  {r['id']:30s} {r['scn']:9s} {r['slots']:>5s} {r['kept_up_to']:>10s} {float(r['max_pct_there']):17.1f} %  {r['first_failure']} ({r['what_failed']})")

    # Where the time of a block varies: the window in which one note is added (T) against the window in
    # which the same notes are held (S), per number of voices, and the 30 minutes of the long run.
    def windows(build, scn):
        log, budget, w = os.path.join(d, f"{build}.log"), None, []
        if not log_exists(log):
            return None, []
        for line in open_log(log):
            if "SB1 H5 " in line:
                budget = int(re.search(r"budget=(\d+)", line).group(1))
            elif "SB1 W " in line and f"scn={scn} " in line:
                w.append({k: (v if k == "win" else int(v)) for k, v in re.findall(r"(\w+)=(\S+)", line) if k == "win" or v.lstrip("-").isdigit()})
        return budget, w
    spread = []
    for env in ("li", "ramp"):
        budget, w = windows(f"CORE-fm-{env}-16", "sweep")
        fit = [r for r in fits if r["id"] == f"CORE-fm-{env}-16"]
        if not w or not fit:
            continue
        per_voice = float(fit[0]["slope"])
        held = {}
        for x in w:
            if x["win"] == "S" and not x["over"] and not x["miss"]:
                held.setdefault(x["n"], []).append(x)
        ok = sorted(n for n in held if n >= 1)
        mean = {n: sum(x["sum"] for x in held[n]) / sum(x["nb"] for x in held[n]) for n in ok}
        width = max((max(x["max"] for x in held[n]) - min(x["min"] for x in held[n])) / mean[n] for n in ok)
        added = [max(x["max"] for x in w if x["win"] == "T" and x["n"] == n) - mean[n] for n in ok]
        spread.append(f"    {'table' if env == 'li' else 'ramp '} envelope, {ok[0]} to {ok[-1]} held FM voices: largest minus smallest block of a held window at most {100 * width:.1f} % of its mean; "
                      + ("the windows in which a note is added are not evaluated on this board (in these builds the bench prints during them, and a block takes longer while the other core is busy)"
                         if board == "esp32-s3" else
                         f"largest block of the window in which the note is added minus the mean of the held window: {min(added):.0f} to {max(added):.0f} cycles "
                         f"(mean {sum(added) / len(added):.0f}, i.e., {100 * sum(added) / len(added) / per_voice:.0f} % of the cycles per voice)"))
    if spread:
        print("  where the time of a block varies (block of 16, notes added one at a time):")
        print("\n".join(spread))
    budget, w = windows("OPT-long-fm-li-16", "long")
    w = [x for x in w if x["win"] == "L"]
    if w:
        nb, total = sum(x["nb"] for x in w), sum(x["sum"] for x in w)
        print(f"  long run, {w[0]['n']} held FM voices, table envelope: {nb} blocks ({nb * 16 / 48000 / 60:.0f} min), smallest {min(x['min'] for x in w)}, mean {total / nb:.0f}, largest {max(x['max'] for x in w)} cycles "
              f"({100 * total / nb / budget:.1f} % and {100 * max(x['max'] for x in w) / budget:.1f} % of the period); blocks over the period {sum(x['over'] for x in w)}, missed {sum(x['miss'] for x in w)}, underruns {sum(x['xrun'] for x in w)}")

    # Ten-minute runs at the limit (builds AUDIO-*-long<n>): the windows in which the n voices are held (A),
    # and what audio_check.py found in the recording of the line output (<id>.steady.audio.txt, if recorded).
    longs = sorted(glob.glob(os.path.join(d, "AUDIO-*-long*.parse.txt")))
    if longs:
        print("  ten-minute runs at the limit (voices held; recording of the line output read from 2 s after the start of the voices):")
        print(f"  {'build':28s} {'voices':>6s} {'min':>4s} {'largest block':>14s} {'over':>6s} {'late':>5s} {'miss':>6s} {'xrun':>5s}  recording")
    for p in longs:
        build = os.path.basename(p)[:-10]
        budget, w = windows(build, "audio")
        w = [x for x in w if x["win"] == "A"]
        if not w: continue
        rec = os.path.join(d, build + ".steady.audio.txt")
        heard = "not recorded"
        if os.path.exists(rec):
            rows = [l.split() for l in open(rec) if re.match(r"\s+\d+\s+\d+\s+[\d.]+\s+[\d.]+\s", l)]
            heard = "; ".join(f"{float(r[3]):.1f} s, {r[-3]} glitches" for r in rows) or "no stretch found"
        print(f"  {build:28s} {w[0]['n']:6d} {sum(x['nb'] for x in w) * 16 / 48000 / 60:4.0f} {100 * max(x['max'] for x in w) / budget:12.1f} % "
              f"{sum(x['over'] for x in w):6d} {sum(x['late'] for x in w):5d} {sum(x['miss'] for x in w):6d} {sum(x['xrun'] for x in w):5d}  {heard}")

    # A slot changes its voice type (A = FM voice, B = plucked string; 1 = one slot, N = all six).
    rows = []
    for env in ("li", "ramp"):
        log = os.path.join(d, f"EXT-A-fmks-{env}.log")
        if not log_exists(log):
            continue
        budget, w = None, {}
        for line in open_log(log):
            if "SB1 H5 " in line:
                budget = int(re.search(r"budget=(\d+)", line).group(1))
            elif "SB1 W " in line and "scn=typechange" in line:
                f = dict(re.findall(r"(\w+)=(\S*)", line))
                w.setdefault(f["win"], []).append([int(f[k]) for k in ("max", "over", "miss", "xrun")])
        if budget and len(w) == 8:
            rows.append((env, budget, w))
    if rows:
        print("  block in which slots change their voice type (6 slots; largest block of the window, mean and range over the repetitions):")
        print(f"  {'envelope':8s} {'case':28s} {'reps':>4s} {'cycles':>8s} {'range':>15s} {'% period':>8s} {'over':>5s} {'miss':>5s} {'xrun':>5s}")
        names = {"AA1": "1 slot, FM to FM", "AB1": "1 slot, FM to string", "AAN": "6 slots, FM to FM", "ABN": "6 slots, FM to string",
                 "BB1": "1 slot, string to string", "BA1": "1 slot, string to FM", "BBN": "6 slots, string to string", "BAN": "6 slots, string to FM"}
        for env, budget, w in rows:
            mean = {k: sum(x[0] for x in v) / len(v) for k, v in w.items()}
            for k in names:
                v = w[k]
                print(f"  {env:8s} {names[k]:28s} {len(v):4d} {mean[k]:8.0f} {min(x[0] for x in v):7d}-{max(x[0] for x in v):<7d} {100 * mean[k] / budget:8.1f} "
                      f"{sum(x[1] for x in v):5d} {sum(x[2] for x in v):5d} {sum(x[3] for x in v):5d}")
            print(f"  {env:8s} one slot changes from FM to string: {100 * (mean['AB1'] - mean['AA1']) / budget:.1f} % of the period more than FM to FM; "
                  f"from string to FM: {100 * (mean['BA1'] - mean['BB1']) / budget:.1f} % more than string to string")

    # Effects: fixed part of a block against the build without effects, with and without the
    # replacement of small values (NQ), and a tail of ordinary against one of denormal numbers.
    def fixed(build):
        f = os.path.join(d, build + ".fit.csv")
        return float(next(csv.DictReader(open(f)))["intercept"]) if os.path.exists(f) else None
    def tail(build):
        log, w, head = os.path.join(d, build + ".log"), {}, {}
        if not log_exists(log):
            return None, None
        for line in open_log(log):
            if "SB1 H5 " in line or "SB1 H6 " in line:
                head.update(re.findall(r"(\w+)=(\S*)", line))
            elif "SB1 E " in line:
                m = re.search(r"stack_run=(\d+)", line)
                if m: head["stack_run"] = max(int(m.group(1)), head.get("stack_run", 0))
            elif "SB1 W " in line and "scn=tail" in line:
                f = dict(re.findall(r"(\w+)=(\S*)", line))
                w.setdefault(f["win"], []).append((int(f["sum"]) / int(f["nb"]), int(f["den"]), int(f["nz"]), int(f["nb"])))
        return w, head
    base = fixed("EXT-A-fm-li")
    if base is not None and fixed("EXT-B-both-li") is not None:
        budget = int(tail("EXT-B-both-li")[1]["budget"])
        print("  effects (6 slots, FM voice, table envelope; cycles per block added to the fixed part, and % of the period):")
        print(f"  {'effect':8s} {'as built':>9s} {'%':>6s} {'without the replacement':>24s} {'%':>6s} {'the replacement costs':>22s} {'%':>6s}")
        for fx in ("delay", "reverb", "both"):
            a, nq = fixed(f"EXT-B-{fx}-li"), fixed(f"EXT-B-NQ-{fx}-li")
            print(f"  {fx:8s} {a - base:9.0f} {100 * (a - base) / budget:6.2f} {nq - base:24.0f} {100 * (nq - base) / budget:6.2f} {a - nq:22.0f} {100 * (a - nq) / budget:6.2f}")
        for build, label in (("EXT-B-both-li", "as built"), ("EXT-B-NQ-both-li", "without the replacement")):
            w, head = tail(build)
            if not w: continue
            mean = lambda names: sum(x[0] for n in names for x in w[n]) / sum(len(w[n]) for n in names)
            den = lambda names: sum(x[1] for n in names for x in w[n]) / sum(x[3] * 16 for n in names for x in w[n])
            print(f"  both effects, {label}: block of the tail 5 to 15 s after the chord {mean(['N', 'D1']):.0f} cycles ({100 * den(['N', 'D1']):.0f} % of its samples denormal), "
                  f"30 to 40 s after it {mean(['D5', 'D6']):.0f} cycles ({100 * den(['D5', 'D6']):.0f} % denormal)")
        w, head = tail("EXT-B-both-li")
        if board == "stm32f411" and "ram" in head:   # the board on which the two effects nearly fill the RAM
            print(f"  RAM of the measurement firmware with both effects: {head['static']} of {head['ram']} bytes static, "
                  f"{int(head['ram']) - int(head['static'])} left for the stack, of which {head['stack_run']} were used")
