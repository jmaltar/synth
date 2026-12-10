#!/usr/bin/env python3
"""Runs one build of the measurement firmware on a board and records its log.

    run_one.py <board> <build id> [--audio] [--tag TAG]

Starts the recorder of the UART, flashes the build with the command of the
manifest (the reset at its end starts the run), waits until the firmware
reports that it is done, and runs the parser on the log. With --audio the
line output is recorded from an audio interface for the duration of the run.
The ESP32-S3 has no debugger: it is flashed through the serial port of its
USB-to-UART bridge with the recorder closed, and the recorder then resets the
board (--reset-esp32), so that the run is recorded from its start.

Environment:
    BENCH_OUT           output directory of bench_build.py (default ~/bench-builds)
    BENCH_RESULTS       directory of the results (default ~/bench-results)
    BENCH_PORT          serial port of the bench UART (default: the one ST-Link, or
                        for the ESP32-S3 the one WCH bridge, in /dev/serial/by-id)
    BENCH_AUDIO_DEVICE  ALSA device of the audio interface (default hw:CARD=USB,DEV=0)

Logs: <results>/<board>/<id>[-TAG].log (never overwritten), next to them the
output of the parser, <id>.parse.txt, <id>.fit.csv and <id>.limit.csv.
Recordings: <results>/recordings/<board>/<id>[-TAG].wav.
"""
import argparse, csv, glob, os, shlex, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.expanduser(os.environ.get("BENCH_OUT", "~/bench-builds"))
RESULTS = os.path.expanduser(os.environ.get("BENCH_RESULTS", "~/bench-results"))
# The serial port is found by its id, since its ttyACM number changes: the UART of the ST-Link for the
# two STM32 boards, the USB-to-UART bridge of the board (WCH, vendor 1a86) for the ESP32-S3.
PORT_PATTERN = {"stm32f411": "/dev/serial/by-id/usb-STMicroelectronics_*", "stm32h723": "/dev/serial/by-id/usb-STMicroelectronics_*",
                "esp32-s3": "/dev/serial/by-id/usb-1a86_*"}

p = argparse.ArgumentParser()
p.add_argument("board"); p.add_argument("id"); p.add_argument("--audio", action="store_true")
p.add_argument("--tag", default=""); p.add_argument("--note", default="")
a = p.parse_args()

rows = [r for r in csv.DictReader(open(os.path.join(OUT, "manifest.csv"))) if r["board"] == a.board and r["id"] == a.id]
if len(rows) != 1 or rows[0]["status"] != "ok" or rows[0]["flags_check"] != "yes" or rows[0].get("fits") not in ("yes", ""):
    sys.exit(f"{a.board} {a.id}: not in the manifest as a build that may be flashed: {rows}")
row = rows[0]
run_s = float(row["run_s"])
name = a.id + (("-" + a.tag) if a.tag else "")
logdir = os.path.join(RESULTS, a.board); os.makedirs(logdir, exist_ok=True)
log = os.path.join(logdir, name + ".log")
if os.path.exists(log): sys.exit(f"{log} exists")
ESP = a.board == "esp32-s3"
PORT = os.environ.get("BENCH_PORT", "")
if not PORT:
    found = glob.glob(PORT_PATTERN[a.board])
    if len(found) != 1: sys.exit(f"{a.board}: expected one serial port {PORT_PATTERN[a.board]}, found {found}; set BENCH_PORT")
    PORT = found[0]
if ESP and "/dev/ttyUSB0" not in row["flash_command"]: sys.exit("esp32-s3: the flash command of the manifest names no port")

arec = None
if a.audio:
    recdir = os.path.join(RESULTS, "recordings", a.board); os.makedirs(recdir, exist_ok=True)
    wav = os.path.join(recdir, name + ".wav")
    if os.path.exists(wav): sys.exit(f"{wav} exists")
    arec = subprocess.Popen(["arecord", "-q", "-D", os.environ.get("BENCH_AUDIO_DEVICE", "hw:CARD=USB,DEV=0"), "-f", "S32_LE", "-r", "48000", "-c", "2",
                             "-d", str(int(2 * run_s + 160)), wav])   # ended earlier, 3 s after the recorder (below)
def recorder(extra):
    return subprocess.Popen([sys.executable, os.path.join(HERE, "bench_record.py"), PORT, log,
                             "--timeout", str(int(2 * run_s + 120)), "--note", a.note or f"{a.board} {name}, elf {row['elf_sha256'][:16]}"] + extra,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
def stop_audio():
    if arec: arec.terminate()
# Time limit of the recorder: twice the nominal duration, since a run above the limit of the board
# lasts longer than run_s (see below); the recorder ends by itself at the end mark of the firmware.
t0 = time.time()
if ESP:
    # Flash first (nothing else may have the port open), then start the recorder, which resets the board.
    env = "export PATH=~/.espressif/pyshim:$PATH; . ~/.espressif/esp-idf/export.sh >/dev/null 2>&1; "
    fl = subprocess.run(env + row["flash_command"].replace("/dev/ttyUSB0", PORT), shell=True, executable="/bin/bash",
                        capture_output=True, text=True)
    flash_out = fl.stdout + fl.stderr
    ok = fl.returncode == 0 and "Hash of data verified" in flash_out and "Hard resetting" in flash_out
    print(f"flash: {'Verified OK' if ok else 'FAILED'} ({time.time() - t0:.1f} s)")
    if not ok:
        print(flash_out[-1500:]); stop_audio(); sys.exit(1)
    rec = recorder(["--reset-esp32"])
else:
    # Stop the firmware that is on the board, so that it prints nothing more; the recorder then
    # discards the lines of the run before that the probe still holds (--drain).
    TARGET = {"stm32f411": "target/stm32f4x.cfg", "stm32h723": "target/stm32h7x.cfg"}[a.board]
    halt = subprocess.run(["openocd", "-f", "interface/stlink.cfg", "-f", TARGET, "-c", "init; halt; exit"], capture_output=True, text=True)
    if halt.returncode != 0:
        stop_audio(); sys.exit("could not halt the board: " + (halt.stdout + halt.stderr)[-600:])
    rec = recorder(["--drain", "0.7"])
    time.sleep(2.5)
    t0 = time.time()
    fl = subprocess.run(row["flash_command"], shell=True, capture_output=True, text=True)
    flash_out = fl.stdout + fl.stderr
    ok = "Verified OK" in flash_out
    print(f"flash: {'Verified OK' if ok else 'FAILED'} ({time.time() - t0:.1f} s)")
    if not ok:
        print(flash_out[-1500:]); rec.terminate(); stop_audio()
        sys.exit(1)
out = rec.communicate()[0]
lines = out.strip().splitlines()
print("recorder:", lines[-1] if lines else "(no output)")
if arec:
    # The schedule of the firmware is counted in blocks. Above the limit of a board the blocks come
    # more slowly, so a run lasts longer than run_s (STM32F411, V1U-fm-16: 295 s instead of 212 s).
    # The recording is therefore not limited to run_s; it is ended here (arecord completes the file).
    time.sleep(3); arec.send_signal(2); arec.wait(); print("recording:", wav)
ps = subprocess.run([sys.executable, os.path.join(HERE, "bench_parse.py"), log, "--manifest", os.path.join(OUT, "manifest.csv"),
                     "--fit", os.path.join(logdir, name + ".fit.csv"), "--limit", os.path.join(logdir, name + ".limit.csv")],
                    capture_output=True, text=True)
open(os.path.join(logdir, name + ".parse.txt"), "w").write(ps.stdout + ps.stderr)
tail = (ps.stdout + ps.stderr).strip().splitlines()
print("parser:", tail[-1] if tail else "(no output)")
