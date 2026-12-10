#!/usr/bin/env python3
"""Records what a board sends on its serial port to a log file.

Every received line is written as

    <UTC time, ISO 8601>\\t<seconds since the start of the recording>\\t<line>

The lines of the bench firmware start with "SB1 " and end with a checksum;
this script checks the checksum of each and counts the lines, so that a bad
connection is noticed while the board is still on the bench. Lines that are
not from the bench (boot messages) are recorded as well.

The recording ends when the firmware has reported that it is done (a line
"SB1 D") and the port has then been silent for a second, after --timeout
seconds, or with Ctrl-C. The second of silence is needed because the firmware
can print its D line before the last records of the queue: poll() looks at
the queue first and at the end flag second, and the audio interrupt can fill
both in between. These records then follow the D line at once.

Start the recording first and reset the board afterwards, so that the header
(the lines H1 to H7) is in the log. With --reset-esp32 the script resets an
ESP32 development board itself, through the RTS line of its USB-to-UART chip.

Examples:
    bench_record.py /dev/ttyACM0 logs/stm32f411/CORE-fm-li-16.log
    bench_record.py /dev/ttyUSB0 logs/esp32-s3/CORE-fm-li-16.log --reset-esp32

Python 3 standard library only (termios; Linux and macOS).
"""

import argparse
import datetime
import fcntl
import os
import select
import struct
import sys
import termios
import time

BAUD_RATES = {9600: termios.B9600, 57600: termios.B57600, 115200: termios.B115200,
              230400: termios.B230400, 460800: termios.B460800, 921600: termios.B921600}


def open_port(path, baud):
    """Opens a serial port: 8 data bits, no parity, one stop bit, raw."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attributes = termios.tcgetattr(fd)
    attributes[0] = 0                                               # input: no translation
    attributes[1] = 0                                               # output: no translation
    attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL    # no modem control, no hang-up on close
    attributes[3] = 0                                               # no echo, no line editing
    attributes[4] = BAUD_RATES[baud]
    attributes[5] = BAUD_RATES[baud]
    attributes[6][termios.VMIN] = 0
    attributes[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attributes)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def set_modem_lines(fd, dtr, rts):
    for bit, on in ((termios.TIOCM_DTR, dtr), (termios.TIOCM_RTS, rts)):
        try:
            fcntl.ioctl(fd, termios.TIOCMBIS if on else termios.TIOCMBIC, struct.pack("I", bit))
        except OSError:
            pass    # a port without modem lines, e.g. a pseudo-terminal


def reset_esp32(fd):
    """Resets an ESP32 development board into its program: on these boards
    RTS pulls the reset pin low and DTR selects the boot loader, so DTR is
    released and RTS is pulsed."""
    set_modem_lines(fd, dtr=False, rts=True)
    time.sleep(0.1)
    set_modem_lines(fd, dtr=False, rts=False)


def checksum_ok(line):
    """True if a bench line ends with the right checksum: " *hh", where hh is
    the exclusive-or of all the characters before the space and the star."""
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


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", help="serial port, e.g. /dev/ttyACM0")
    parser.add_argument("log", help="log file to write; an existing file is not overwritten")
    parser.add_argument("--baud", type=int, default=115200, choices=sorted(BAUD_RATES))
    parser.add_argument("--timeout", type=float, default=0, help="stop after this many seconds (0: no limit)")
    parser.add_argument("--keep-going", action="store_true", help="do not stop when the firmware reports it is done")
    parser.add_argument("--drain", type=float, default=0.0, metavar="SECONDS",
                        help="before the log starts, discard what the port delivers until it has been quiet "
                             "for this long (a USB probe may still hold lines of the run before)")
    parser.add_argument("--reset-esp32", action="store_true", help="reset an ESP32 development board at the start")
    parser.add_argument("--note", default="", help="a remark that is written to the first line of the log")
    args = parser.parse_args()

    if os.path.exists(args.log):
        sys.exit(f"{args.log} exists; raw logs are not overwritten")
    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)

    fd = open_port(args.port, args.baud)
    if args.reset_esp32:
        reset_esp32(fd)
    else:
        set_modem_lines(fd, dtr=False, rts=False)

    drained = 0
    if args.drain > 0:
        limit = time.monotonic() + 10 * args.drain + 5
        while time.monotonic() < limit:
            readable, _, _ = select.select([fd], [], [], args.drain)
            if not readable:
                break
            drained += len(os.read(fd, 4096))

    started = time.monotonic()
    counts = {"lines": 0, "bench": 0, "bad": 0, "windows": 0, "ends": 0}
    header_seen = False
    done = False
    pending = b""

    def now():
        return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds")

    with open(args.log, "w", buffering=1) as log:
        log.write(f"{now()}\t0.000\t# bench_record.py port={args.port} baud={args.baud} note={args.note} drained={drained}\n")
        try:
            done_at = last_data = 0.0
            while True:
                elapsed = time.monotonic() - started
                if done and (time.monotonic() - last_data >= 1.0 or time.monotonic() - done_at >= 5.0):
                    break
                if args.timeout and elapsed > args.timeout:
                    print("timeout", file=sys.stderr)
                    break
                readable, _, _ = select.select([fd], [], [], 0.5)
                if not readable:
                    continue
                data = os.read(fd, 4096)
                if not data:
                    continue
                pending += data
                last_data = time.monotonic()
                while b"\n" in pending:
                    raw, pending = pending.split(b"\n", 1)
                    line = raw.decode("ascii", "replace").rstrip("\r")
                    log.write(f"{now()}\t{time.monotonic() - started:.3f}\t{line}\n")
                    counts["lines"] += 1
                    if not line.startswith("SB1 "):
                        continue
                    counts["bench"] += 1
                    if not checksum_ok(line):
                        counts["bad"] += 1
                        print(f"bad checksum: {line[:60]}", file=sys.stderr)
                        continue
                    kind = line.split(" ", 2)[1]
                    if kind == "H1":
                        header_seen = True
                        print(line, file=sys.stderr)
                    elif kind in ("H5", "H6"):
                        print(line, file=sys.stderr)
                    elif kind == "W":
                        counts["windows"] += 1
                    elif kind == "E":
                        counts["ends"] += 1
                        print(f"[{time.monotonic() - started:7.1f} s] {line}", file=sys.stderr)
                    elif kind == "D" and header_seen and not args.keep_going:
                        if not done:
                            print(line, file=sys.stderr)
                            done_at = time.monotonic()
                        done = True
        except KeyboardInterrupt:
            print("interrupted", file=sys.stderr)
        finally:
            os.close(fd)

    print(f"{args.log}: {counts['lines']} lines, {counts['bench']} from the bench, {counts['windows']} windows, "
          f"{counts['ends']} scenario runs, {counts['bad']} bad checksums", file=sys.stderr)
    if not header_seen:
        print("WARNING: no header (H1) was received; start the recording before the board is reset", file=sys.stderr)
    return 0 if done and header_seen and counts["bad"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
