#!/usr/bin/env python3
"""Runs the image staged in build/usbboot on the board and judges its output.

    tools/hwtest.py [--port /dev/ttyUSB0 | --log FILE] [--timeout 60] [--until REGEX]

Asks for a power cycle of the board, then collects
the UART output: from the serial port directly, or, while a terminal program
such as tio holds the port, from the log file it writes (`--log`). Stops at
a line matching `--until` (default: `SUMMARY:` or `DONE`) or at the timeout,
prints what the program wrote (the bootloader lines before it are dropped)
and exits with

    0  the end marker was seen, no FAIL line, no "N failed" with N > 0
    1  a FAIL line, or a summary with failures
    2  no end marker (timeout, hang, crash) or no output at all

`just hwtest <example>` stages the example and calls this.
"""

import argparse
import os
import re
import sys
import time

END_DEFAULT = r"^(SUMMARY:|DONE\b)"
START_MARKER = "Starting start4.elf"


def read_port(port, baud, deadline, end, on_line):
    from serial import Serial

    with Serial(port, baud, timeout=0.2) as ser:
        ser.reset_input_buffer()
        power_cycle()
        buf = b""
        while time.time() < deadline:
            buf += ser.read(4096)
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                if on_line(raw) and end.search(clean(raw)):
                    return True
    return False


def read_log(path, deadline, end, on_line):
    start = os.path.getsize(path) if os.path.exists(path) else 0
    power_cycle()
    pos, buf = start, b""
    while time.time() < deadline:
        time.sleep(0.2)
        with open(path, "rb") as f:
            f.seek(pos)
            data = f.read()
        pos += len(data)
        buf += data
        *lines, buf = buf.split(b"\n")
        for raw in lines:
            if on_line(raw) and end.search(clean(raw)):
                return True
    return False


def clean(raw):
    return raw.replace(b"\0", b"").decode("utf-8", "replace").rstrip("\r")


def power_cycle():
    print("hwtest: power-cycle the board now", file=sys.stderr, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    src = p.add_mutually_exclusive_group()
    src.add_argument("--port", default=os.environ.get("HWTEST_PORT", "/dev/ttyUSB0"), help="board UART (default %(default)s)")
    src.add_argument("--log", help="read a terminal program's log file instead of the port")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--timeout", type=float, default=60.0, help="seconds (default %(default)s)")
    p.add_argument("--until", default=END_DEFAULT, help="end marker regex (default %(default)r)")
    a = p.parse_args()

    end = re.compile(a.until)
    state = {"started": False, "lines": 0, "fails": 0, "summary_failed": 0}

    def on_line(raw):
        line = clean(raw)
        # Drop the bootloader output up to the firmware start.
        if not state["started"]:
            if START_MARKER in line:
                state["started"] = True
            return False
        for part in line.split("\r"):
            part = part.strip()
            if not part or part == "+":
                continue
            print(part, flush=True)
            state["lines"] += 1
            if part.startswith("FAIL"):
                state["fails"] += 1
            m = re.search(r"(\d+) failed", part)
            if part.startswith("SUMMARY") and m:
                state["summary_failed"] = int(m.group(1))
        return True

    deadline = time.time() + a.timeout
    try:
        if a.log:
            done = read_log(a.log, deadline, end, on_line)
        else:
            done = read_port(a.port, a.baud, deadline, end, on_line)
    except OSError as e:
        sys.exit(f"hwtest: {e}" + (" (held by tio? use --log)" if not a.log else ""))

    if not done:
        what = "no output after the firmware start" if state["lines"] == 0 else "no end marker"
        print(f"hwtest: {what} within {a.timeout:.0f} s", file=sys.stderr)
        sys.exit(2)
    if state["fails"] or state["summary_failed"]:
        print(f"hwtest: FAILED ({state['fails']} FAIL lines)", file=sys.stderr)
        sys.exit(1)
    print("hwtest: passed", file=sys.stderr)


if __name__ == "__main__":
    main()
