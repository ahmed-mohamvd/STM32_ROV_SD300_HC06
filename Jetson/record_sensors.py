#!/usr/bin/env python3
"""Record the Black Pill raw IMU / depth stream on the Jetson.

Listen-only: the Jetson never sends anything to the STM32. Commands still go
from the laptop over Bluetooth (HC-06) exactly as before.

Firmware: build with `make -f Makefile.linux JETSON_LOG=1` (USART6 PA11 TX ->
Jetson pin 10 RX, 230400 8N1, plus GND).

Each start makes a new folder ~/rov_logs/<YYYYmmdd_HHMMSS>/ with:
  raw.log    every line exactly as received, prefixed with Jetson time
  imu.csv    RI lines  (heading/roll/pitch, raw accel/gyro/mag, calib)
  depth.csv  RD lines  (MS5837 raw D1/D2, pressure, temp, depth mm, errors)
  pid.csv    RP lines  (depth PID: setpoint, raw/filtered depth, P/I/D, output)
  commands.csv  RC lines (every command the STM32 received, and its status)
  motors.csv    RM lines (10 Hz: armed, estop, mode, hold, m1..m8 us, vertical)
Needs firmware olddepth-jlog2 or newer for the last two; with older firmware
they just stay empty. Lines of any other type only go to raw.log.

Test without hardware:  record_sensors.py --replay raw.log --out /tmp/test
Files are flushed + fsynced every 0.5 s, so a power cut (E-stop) loses at
most the last half second.
"""
import argparse
import csv
import datetime as dt
import os
import signal
import sys
import time

TYPES = {"RI": "imu", "RD": "depth", "RP": "pid", "RC": "commands",
         "RM": "motors"}
FIELDS = {
    "imu": ["t", "h", "r", "p", "ax", "ay", "az", "gx", "gy", "gz",
            "mx", "my", "mz", "c", "ok"],
    "depth": ["t", "n", "d1", "d2", "p", "tc", "z", "st", "ok", "e", "rc",
              "ue", "dr"],
    "pid": ["t", "sp", "z", "f", "v", "P", "I", "D", "u", "fl"],
    "commands": ["t", "cmd", "status"],
    "motors": ["t", "armed", "estop", "mode", "hold",
               "m1", "m2", "m3", "m4", "m5", "m6", "m7", "m8", "heave",
               "link"],
}
# Short names on the wire -> column names in the CSV.
RENAME = {
    "commands": {"st": "status"},
    "motors": {"arm": "armed", "es": "estop", "hv": "heave", "lk": "link"},
}


def parse_line(text):
    """'RM t=1 arm=0 ...' -> ('motors', {...}); None for any other line."""
    kind = TYPES.get(text[:2]) if text[2:3] == " " else None
    if kind is None:
        return None
    kv = dict(p.split("=", 1) for p in text.split()[1:] if "=" in p)
    for short, name in RENAME.get(kind, {}).items():
        if short in kv:
            kv[name] = kv.pop(short)
    if kind == "commands":
        kv["cmd"] = kv.get("cmd", "").replace("_", " ")
    return kind, kv


class ReplayPort:
    """Feeds a saved file through the normal recording loop (testing only)."""

    def __init__(self, path, on_end):
        with open(path, "rb") as f:
            lines = f.read().split(b"\n")
        # raw.log lines start with the Jetson time: drop it.
        self.data = b"\n".join(self._strip(x) for x in lines)
        self.on_end = on_end

    @staticmethod
    def _strip(line):
        head, sep, rest = line.partition(b" ")
        return rest if sep and head.replace(b".", b"").isdigit() else line

    def read(self, size):
        chunk, self.data = self.data[:size], self.data[size:]
        if not chunk:
            self.on_end()
        return chunk

    def close(self):
        pass


def open_port(args, on_end):
    if args.replay:
        return ReplayPort(args.replay, on_end)
    return serial.Serial(args.port, args.baud, timeout=0.2)


try:
    import serial
    SerialError = serial.SerialException
except ImportError:          # only --replay works without pyserial
    serial = None
    SerialError = OSError


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyTHS1")
    ap.add_argument("--baud", type=int, default=230400)
    ap.add_argument("--out", default=os.path.expanduser("~/rov_logs"))
    ap.add_argument("--replay", metavar="FILE",
                    help="test: read a saved raw.log instead of the UART")
    args = ap.parse_args()
    if serial is None and not args.replay:
        sys.exit("pyserial is missing: sudo apt install python3-serial")

    run_dir = os.path.join(args.out, dt.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(run_dir, exist_ok=True)

    raw_f = open(os.path.join(run_dir, "raw.log"), "w", buffering=1)
    files, writers = {}, {}
    for name, cols in FIELDS.items():
        f = open(os.path.join(run_dir, name + ".csv"), "w", newline="")
        w = csv.writer(f)
        w.writerow(["jetson_time"] + cols)
        files[name], writers[name] = f, w

    stop = {"now": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))

    print(f"recording {args.port} @ {args.baud} -> {run_dir}", flush=True)
    counts = {k: 0 for k in FIELDS}
    last_sync = last_print = time.monotonic()
    ser = None
    buf = b""

    while not stop["now"]:
        if ser is None:
            try:
                ser = open_port(args, lambda: stop.update(now=True))
            except SerialError as e:
                print(f"open failed ({e}), retrying", flush=True)
                time.sleep(1.0)
                continue
        try:
            buf += ser.read(4096)
        except SerialError as e:
            print(f"read error ({e}), reopening", flush=True)
            ser.close()
            ser = None
            continue

        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("ascii", "replace").strip()
            if not text:
                continue
            now = time.time()
            raw_f.write(f"{now:.3f} {text}\n")
            parsed = parse_line(text)
            if parsed is None:
                continue
            kind, kv = parsed
            writers[kind].writerow([f"{now:.3f}"] + [kv.get(c, "") for c in FIELDS[kind]])
            counts[kind] += 1

        t = time.monotonic()
        if t - last_sync >= 0.5:
            for f in list(files.values()) + [raw_f]:
                f.flush()
                os.fsync(f.fileno())
            last_sync = t
        if t - last_print >= 10.0:
            print("imu=%(imu)d depth=%(depth)d pid=%(pid)d commands=%(commands)d "
                  "motors=%(motors)d" % counts, flush=True)
            last_print = t

    for f in list(files.values()) + [raw_f]:
        f.flush()
        os.fsync(f.fileno())
        f.close()
    print("stopped:", counts, flush=True)


if __name__ == "__main__":
    sys.exit(main())
