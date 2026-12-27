#!/usr/bin/env python3
"""ROV bench bridge: the one program that owns the Jetson <-> STM32 UART.

Jetson 40-pin header pin 8 (UART1 TX) -> Black Pill PA10 (USART1 RX)
Jetson 40-pin header pin 10 (UART1 RX) <- Black Pill PA9 (USART1 TX)
Jetson pin 6 (GND) <-> Black Pill GND.   Device: /dev/ttyTHS1, 230400 8E1.

What it does
  * keeps the STM32 command link alive (binary command frame every 100 ms,
    same protocol as Tools/hc06_rov_console.py) - starts in EMERGENCY STOP
  * records EVERYTHING into ~/rov_logs/<session>/ as CSV:
      telemetry.csv   binary telemetry frames (10 Hz)
      depth_raw.csv   RD: every MS5837 read (raw D1/D2, Pa, mm, I2C errors)
      imu_raw.csv     RI: every BNO055 read (heading/roll/pitch, raw acc/gyr/mag)
      depth_pid.csv   RP: every depth-PID update (raw/filtered depth, P I D, u)
      motors.csv      MOT: PWM of M1..M8
      yaw_dbg.csv / depth_dbg.csv   the old YAWDBG / DEPTHDBG lines
      events.csv      commands, STM32 replies, marks, live spike alerts
  * flags spikes live (depth jumps, heading jumps the gyro did not see)
  * serves a live dashboard + command API on http://127.0.0.1:8770 (8765 is Foxglove)
    (open it from the laptop through the SSH tunnel, see README.md)

Use the `rov` CLI (same folder) to talk to it; Claude Code uses it too.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import signal
import statistics
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

try:
    import serial
except ImportError:
    print("pyserial missing: sudo apt install python3-serial")
    raise SystemExit(2)

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------- protocol --
SOF = b"\xAA\x55"
PROTOCOL_VERSION = 0x01
COMMAND_TYPE = 0x01
TELEMETRY_TYPE = 0x02
TELEMETRY_PAYLOAD_SIZE = 18
FLAG_ARM, FLAG_DEPTH_HOLD, FLAG_ESTOP = 1, 2, 4
STATUS_NAMES = {
    0: "ARMED", 1: "LINK_OK", 2: "FAILSAFE", 3: "DEPTH_VALID",
    4: "ATTITUDE_VALID", 5: "SENSOR_FAULT", 6: "CONTROL_FAULT",
    7: "CRC_ERROR", 8: "IMU_DETECTED", 9: "DEPTH_DETECTED",
    10: "YAW_VALID", 11: "MAG_DETECTED", 12: "DEPTH_HOLD_ACTIVE",
}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class CommandState:
    armed: bool = False
    depth_hold: bool = False
    emergency_stop: bool = True
    surge: int = 0
    sway: int = 0
    heave: int = 0
    yaw: int = 0
    depth_mm: int = 0


def build_command_frame(state: CommandState, sequence: int) -> bytes:
    flags = (FLAG_ARM if state.armed else 0) | (FLAG_DEPTH_HOLD if state.depth_hold else 0) \
        | (FLAG_ESTOP if state.emergency_stop else 0)
    payload = struct.pack("<Hhhhhi", flags, state.surge, state.sway, state.heave,
                          state.yaw, state.depth_mm)
    header = struct.pack("<BBBB", PROTOCOL_VERSION, COMMAND_TYPE, len(payload), sequence)
    return SOF + header + payload + struct.pack("<H", crc16_ccitt_false(header + payload))


def decode_telemetry(frame: bytes) -> dict | None:
    if len(frame) != 8 + TELEMETRY_PAYLOAD_SIZE:
        return None
    version, mtype, size, seq = frame[2:6]
    if version != PROTOCOL_VERSION or mtype != TELEMETRY_TYPE or size != TELEMETRY_PAYLOAD_SIZE:
        return None
    if struct.unpack("<H", frame[-2:])[0] != crc16_ccitt_false(frame[2:-2]):
        return None
    up, depth, roll, pitch, yaw, status, last_cmd, _ = struct.unpack("<IihhhHBB", frame[6:-2])
    return {"seq": seq, "uptime_ms": up, "depth_mm": depth, "roll_cdeg": roll,
            "pitch_cdeg": pitch, "yaw_cdeg": yaw, "status": status, "last_cmd_seq": last_cmd}


def status_text(flags: int) -> str:
    names = [n for b, n in STATUS_NAMES.items() if flags & (1 << b)]
    return ",".join(names) if names else "NONE"


def kv(text: str) -> dict:
    out = {}
    for part in text.split():
        if "=" in part:
            k, v = part.split("=", 1)
            out[k] = v
    return out


# ----------------------------------------------------------------- logging --
CSV_COLUMNS = {
    "telemetry": ["host_time", "uptime_ms", "depth_mm", "roll_cdeg", "pitch_cdeg",
                  "yaw_cdeg", "status_hex", "status_names", "seq", "last_cmd_seq",
                  "cmd_armed", "cmd_hold", "cmd_estop", "cmd_depth_mm"],
    "depth_raw": ["host_time", "t", "n", "d1", "d2", "p", "tc", "z", "st", "ok",
                  "e", "rc", "ue", "dr"],
    "imu_raw": ["host_time", "t", "h", "r", "p", "ax", "ay", "az", "gx", "gy", "gz",
                "mx", "my", "mz", "c", "ok"],
    "depth_pid": ["host_time", "t", "sp", "z", "f", "v", "P", "I", "D", "u", "fl"],
    "motors": ["host_time", "m1", "m2", "m3", "m4", "m5", "m6", "m7", "m8", "m", "v"],
    "yaw_dbg": ["host_time", "t", "y", "e", "u", "d", "m", "a", "ax", "ay", "az",
                "gx", "gy", "gz", "ro", "pi"],
    "depth_dbg": ["host_time", "s", "m", "e", "h", "a"],
    "events": ["host_time", "kind", "text"],
}
PREFIX_TO_KIND = {"RD": "depth_raw", "RI": "imu_raw", "RP": "depth_pid",
                  "YAWDBG": "yaw_dbg", "DEPTHDBG": "depth_dbg"}


class Session:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.lock = threading.Lock()
        self.dir: Path | None = None
        self.files: dict = {}
        self.writers: dict = {}
        self.rows = 0
        self.started = 0.0

    def open(self, name: str = "") -> Path:
        with self.lock:
            self._close_locked()
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            safe = "".join(c if c.isalnum() or c in "-_." else "_" for c in name.strip())[:40]
            self.dir = self.root / (f"{stamp}_{safe}" if safe else stamp)
            self.dir.mkdir(parents=True, exist_ok=True)
            for kind, cols in CSV_COLUMNS.items():
                fh = (self.dir / f"{kind}.csv").open("w", newline="", encoding="utf-8")
                w = csv.writer(fh)
                w.writerow(cols)
                self.files[kind], self.writers[kind] = fh, w
            self.rows = 0
            self.started = time.time()
            self.flush_locked_dir()
            latest = self.root / "latest"
            try:
                if latest.is_symlink() or latest.exists():
                    latest.unlink()
                latest.symlink_to(self.dir.name)
            except OSError:
                pass
            return self.dir

    def write(self, kind: str, row: list) -> None:
        with self.lock:
            w = self.writers.get(kind)
            if w is not None:
                w.writerow(row)
                self.rows += 1

    def flush(self) -> None:
        """Push rows to the SD card itself, not just the kernel cache: the
        physical E-stop cuts power, and unsynced data (up to ~30 s) is lost."""
        with self.lock:
            for fh in self.files.values():
                try:
                    fh.flush()
                    os.fsync(fh.fileno())
                except (OSError, ValueError):
                    pass

    def flush_locked_dir(self) -> None:
        """fsync the new session folder and headers so it survives a power cut."""
        for fh in self.files.values():
            try:
                fh.flush()
                os.fsync(fh.fileno())
            except (OSError, ValueError):
                pass
        for d in (self.dir, self.root):
            try:
                fd = os.open(d, os.O_RDONLY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)
            except OSError:
                pass

    def _close_locked(self) -> None:
        for fh in self.files.values():
            try:
                fh.close()
            except OSError:
                pass
        self.files, self.writers = {}, {}

    def close(self) -> None:
        with self.lock:
            self._close_locked()


# ------------------------------------------------------- live spike checks --
class SpikeWatch:
    """Cheap online detectors so the tester sees spikes as they happen.
    The full offline analysis is analyze.py; these only raise alerts."""

    def __init__(self, emit) -> None:
        self.emit = emit
        self.depth = deque(maxlen=9)
        self.last_h = None
        self.last_t = None
        self.count = {"depth": 0, "heading": 0, "depth_read_fail": 0, "imu_read_fail": 0}

    def on_depth(self, d: dict) -> None:
        if d.get("ok") != 1:
            self.count["depth_read_fail"] += 1
            self.emit("spike", f"DEPTH READ FAIL st={d.get('st')} e={d.get('e')} rc={d.get('rc')}")
            return
        z = d["z"] / 1000.0
        if len(self.depth) >= 5:
            med = statistics.median(self.depth)
            mad = statistics.median(abs(x - med) for x in self.depth) * 1.4826
            thr = max(0.03, 6.0 * mad)
            if abs(z - med) > thr:
                self.count["depth"] += 1
                self.emit("spike", f"DEPTH SPIKE {z - med:+.3f} m (z={z:.3f} median={med:.3f} thr={thr:.3f})")
        self.depth.append(z)

    def on_imu(self, d: dict) -> None:
        if d.get("ok") != 1:
            self.count["imu_read_fail"] += 1
            return
        h, t = d["h"] / 100.0, d["t"]
        if self.last_h is not None and self.last_t is not None and 0 < t - self.last_t <= 100:
            dh = (h - self.last_h + 180.0) % 360.0 - 180.0
            gyro_deg = abs(d["gz"] / 16.0) * (t - self.last_t) / 1000.0
            if abs(dh) > 8.0 and abs(dh) > 3.0 * gyro_deg + 3.0:
                self.count["heading"] += 1
                self.emit("spike", f"HEADING JUMP {dh:+.1f} deg in {t - self.last_t} ms "
                                   f"(gyro saw {gyro_deg:.1f}) calib=0x{d.get('c', 0):02X}")
        self.last_h, self.last_t = h, t


# ------------------------------------------------------------------ teleop --
TELEOP_ZERO_S = 0.35      # no key report from the page -> axes to zero
TELEOP_ESTOP_S = 2.0      # still nothing while armed -> EMERGENCY STOP
TELEOP_MAX_MOVE = 70      # percent, forward/back and strafe; firmware clamps to the same values
TELEOP_MAX_TURN = 30      # percent, Q/E; also all that firmware teleop1 allows on any axis
TELEOP_MAX_DEPTH_M = 1.0
TELEOP_DEPTH_SPEED = 0.15   # m/s of target movement while R/F is held
TELEOP_DEPTH_LEAD = 0.25    # m, target never further than this from the robot while held


class Teleop:
    """Keyboard driving from the dashboard. The page reports held keys every
    100 ms; silence means stop. Needs firmware built with TELEOP=1."""

    def __init__(self, bridge: "Bridge") -> None:
        self.b = bridge
        self.lock = threading.Lock()
        self.on = False
        self.percent, self.strafe = 20, 30
        self.sid, self.seq, self.beat = "", -1, 0.0
        self.axes = (0, 0, 0)
        self.heave, self.heave_t = 0, 0.0    # R/F held: -1 up, +1 down
        self.fw = ""
        self.thread = threading.Thread(target=self._watch, daemon=True)

    def json(self) -> dict:
        return {"on": self.on, "percent": self.percent, "strafe": self.strafe, "axes": self.axes, "fw": self.fw}

    def _apply(self, axes: tuple, why: str = "") -> None:
        """Caller holds self.lock."""
        if axes == self.axes:
            return
        self.axes = axes
        self.b.update(surge=axes[0], sway=axes[1], yaw=axes[2])
        self.b._send_frame()      # do not wait for the 100 ms tick
        self.b.event("teleop", f"surge={axes[0]} sway={axes[1]} yaw={axes[2]}" + (f" ({why})" if why else ""))

    def _depth_now(self):
        """Measured depth in m, or None when it cannot be trusted."""
        tlm = self.b.latest.get("telemetry") or {}
        if not link_ok(self.b) or not tlm.get("status", 0) & (1 << 3):
            return None
        return tlm["depth_mm"] / 1000

    def _heave(self, k: int, why: str = "") -> None:
        """Caller holds self.lock. Held: the target moves. Released: stay here."""
        cmd, now, z = self.b.get_cmd(), time.time(), self._depth_now()
        if not cmd.armed or cmd.emergency_stop:
            self.heave = 0
            return
        if k == 0 and self.heave == 0:
            return
        started = k != self.heave
        dt, self.heave, self.heave_t = min(0.3, now - self.heave_t), k, now
        if z is None:
            return
        if k == 0:
            target = z
        else:
            base = z if started or not cmd.depth_hold else cmd.depth_mm / 1000 + k * TELEOP_DEPTH_SPEED * dt
            target = max(z - TELEOP_DEPTH_LEAD, min(z + TELEOP_DEPTH_LEAD, base))
        target = max(0.0, min(TELEOP_MAX_DEPTH_M, target))
        self.b.update(depth_mm=round(target * 1000), depth_hold=True)
        if started:
            self.b._send_frame()
            self.b.event("teleop", ("R held: up" if k < 0 else "F held: down") if k else
                         f"R/F released: holding {target:.2f} m" + (f" ({why})" if why else ""))

    def start(self, percent: int, strafe: int) -> str:
        if not 5 <= strafe <= TELEOP_MAX_MOVE:
            raise ValueError(f"strafe must be 5..{TELEOP_MAX_MOVE} percent")
        if not 5 <= percent <= TELEOP_MAX_MOVE:
            raise ValueError(f"speed must be 5..{TELEOP_MAX_MOVE} percent")
        if self.b.plan["running"]:
            raise ValueError("a plan is running")
        if not self.on:
            self.fw = ""
            self.b.send_ascii("VER")
            end = time.time() + 1.5
            while not self.fw and time.time() < end:
                time.sleep(0.02)
            if "teleop" not in self.fw:
                raise ValueError(f"needs the TELEOP firmware; board says '{self.fw or 'nothing'}'")
            if self.b.get_cmd().armed:
                raise ValueError("disarm first, then turn keyboard control on")
        if max(percent, strafe) > TELEOP_MAX_TURN and "teleop1" in self.fw:
            raise ValueError("above 30% needs the teleop2 firmware on the board")
        with self.lock:
            self.percent, self.strafe = percent, strafe
            if not self.on:
                self.on, self.sid, self.seq, self.beat, self.axes = True, "", -1, time.time(), (0, 0, 0)
        return f"keyboard control ON, {percent}% forward/back, {strafe}% strafe"

    def stop(self, why: str = "") -> None:
        with self.lock:
            if self.on:
                self._heave(0, why)
                self._apply((0, 0, 0), why)
                self.on = False

    def report(self, sid: str, seq: int, keys: list) -> dict:
        """keys = [surge, sway, yaw, depth], each -1, 0 or 1; depth +1 = down."""
        with self.lock:
            if not self.on:
                return {"ok": False, "msg": "keyboard control is off"}
            if not self.sid:
                self.sid = sid
            if sid != self.sid:
                return {"ok": False, "msg": "another page is driving"}
            if seq <= self.seq:
                return {"ok": True, "msg": "old"}
            self.seq, self.beat = seq, time.time()
            armed = self.b.get_cmd().armed and not self.b.get_cmd().emergency_stop
            pct = (self.percent, self.strafe, min(self.percent, TELEOP_MAX_TURN))
            v = tuple(max(-1, min(1, int(k))) * p * 10 if armed else 0 for k, p in zip(keys, pct))
            self._apply(v)
            self._heave(max(-1, min(1, int(keys[3]))) if len(keys) > 3 else 0)
            return {"ok": True, "msg": ""}

    def depth_step(self, delta: float) -> str:
        cmd, tlm = self.b.get_cmd(), self.b.latest.get("telemetry") or {}
        if not self.on or not cmd.armed or cmd.emergency_stop:
            raise ValueError("keyboard control on + clear + arm first")
        if not link_ok(self.b) or not tlm.get("status", 0) & (1 << 3):
            raise ValueError("no valid depth reading")
        base = cmd.depth_mm / 1000 if cmd.depth_hold else max(0.0, tlm["depth_mm"] / 1000)
        target = round(max(0.0, min(TELEOP_MAX_DEPTH_M, base + delta)), 3)
        self.b.update(depth_mm=round(target * 1000), depth_hold=True)
        self.b.event("teleop", f"depth target {target:.2f} m")
        return f"depth target {target:.2f} m, hold ON"

    def _watch(self) -> None:
        while self.b.running.is_set():
            time.sleep(0.05)
            if not self.on:
                continue
            silent, trip = time.time() - self.beat, ""
            if self.b.get_cmd().armed:
                if silent > TELEOP_ESTOP_S:
                    trip = "keyboard page lost"
                elif time.time() - self.b.last_valid_tlm > 1.0:
                    trip = "no telemetry from the STM32"
            if trip:
                self.b.force_estop(trip)
                self.b._send_frame()
                self.stop(trip)
            elif silent > TELEOP_ZERO_S:
                with self.lock:
                    self._heave(0, "no key report")
                    self._apply((0, 0, 0), "no key report")


# ------------------------------------------------------------------ bridge --
class Bridge:
    def __init__(self, uart: serial.Serial, session: Session) -> None:
        self.uart = uart
        self.session = session
        self.state_lock = threading.Lock()
        self.tx_lock = threading.Lock()
        self.cmd = CommandState()
        self.seq = 0
        self.running = threading.Event()
        self.running.set()
        self.samples: deque = deque(maxlen=40000)   # (id, kind, host_t, dict)
        self.sample_id = 0
        self.events: deque = deque(maxlen=500)      # (id, host_t, kind, text)
        self.event_id = 0
        self.latest: dict = {}
        self.last_rx = 0.0
        self.last_uptime = None
        self.counts = {"telemetry": 0, "cmd_ok": 0, "crc_bad_frames": 0, "lines": 0}
        self.spikes = SpikeWatch(self.event)
        self.autobaud = False
        self.last_valid_tlm = 0.0
        self.baud_switched_at = time.time()
        self.plan = {"running": False, "name": "", "line": "", "step": 0, "steps": 0,
                     "started": 0.0, "result": ""}
        self.plan_abort = threading.Event()
        self.gains: dict = {}
        self.last_run = {"name": "", "result": "", "session": "", "summary": "", "at": 0.0}
        self.data_lock = threading.Lock()
        self.teleop = Teleop(self)
        self.reader = threading.Thread(target=self._reader_loop, daemon=True)
        self.sender = threading.Thread(target=self._sender_loop, daemon=True)
        self.flusher = threading.Thread(target=self._flush_loop, daemon=True)

    # ---- plumbing
    def start(self) -> None:
        self.reader.start()
        self.sender.start()
        self.flusher.start()
        self.teleop.thread.start()

    def stop(self) -> None:
        with self.state_lock:
            self.cmd = CommandState(emergency_stop=True)
        for _ in range(3):
            self._send_frame()
            time.sleep(0.05)
        self.event("bridge", "bridge stopping: EMERGENCY STOP sent")
        self.running.clear()
        self.session.flush()

    def event(self, kind: str, text: str) -> None:
        now = time.time()
        with self.data_lock:
            self.event_id += 1
            self.events.append((self.event_id, now, kind, text))
        self.session.write("events", [f"{now:.3f}", kind, text])
        if kind in ("spike", "bridge", "safety"):
            print(f"[{datetime.now():%H:%M:%S}] {kind.upper()}: {text}", flush=True)

    def _sample(self, kind: str, host_t: float, data: dict) -> None:
        with self.data_lock:
            self.sample_id += 1
            self.samples.append((self.sample_id, kind, host_t, data))
            self.latest[kind] = data

    def send_ascii(self, text: str) -> None:
        try:
            with self.tx_lock:
                self.uart.write((text.strip() + "\n").encode("ascii"))
            self.event("tx", text.strip())
        except (serial.SerialException, OSError) as error:
            self.event("bridge", f"UART write failed for '{text.strip()}': {error}")

    def _send_frame(self) -> None:
        with self.state_lock:
            state, seq = self.cmd, self.seq
            self.seq = (self.seq + 1) & 0xFF
        frame = build_command_frame(state, seq)
        with self.tx_lock:
            try:
                self.uart.write(frame)
            except serial.SerialException as error:
                print(f"UART write error: {error}", flush=True)

    def _sender_loop(self) -> None:
        nxt = time.monotonic()
        while self.running.is_set():
            self._send_frame()
            nxt += 0.10
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _flush_loop(self) -> None:
        while self.running.is_set():
            time.sleep(0.5)
            self.session.flush()

    def force_estop(self, why: str) -> None:
        if self.plan["running"]:
            self.plan_abort.set()   # a reset mid-plan must never be followed by re-arming
        with self.state_lock:
            self.cmd = CommandState(emergency_stop=True)
        self.event("safety", f"forced EMERGENCY STOP: {why}")

    # ---- receive
    def _reader_loop(self) -> None:
        buf = bytearray()
        while self.running.is_set():
            self._autobaud_tick()
            try:
                chunk = self.uart.read(max(1, self.uart.in_waiting))
            except serial.SerialException as error:
                if not getattr(self, "_rx_error", False):
                    self.event("bridge", f"UART read error (cable/port?): {error}")
                self._rx_error = True
                time.sleep(0.5)
                continue
            if getattr(self, "_rx_error", False):
                self._rx_error = False
                self.event("bridge", "UART read recovered")
            if not chunk:
                continue
            self.last_rx = time.time()
            buf.extend(chunk)
            while buf:
                start = buf.find(SOF)
                if start < 0:
                    nl = buf.find(b"\n")
                    if nl >= 0:
                        line = bytes(buf[:nl + 1])
                        del buf[:nl + 1]
                        self._handle_text(line)
                        continue
                    if len(buf) > 512:
                        del buf[:-1]
                    break
                if start > 0:
                    prefix = bytes(buf[:start])
                    del buf[:start]
                    self._handle_text(prefix)
                if len(buf) < 6:
                    break
                size = buf[4]
                if size > 64:
                    del buf[0]
                    continue
                if len(buf) < size + 8:
                    break
                frame = bytes(buf[:size + 8])
                del buf[:size + 8]   # 0xAA never appears in ASCII: safe to drop
                tlm = decode_telemetry(frame)
                if tlm is None:
                    self.counts["crc_bad_frames"] += 1
                    continue
                self._handle_telemetry(tlm)

    def _autobaud_tick(self) -> None:
        """--baud auto: no valid telemetry for 3 s -> try the other firmware speed
        (9600 = original/HC-06 build, 230400 = Jetson raw build)."""
        if not self.autobaud:
            return
        now = time.time()
        if now - max(self.last_valid_tlm, self.baud_switched_at) < 3.0:
            return
        new = 230400 if self.uart.baudrate == 9600 else 9600
        try:
            self.uart.baudrate = new
            self.uart.reset_input_buffer()
        except serial.SerialException:
            pass
        self.baud_switched_at = now
        self.event("bridge", f"no telemetry - trying {new} baud")

    def _handle_telemetry(self, t: dict) -> None:
        now = time.time()
        if now - self.last_valid_tlm > 3.0:
            self.event("bridge", f"telemetry OK at {self.uart.baudrate} baud")
        self.last_valid_tlm = now
        self.counts["telemetry"] += 1
        if self.last_uptime is not None and t["uptime_ms"] + 1000 < self.last_uptime:
            self.force_estop(f"STM32 rebooted (uptime {self.last_uptime} -> {t['uptime_ms']} ms)")
        self.last_uptime = t["uptime_ms"]
        st = self.cmd
        t["status_names"] = status_text(t["status"])
        self.session.write("telemetry", [
            f"{now:.3f}", t["uptime_ms"], t["depth_mm"], t["roll_cdeg"], t["pitch_cdeg"],
            t["yaw_cdeg"], f"0x{t['status']:04X}", t["status_names"], t["seq"],
            t["last_cmd_seq"], int(st.armed), int(st.depth_hold), int(st.emergency_stop),
            st.depth_mm])
        self._sample("telemetry", now, t)

    def _handle_text(self, raw: bytes) -> None:
        text = raw.decode("ascii", errors="replace")
        for line in text.replace("\r", "\n").split("\n"):
            line = line.strip()
            if line:
                self._handle_line(line)

    def _handle_line(self, line: str) -> None:
        now = time.time()
        self.counts["lines"] += 1
        head, _, rest = line.partition(" ")
        if line.startswith("CMD OK SEQ="):
            self.counts["cmd_ok"] += 1
            return
        kind = PREFIX_TO_KIND.get(head)
        if kind is not None:
            fields = kv(rest)
            cols = CSV_COLUMNS[kind][1:]
            self.session.write(kind, [f"{now:.3f}"] + [fields.get(c, "") for c in cols])
            data = {}
            for c in cols:
                v = fields.get(c)
                if v is None:
                    continue
                try:
                    data[c] = int(v)
                except ValueError:
                    data[c] = v
            self._sample(kind, now, data)
            if kind == "depth_raw":
                self.spikes.on_depth(data)
            elif kind == "imu_raw":
                self.spikes.on_imu(data)
            return
        if head == "MOT":
            try:
                parts = rest.split()
                pwm = [int(v) for v in parts[0].split(",")]
                info = kv(" ".join(parts[1:]))
                if len(pwm) == 8:
                    self.session.write("motors", [f"{now:.3f}"] + pwm + [info.get("m", ""), info.get("v", "")])
                    self._sample("motors", now, {"pwm": pwm, "m": info.get("m"), "v": info.get("v")})
            except (ValueError, IndexError):
                pass
            return
        if head in ("PID", "YAWPID", "PITCHPID"):
            try:
                self.gains[head.lower()] = [float(x) for x in rest.split()[:3]]
            except ValueError:
                pass
        if line.startswith("FW "):
            self.teleop.fw = line
        if line.startswith("STM32 READY"):
            self.force_estop("STM32 boot message (reset / flash)")
        self.event("stm32", line)

    # ---- commands
    def update(self, **changes) -> None:
        with self.state_lock:
            self.cmd = replace(self.cmd, **changes)

    def get_cmd(self) -> CommandState:
        with self.state_lock:
            return self.cmd

    def state_json(self) -> dict:
        with self.data_lock:
            latest = dict(self.latest)
            events = list(self.events)[-40:]
        tlm = latest.get("telemetry")
        return {
            "command": asdict(self.get_cmd()),
            "telemetry": tlm,
            "latest": {k: v for k, v in latest.items() if k != "telemetry"},
            "link_age_s": round(time.time() - self.last_valid_tlm, 2) if self.last_valid_tlm else None,
            "gains": dict(self.gains),
            "teleop": self.teleop.json(),
            "last_run": dict(self.last_run),
            "counts": self.counts,
            "spikes": self.spikes.count,
            "plan": dict(self.plan),
            "baud": self.uart.baudrate,
            "session": str(self.session.dir),
            "session_rows": self.session.rows,
            "events": [{"id": i, "t": t, "kind": k, "text": x} for i, t, k, x in events],
        }

    def poll(self, since: int) -> dict:
        with self.data_lock:
            out = [s for s in self.samples if s[0] > since] if since >= 0 else []
            last = self.sample_id
        if len(out) > 8000:
            out = out[-8000:]
        return {"last": last, "samples": [[i, k, round(t, 3), d] for i, k, t, d in out]}

    def run_command(self, line: str, wait_s: float = 0.6) -> dict:
        """Run one console command. Returns {'ok', 'msg', 'replies'}."""
        before = self.event_id
        self.event("cmd", line)
        try:
            msg = handle_command(self, line)
            ok = True
        except ValueError as error:
            msg, ok = f"Invalid: {error}", False
        replies = []
        if ok and wait_s > 0:
            deadline = time.time() + wait_s
            while time.time() < deadline:
                time.sleep(0.05)
            with self.data_lock:
                replies = [x for i, _, k, x in self.events if i > before and k == "stm32"]
        return {"ok": ok, "msg": msg, "replies": replies}


PLAN_MAX_S = 900.0


def run_plan(b: Bridge, name: str, text: str) -> None:
    """Run a test plan inside the bridge, so it keeps going when Wi-Fi / SSH drop
    underwater. Lines: any rov command, 'wait <s>', '# comment'. Abort = ESTOP.
    If the plan ends while still armed, it finishes with 'depth 0' + 'disarm'."""
    lines = [ln.strip() for ln in text.splitlines() if ln.strip() and not ln.strip().startswith("#")]
    if not link_ok(b):
        b.plan.update(name=name, result="refused: no live telemetry from the STM32")
        b.event("safety", f"plan {name} REFUSED: no live telemetry (board off / UART?)")
        return
    b.plan.update(running=True, name=name, step=0, steps=len(lines), started=time.time(), result="")
    b.event("plan", f"START {name} ({len(lines)} steps)")
    try:
        for i, ln in enumerate(lines, 1):
            if b.plan_abort.is_set():
                raise RuntimeError("aborted")
            if time.time() - b.plan["started"] > PLAN_MAX_S:
                raise RuntimeError(f"plan longer than {PLAN_MAX_S:.0f} s")
            b.plan.update(step=i, line=ln)
            b.event("plan", f"{i}/{len(lines)}: {ln}")
            words = ln.split()
            if words[0].lower() == "wait":
                end = time.time() + float(words[1])
                while time.time() < end:
                    if b.plan_abort.wait(0.1):
                        raise RuntimeError("aborted")
                    if time.time() - b.last_valid_tlm > 2.0:
                        raise RuntimeError("telemetry from the STM32 lost for 2 s")
                continue
            if words[0].lower() in ("plan", "up"):
                raise RuntimeError(f"'{words[0]}' not allowed in a plan")
            msg = handle_command(b, ln)
            b.event("plan", f"  -> {msg}")
        st = b.get_cmd()
        if st.armed and not st.emergency_stop:
            b.event("plan", "end: still armed -> depth 0, wait 8 s, disarm")
            handle_command(b, "depth 0")
            b.plan_abort.wait(8.0)
            handle_command(b, "disarm")
        b.plan["result"] = "done"
        b.event("plan", f"DONE {name}")
    except Exception as error:   # any failure inside a plan -> ESTOP, never stay armed
        b.update(emergency_stop=True, armed=False, depth_hold=False, surge=0, sway=0, heave=0, yaw=0)
        handle_command(b, "estop")
        b.plan["result"] = f"stopped: {error}"
        b.event("safety", f"plan {name} stopped ({error}) -> EMERGENCY STOP")
    finally:
        b.plan["running"] = False
        b.plan_abort.clear()
        threading.Thread(target=auto_analyze, args=(b, name), daemon=True).start()


def auto_analyze(b: Bridge, name: str) -> None:
    """Analyse the run as soon as it ends, so the result is waiting when the
    robot surfaces and Wi-Fi comes back (rov last / dashboard 'Last run')."""
    import subprocess
    time.sleep(2.0)
    b.session.flush()
    folder = b.session.dir
    try:
        out = subprocess.run([sys.executable, str(HERE / "analyze.py"), str(folder)],
                             capture_output=True, text=True, timeout=180).stdout
    except (subprocess.SubprocessError, OSError) as error:
        out = f"analysis failed: {error}"
    summary = out.split("## 1.")[0].strip() if "## 1." in out else out[-3000:]
    b.last_run.update(name=name, result=b.plan["result"], session=str(folder),
                      summary=summary, at=time.time())
    b.event("plan", f"ANALYSIS READY for {name}: rov last  (report {folder}/analysis/report.md)")


LINK_MAX_AGE_S = 1.0


def link_ok(b: Bridge) -> bool:
    return b.last_valid_tlm > 0 and (time.time() - b.last_valid_tlm) < LINK_MAX_AGE_S


def _armed_or_raise(b: Bridge, what: str) -> None:
    st = b.get_cmd()
    if st.emergency_stop or not st.armed:
        raise ValueError(f"run 'clear' then 'arm' before {what}")


def _onoff(words: list, name: str) -> bool:
    if len(words) != 2 or words[1].lower() not in ("on", "off"):
        raise ValueError(f"use '{name} on' or '{name} off'")
    return words[1].lower() == "on"


def _gains(words: list) -> tuple:
    vals = tuple(float(w) for w in words[1:4])
    for name, v in zip(("kp", "ki", "kd"), vals):
        if not 0.0 <= v <= 50.0:
            raise ValueError(f"{name} must be 0..50")
    return vals


HELP = """commands (same as the HC-06 console):
  clear | arm | disarm | estop            safety state (starts in ESTOP)
  depth <m> | hold on|off                 depth hold target / enable
  heave|surge|sway|yaw <-1000..1000> | neutral
  pid [kp ki kd] | dtune [...] | dstat [clear] | ver | ping
  yawpid [kp ki kd] | pitchpid [kp ki kd] | yawdir +|- | pitchdir +|-
  rise|dive on|off | vstop | forward|backward|cruise|cruiseback on|off
  yawhold|pitchhold on|off | yaw180 | left|right [deg] | strafe left|right|off
  startvideo <m> <s> | videohc <m> <leg> <turn> [yaw] [settle] | mstop
  m1+ .. m8- (motor pulse) | s1+ .. s8- (motor sign)
  raw on|off|status                       raw sensor stream (RD/RI/RP)
  mark <text>                             put a marker in events.csv
  new [name]                              start a new log session folder
  teleop on [5..70] [strafe 5..70]|off    keyboard driving from the dashboard (TELEOP firmware)
  depthstep <+-m>                         move the depth target while driving
  led on|off|blink|toggle                 link test: Black Pill LED (PC13), replies LED <mode>
  send <TEXT>                             expert: raw ASCII line to STM32"""


def handle_command(b: Bridge, line: str) -> str:
    words = line.split()
    if not words:
        return ""
    c = words[0].lower()
    simple_ascii = {"ver": "VER", "ping": "PING", "mstop": "MSTOP", "vstop": "VSTOP",
                    "selftest": "SELFTEST"}
    if c == "help":
        return HELP
    if c == "status":
        return json.dumps(b.state_json()["command"])
    if c == "led" and len(words) <= 2:
        arg = words[1].upper() if len(words) == 2 else ""
        if arg not in ("", "ON", "OFF", "BLINK", "TOGGLE"):
            raise ValueError("led on | off | blink | toggle")
        b.send_ascii(("LED " + arg).strip())
        return "sent " + ("LED " + arg).strip()
    if c in simple_ascii and len(words) == 1:
        b.send_ascii(simple_ascii[c])
        return f"sent {simple_ascii[c]}"
    if c == "clear":
        b.update(emergency_stop=False, armed=False)
        return "Emergency Stop cleared; still disarmed"
    if c == "arm":
        if b.get_cmd().emergency_stop:
            raise ValueError("run 'clear' before 'arm'")
        if not link_ok(b):
            raise ValueError("no live telemetry from the STM32 - refusing to arm (check power/UART, rov st)")
        # The TELEOP firmware only accepts arm after it has seen a disarmed frame.
        for _ in range(2):
            b._send_frame()
            time.sleep(0.06)
        with b.state_lock:       # an ESTOP during that wait must win
            if b.cmd.emergency_stop:
                raise ValueError("ESTOP was pressed")
            b.cmd = replace(b.cmd, armed=True, depth_hold=False, surge=0, sway=0, heave=0, yaw=0)
        return "ARMED - thrusters can move when a mode is active"
    if c == "disarm":
        b.update(armed=False, depth_hold=False, depth_mm=0, surge=0, sway=0, heave=0, yaw=0)
        b._send_frame()
        return "disarmed"
    if c == "estop":
        if b.plan["running"]:
            b.plan_abort.set()
        # State first: the 10 Hz command frame carries ESTOP even if a UART write fails.
        b.update(emergency_stop=True, armed=False, depth_hold=False, depth_mm=0,
                 surge=0, sway=0, heave=0, yaw=0)
        b._send_frame()
        b.send_ascii("VSTOP")
        b.send_ascii("MSTOP")
        return "EMERGENCY STOP"
    if c == "teleop" and len(words) in (2, 3, 4):
        if words[1].lower() == "off":
            b.teleop.stop("off")
            return handle_command(b, "disarm") + ", keyboard control OFF"
        if words[1].lower() != "on":
            raise ValueError("teleop on [percent] [strafe percent] | teleop off")
        return b.teleop.start(int(words[2]) if len(words) > 2 else b.teleop.percent,
                              int(words[3]) if len(words) > 3 else b.teleop.strafe)
    if c == "depthstep" and len(words) == 2:
        d = float(words[1])
        if not -0.5 <= d <= 0.5:
            raise ValueError("depth step must be within +-0.5 m")
        return b.teleop.depth_step(d)
    if c == "depth" and len(words) == 2:
        d = float(words[1])
        if not 0.0 <= d <= 5.0:
            raise ValueError("depth must be 0..5 m")
        b.update(depth_mm=round(d * 1000), depth_hold=True)
        return f"depth target {d:.3f} m, hold ON"
    if c == "hold":
        b.update(depth_hold=_onoff(words, "hold"))
        return f"hold {'ON' if b.get_cmd().depth_hold else 'OFF'}"
    if c in ("surge", "sway", "heave", "yaw") and len(words) == 2:
        v = int(words[1])
        if not -1000 <= v <= 1000:
            raise ValueError("axis must be -1000..1000")
        b.update(**{c: v})
        return f"{c}={v}"
    if c == "neutral":
        b.update(surge=0, sway=0, heave=0, yaw=0)
        return "axes neutral"
    if len(c) == 3 and c[0] in "ms" and c[1] in "12345678" and c[2] in "+-":
        b.send_ascii(c.upper())
        return f"sent {c.upper()}"
    if c in ("pid", "yawpid", "pitchpid"):
        if len(words) == 1:
            b.send_ascii(c.upper())
            return f"requested {c.upper()}"
        if len(words) != 4:
            raise ValueError(f"use '{c}' or '{c} <kp> <ki> <kd>'")
        kp, ki, kd = _gains(words)
        b.send_ascii(f"{c.upper()} {kp} {ki} {kd}")
        b.event("tune", f"{c} {kp} {ki} {kd}")
        return f"sent {c.upper()} {kp} {ki} {kd} (live, lost on reboot)"
    if c == "dtune":
        if len(words) == 1:
            b.send_ascii("DTUNE")
            return "requested DTUNE"
        if not 4 <= len(words) <= 7:
            raise ValueError("dtune <hover> <deadband_m> <slew> [margin_m] [iclamp] [izone_m]")
        limits = [(-1000, 1000), (0, 0.5), (50, 20000), (0.05, 2), (0, 1000), (0.02, 2)]
        vals = [float(w) for w in words[1:]]
        for v, (lo, hi) in zip(vals, limits):
            if not lo <= v <= hi:
                raise ValueError(f"dtune value {v} out of {lo}..{hi}")
        text = " ".join(f"{v:.3f}" for v in vals)
        b.send_ascii(f"DTUNE {text}")
        b.event("tune", f"dtune {text}")
        return f"sent DTUNE {text}"
    if c == "dstat":
        b.send_ascii("DSTAT CLEAR" if len(words) == 2 and words[1].lower() == "clear" else "DSTAT")
        return "sent DSTAT"
    if c == "raw":
        sub = words[1].lower() if len(words) > 1 else ""
        b.send_ascii({"on": "RAW ON", "off": "RAW OFF"}.get(sub, "RAW"))
        return "sent RAW"
    if c in ("rise", "dive"):
        if _onoff(words, c):
            b.update(depth_hold=False, heave=0, surge=0, sway=0, yaw=0)
            b.send_ascii(c.upper())
            return f"{c.upper()} ON (open loop) - 'vstop' to stop"
        b.send_ascii("VSTOP")
        return "VSTOP"
    motion = {"forward": "FWD", "fwd": "FWD", "backward": "BACK", "back": "BACK",
              "cruise": "CRUISE", "cruiseback": "CRUISEBACK", "yawhold": "YAWHOLD",
              "heading": "YAWHOLD", "pitchhold": "PITCHHOLD", "pitch": "PITCHHOLD"}
    if c in motion:
        if _onoff(words, c):
            _armed_or_raise(b, c)
            b.send_ascii(motion[c])
            return f"{motion[c]} ON"
        b.send_ascii("MSTOP")
        return "MSTOP"
    if c == "yaw180":
        _armed_or_raise(b, c)
        b.send_ascii("YAW180")
        return "YAW180 started"
    if c in ("left", "right"):
        _armed_or_raise(b, c)
        deg = float(words[1]) if len(words) == 2 else 90.0
        if not 1.0 <= deg <= 180.0:
            raise ValueError("degrees 1..180")
        b.send_ascii(f"{c.upper()} {deg:g}")
        return f"{c.upper()} {deg:g}"
    if c == "strafe":
        side = words[1].lower() if len(words) == 2 else ""
        if side == "off":
            b.send_ascii("MSTOP")
            return "MSTOP"
        if side not in ("left", "right"):
            raise ValueError("strafe left|right|off")
        _armed_or_raise(b, c)
        b.send_ascii("SLEFT" if side == "left" else "SRIGHT")
        return f"strafe {side}"
    if c in ("yawdir", "pitchdir"):
        if len(words) != 2 or words[1] not in "+-":
            raise ValueError(f"{c} + or {c} -")
        b.send_ascii(f"{c.upper()}{words[1]}")
        return f"sent {c.upper()}{words[1]}"
    if c in ("startvideo", "video", "starsvideo"):
        if len(words) != 3:
            raise ValueError("startvideo <depth_m> <time_s>")
        d, s = float(words[1]), float(words[2])
        if not (0 <= d <= 5 and 3 <= s <= 300):
            raise ValueError("depth 0..5 m, time 3..300 s")
        _armed_or_raise(b, c)
        b.update(depth_mm=round(d * 1000), depth_hold=True)
        b.send_ascii(f"STARTVIDEO {d:g} {s:g}")
        return "STARTVIDEO sent"
    if c in ("videohardcoded", "video_hardcoded", "videohc"):
        if len(words) not in (4, 5, 6):
            raise ValueError("videohc <depth_m> <leg_s> <turn_s> [yaw_speed] [settle_s]")
        d, leg, turn = float(words[1]), float(words[2]), float(words[3])
        ys = float(words[4]) if len(words) >= 5 else 250.0
        st = float(words[5]) if len(words) >= 6 else 3.0
        if not (0 <= d <= 5 and 3 <= leg <= 300 and 0.3 <= turn <= 30 and 0.5 <= st <= 15
                and ys != 0 and -600 <= ys <= 600):
            raise ValueError("values out of range (see console help)")
        _armed_or_raise(b, c)
        b.update(depth_mm=round(d * 1000), depth_hold=True)
        b.send_ascii(f"VIDEOHC {d:g} {leg:g} {turn:g} {ys:g} {st:g}")
        return "VIDEOHC sent"
    if c == "mark":
        text = line.partition(" ")[2].strip() or "mark"
        b.event("mark", text)
        return f"marked: {text}"
    if c == "new":
        name = line.partition(" ")[2].strip()
        path = b.session.open(name)
        b.event("bridge", f"new session {path.name}")
        b.spikes.count = {k: 0 for k in b.spikes.count}
        return f"logging to {path}"
    if c == "send" and len(words) >= 2:
        text = line.partition(" ")[2].strip()
        if text.upper().startswith("UP"):
            raise ValueError("bootloader over UART disabled here - flash with ST-Link (flash.sh)")
        b.send_ascii(text)
        return f"sent {text}"
    if c == "up":
        raise ValueError("bootloader over UART disabled here - flash with ST-Link (flash.sh)")
    raise ValueError(f"unknown command '{c}' - try 'help'")


# -------------------------------------------------------------------- http --
def make_handler(bridge: Bridge):
    dashboard = HERE / "dashboard.html"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):   # keep the terminal clean
            return

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ("/", "/index.html"):
                body = dashboard.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif url.path == "/api/state":
                self._json(bridge.state_json())
            elif url.path == "/api/poll":
                q = parse_qs(url.query)
                self._json(bridge.poll(int(q.get("since", ["0"])[0])))
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            url = urlparse(self.path)
            n = int(self.headers.get("Content-Length", "0") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                return self._json({"error": "bad json"}, 400)
            if url.path == "/api/teleop":
                try:
                    keys = [int(k) for k in body["keys"]]
                    if len(keys) not in (3, 4):
                        raise ValueError
                    r = bridge.teleop.report(str(body["sid"]), int(body["seq"]), keys)
                except (KeyError, TypeError, ValueError):
                    return self._json({"ok": False, "msg": "bad key report"}, 400)
                return self._json(r)
            if url.path in ("/api/plan", "/api/plan/start-named"):
                bridge.teleop.stop("plan start")
            if url.path == "/api/plan":
                if bridge.plan["running"]:
                    return self._json({"ok": False, "msg": "a plan is already running"})
                if not link_ok(bridge):
                    return self._json({"ok": False, "msg": "refused: no live telemetry from the STM32"})
                threading.Thread(target=run_plan, daemon=True,
                                 args=(bridge, str(body.get("name", "plan")), str(body.get("text", "")))).start()
                return self._json({"ok": True, "msg": "plan started"})
            if url.path == "/api/plan/start-named":
                f = HERE / "plans" / (str(body.get("name", "")) + ".plan")
                if bridge.plan["running"] or not f.exists() or "/" in str(body.get("name", "")):
                    return self._json({"ok": False, "msg": "plan running or not found"})
                if not link_ok(bridge):
                    return self._json({"ok": False, "msg": "refused: no live telemetry from the STM32"})
                threading.Thread(target=run_plan, daemon=True, args=(bridge, f.stem, f.read_text())).start()
                return self._json({"ok": True, "msg": f"plan {f.stem} started"})
            if url.path == "/api/plan/abort":
                bridge.plan_abort.set()
                bridge.run_command("estop", 0)
                return self._json({"ok": True, "msg": "plan aborted, EMERGENCY STOP"})
            if url.path == "/api/cmd":
                line = str(body.get("line", "")).strip()
                wait = float(body.get("wait", 0.6))
                self._json(bridge.run_command(line, min(max(wait, 0.0), 3.0)))
            else:
                self._json({"error": "not found"}, 404)

    return Handler


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyTHS1",
                    help="serial device, or 'rtt' = over the ST-Link (firmware built RTT=1)")
    ap.add_argument("--baud", default="auto",
                    help="auto (default: finds 9600 or 230400), or a number")
    ap.add_argument("--parity", choices=("even", "none"), default="even")
    ap.add_argument("--http", default="127.0.0.1:8770",
                    help="dashboard/API address (keep 127.0.0.1; use an SSH tunnel)")
    ap.add_argument("--logdir", type=Path, default=Path.home() / "rov_logs")
    ap.add_argument("--name", default="", help="name for the first log session")
    # Wiring defaults live in ~/.config/rov/bridge_args (e.g. the USART6 link:
    # "--port /dev/ttyTHS1 --baud 230400 --parity none"), so `rov start` and the
    # boot service both use them. Command-line options still win.
    cfg = Path.home() / ".config" / "rov" / "bridge_args"
    saved = cfg.read_text().split() if cfg.exists() else []
    args = ap.parse_args(saved + sys.argv[1:])

    if args.port == "rtt":
        from rtt_port import RttPort
        uart = RttPort()
        args.baud = "rtt"            # no baud over SWD: autobaud off
    else:
      try:
        uart = serial.Serial(args.port, 9600 if args.baud == "auto" else int(args.baud),
                             bytesize=serial.EIGHTBITS,
                             parity=serial.PARITY_EVEN if args.parity == "even" else serial.PARITY_NONE,
                             stopbits=serial.STOPBITS_ONE, timeout=0.05, write_timeout=0.5)
      except serial.SerialException as error:
        print(f"Cannot open {args.port}: {error}")
        return 2

    session = Session(args.logdir)
    path = session.open(args.name)
    bridge = Bridge(uart, session)
    bridge.autobaud = args.baud == "auto"
    bridge.start()
    bridge.event("bridge", f"started on {args.port} {args.baud} parity={args.parity}; "
                           f"EMERGENCY STOP; logging to {path}")

    host, _, port = args.http.rpartition(":")
    server = ThreadingHTTPServer((host or "127.0.0.1", int(port)), make_handler(bridge))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Dashboard/API on http://{host}:{port}  (laptop: ssh -L {port}:localhost:{port} ...)", flush=True)

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    while not stop.is_set():
        stop.wait(0.5)
    bridge.stop()
    server.shutdown()
    session.close()
    uart.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
