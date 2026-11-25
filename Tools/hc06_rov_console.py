#!/usr/bin/env python3
"""Wireless HC-06 command and telemetry console for the STM32 ROV.

The current sensor-validation firmware is neutral-only: it accepts and logs
commands but cannot apply them to the ESC PWM outputs. The same console can be
used later with the explicitly enabled low-power control build.
"""

from __future__ import annotations

import argparse
import csv
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path

try:
    import serial
except ImportError:
    print("pyserial is missing. Install it with: py -m pip install pyserial")
    raise SystemExit(2)


SOF = b"\xAA\x55"
PROTOCOL_VERSION = 0x01
COMMAND_TYPE = 0x01
TELEMETRY_TYPE = 0x02
TELEMETRY_PAYLOAD_SIZE = 18

FLAG_ARM = 1 << 0
FLAG_DEPTH_HOLD = 1 << 1
FLAG_ESTOP = 1 << 2

STATUS_NAMES = {
    0: "ARMED",
    1: "LINK_OK",
    2: "FAILSAFE",
    3: "DEPTH_VALID",
    4: "ATTITUDE_VALID",
    5: "SENSOR_FAULT",
    6: "CONTROL_FAULT",
    7: "CRC_ERROR",
    8: "IMU_DETECTED",
    9: "DEPTH_DETECTED",
    10: "YAW_VALID",
    11: "MAG_DETECTED",
    12: "DEPTH_HOLD_ACTIVE",
}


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


@dataclass(frozen=True)
class Telemetry:
    received_at: float
    sequence: int
    uptime_ms: int
    depth_mm: int
    roll_cdeg: int
    pitch_cdeg: int
    yaw_cdeg: int
    status_flags: int
    last_command_sequence: int


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_command_frame(state: CommandState, sequence: int) -> bytes:
    flags = 0
    if state.armed:
        flags |= FLAG_ARM
    if state.depth_hold:
        flags |= FLAG_DEPTH_HOLD
    if state.emergency_stop:
        flags |= FLAG_ESTOP

    payload = struct.pack(
        "<Hhhhhi",
        flags,
        state.surge,
        state.sway,
        state.heave,
        state.yaw,
        state.depth_mm,
    )
    header = struct.pack(
        "<BBBB", PROTOCOL_VERSION, COMMAND_TYPE, len(payload), sequence
    )
    crc = crc16_ccitt_false(header + payload)
    return SOF + header + payload + struct.pack("<H", crc)


def decode_telemetry(frame: bytes) -> Telemetry | None:
    if len(frame) != 2 + 4 + TELEMETRY_PAYLOAD_SIZE + 2:
        return None
    version, message_type, payload_size, sequence = frame[2:6]
    if (
        version != PROTOCOL_VERSION
        or message_type != TELEMETRY_TYPE
        or payload_size != TELEMETRY_PAYLOAD_SIZE
    ):
        return None
    payload = frame[6:-2]
    received_crc = struct.unpack("<H", frame[-2:])[0]
    if received_crc != crc16_ccitt_false(frame[2:-2]):
        return None
    values = struct.unpack("<IihhhHBB", payload)
    return Telemetry(
        received_at=time.time(),
        sequence=sequence,
        uptime_ms=values[0],
        depth_mm=values[1],
        roll_cdeg=values[2],
        pitch_cdeg=values[3],
        yaw_cdeg=values[4],
        status_flags=values[5],
        last_command_sequence=values[6],
    )


def status_text(flags: int) -> str:
    names = [name for bit, name in STATUS_NAMES.items() if flags & (1 << bit)]
    return ",".join(names) if names else "NONE"


class RovConsole:
    def __init__(self, uart: serial.Serial, log_path: Path) -> None:
        self.uart = uart
        self.log_path = log_path
        self.command = CommandState()
        self.latest_telemetry: Telemetry | None = None
        self.running = threading.Event()
        self.running.set()
        self.state_lock = threading.Lock()
        self.tx_lock = threading.Lock()
        self.sequence = 0
        # Keep the interactive prompt readable. Live telemetry can be enabled
        # explicitly with "watch on" after command tests are complete.
        self.show_live = False
        self.print_ascii = True
        # Latest motor report from the STM32 ("MOT" lines), used by the GUI.
        self.motor_pwm = [1500] * 8
        self.motion_mode = 0
        self.vertical_mode = 0
        self.motor_updated_at = 0.0
        # Latest yaw-hold debug from STM32 ("YAWDBG" lines).
        self.yaw_dbg: dict | None = None
        self.yaw_dbg_updated_at = 0.0
        self.ascii_log: deque = deque(maxlen=200)
        self.yaw_dbg_log_path = log_path.with_name(
            log_path.stem.replace("rov_telemetry", "yaw_debug") + ".csv"
            if "rov_telemetry" in log_path.stem
            else log_path.stem + "_yaw_debug.csv"
        )
        self.yaw_dbg_log = self.yaw_dbg_log_path.open(
            "w", newline="", encoding="utf-8"
        )
        self.yaw_dbg_writer = csv.writer(self.yaw_dbg_log)
        self.yaw_dbg_writer.writerow(
            [
                "host_time",
                "target_deg",
                "yaw_deg",
                "error_deg",
                "yaw_cmd_permille",
                "correct_dir",
                "turn_will",
                "motion_mode",
                "active",
                "accel_x_g",
                "accel_y_g",
                "accel_z_g",
                "gyro_x_dps",
                "gyro_y_dps",
                "gyro_z_dps",
                "roll_deg",
                "pitch_deg",
                "m5",
                "m6",
                "m7",
                "m8",
            ]
        )
        self.stopped = False
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.sender_thread = threading.Thread(target=self._sender_loop, daemon=True)
        self.log_stream = log_path.open("w", newline="", encoding="utf-8")
        self.log_writer = csv.writer(self.log_stream)
        self.log_writer.writerow(
            [
                "host_time",
                "uptime_ms",
                "depth_m",
                "roll_deg",
                "pitch_deg",
                "yaw_deg",
                "status_hex",
                "status_names",
                "telemetry_sequence",
                "last_command_sequence",
            ]
        )

    def start(self) -> None:
        self.reader_thread.start()
        self.sender_thread.start()

    def stop(self) -> None:
        if self.stopped:
            return
        self.stopped = True
        with self.state_lock:
            self.command = CommandState(emergency_stop=True)
        for _ in range(3):
            self._send_current_command()
            time.sleep(0.05)
        self.running.clear()
        self.reader_thread.join(timeout=1.0)
        self.sender_thread.join(timeout=1.0)
        self.log_stream.flush()
        self.log_stream.close()
        self.yaw_dbg_log.flush()
        self.yaw_dbg_log.close()

    def update_command(self, **changes: object) -> None:
        with self.state_lock:
            self.command = replace(self.command, **changes)

    def get_command(self) -> CommandState:
        with self.state_lock:
            return self.command

    def send_ascii(self, command: str) -> None:
        with self.tx_lock:
            self.uart.write((command.strip() + "\n").encode("ascii"))
            self.uart.flush()

    def _send_current_command(self) -> None:
        with self.state_lock:
            state = self.command
            sequence = self.sequence
            self.sequence = (self.sequence + 1) & 0xFF
        frame = build_command_frame(state, sequence)
        with self.tx_lock:
            self.uart.write(frame)

    def _sender_loop(self) -> None:
        next_send = time.monotonic()
        while self.running.is_set():
            self._send_current_command()
            next_send += 0.10
            time.sleep(max(0.0, next_send - time.monotonic()))

    def _reader_loop(self) -> None:
        buffer = bytearray()
        while self.running.is_set():
            try:
                chunk = self.uart.read(max(1, self.uart.in_waiting))
            except serial.SerialException as error:
                print(f"\nBluetooth receive error: {error}")
                self.running.clear()
                return
            if not chunk:
                continue
            buffer.extend(chunk)

            while buffer:
                start = buffer.find(SOF)
                if start < 0:
                    newline = buffer.find(b"\n")
                    if newline >= 0:
                        line = bytes(buffer[: newline + 1])
                        del buffer[: newline + 1]
                        text = line.decode("ascii", errors="ignore").strip()
                        if text:
                            self._handle_ascii(text)
                        continue
                    if len(buffer) > 128:
                        del buffer[:-1]
                    break
                if start > 0:
                    prefix = bytes(buffer[:start])
                    del buffer[:start]
                    text = prefix.decode("ascii", errors="ignore").strip()
                    if text:
                        self._handle_ascii(text)
                if len(buffer) < 6:
                    break
                payload_size = buffer[4]
                frame_size = 2 + 4 + payload_size + 2
                if payload_size > 64:
                    del buffer[0]
                    continue
                if len(buffer) < frame_size:
                    break
                frame = bytes(buffer[:frame_size])
                del buffer[:frame_size]
                telemetry = decode_telemetry(frame)
                if telemetry is not None:
                    self._handle_telemetry(telemetry)

    def _handle_ascii(self, text: str) -> None:
        for raw in text.replace("\r", "\n").split("\n"):
            line = raw.strip()
            if not line:
                continue
            # A valid binary command is sent every 100 ms to maintain the STM32
            # link-loss failsafe. Suppress its routine acknowledgement so it does
            # not overwrite the user's interactive command line.
            if line.startswith("CMD OK SEQ="):
                continue
            # Periodic motor PWM report: "MOT p1,..,p8 m=<motion> v=<vertical>"
            if line.startswith("MOT "):
                self._parse_motor_line(line)
                continue
            if line.startswith("YAWDBG "):
                self._parse_yaw_dbg_line(line)
                continue
            self.ascii_log.append((time.time(), line))
            if self.print_ascii:
                print(f"\nSTM32: {line}")

    def _parse_motor_line(self, line: str) -> None:
        try:
            parts = line[4:].split()
            pwm = [int(v) for v in parts[0].split(",")]
            if len(pwm) != 8:
                return
            info = dict(p.split("=", 1) for p in parts[1:] if "=" in p)
            self.motor_pwm = pwm
            self.motion_mode = int(info.get("m", 0))
            self.vertical_mode = int(info.get("v", 0))
            self.motor_updated_at = time.time()
        except (ValueError, IndexError):
            pass

    def _parse_yaw_dbg_line(self, line: str) -> None:
        try:
            info = dict(p.split("=", 1) for p in line[7:].split() if "=" in p)
            cmd = int(info["u"])
            direction = info.get("d", "H")
            if direction == "L":
                turn_will = "LEFT"
            elif direction == "R":
                turn_will = "RIGHT"
            else:
                turn_will = "HOLD"
            dbg = {
                "target_deg": int(info["t"]) / 100.0,
                "yaw_deg": int(info["y"]) / 100.0,
                "error_deg": int(info["e"]) / 100.0,
                "yaw_cmd_permille": cmd,
                "correct_dir": direction,
                "turn_will": turn_will,
                "motion_mode": int(info.get("m", 0)),
                "active": info.get("a", "0") == "1",
                "accel_x_g": int(info.get("ax", "0")) / 1000.0,
                "accel_y_g": int(info.get("ay", "0")) / 1000.0,
                "accel_z_g": int(info.get("az", "0")) / 1000.0,
                "gyro_x_dps": int(info.get("gx", "0")) / 100.0,
                "gyro_y_dps": int(info.get("gy", "0")) / 100.0,
                "gyro_z_dps": int(info.get("gz", "0")) / 100.0,
                "roll_deg": int(info.get("ro", "0")) / 100.0,
                "pitch_deg": int(info.get("pi", "0")) / 100.0,
            }
            self.yaw_dbg = dbg
            self.yaw_dbg_updated_at = time.time()
            self.yaw_dbg_writer.writerow(
                [
                    datetime.now().isoformat(timespec="milliseconds"),
                    f"{dbg['target_deg']:.2f}",
                    f"{dbg['yaw_deg']:.2f}",
                    f"{dbg['error_deg']:.2f}",
                    dbg["yaw_cmd_permille"],
                    dbg["correct_dir"],
                    dbg["turn_will"],
                    dbg["motion_mode"],
                    int(dbg["active"]),
                    f"{dbg['accel_x_g']:.3f}",
                    f"{dbg['accel_y_g']:.3f}",
                    f"{dbg['accel_z_g']:.3f}",
                    f"{dbg['gyro_x_dps']:.2f}",
                    f"{dbg['gyro_y_dps']:.2f}",
                    f"{dbg['gyro_z_dps']:.2f}",
                    f"{dbg['roll_deg']:.2f}",
                    f"{dbg['pitch_deg']:.2f}",
                    self.motor_pwm[4],
                    self.motor_pwm[5],
                    self.motor_pwm[6],
                    self.motor_pwm[7],
                ]
            )
            self.yaw_dbg_log.flush()
        except (ValueError, KeyError, IndexError):
            pass

    def _handle_telemetry(self, telemetry: Telemetry) -> None:
        self.latest_telemetry = telemetry
        names = status_text(telemetry.status_flags)
        self.log_writer.writerow(
            [
                datetime.fromtimestamp(telemetry.received_at).isoformat(timespec="milliseconds"),
                telemetry.uptime_ms,
                f"{telemetry.depth_mm / 1000.0:.3f}",
                f"{telemetry.roll_cdeg / 100.0:.2f}",
                f"{telemetry.pitch_cdeg / 100.0:.2f}",
                f"{telemetry.yaw_cdeg / 100.0:.2f}",
                f"0x{telemetry.status_flags:04X}",
                names,
                telemetry.sequence,
                telemetry.last_command_sequence,
            ]
        )
        self.log_stream.flush()
        if self.show_live:
            print(
                "\r"
                f"depth={telemetry.depth_mm / 1000.0:6.3f} m  "
                f"roll={telemetry.roll_cdeg / 100.0:7.2f}  "
                f"pitch={telemetry.pitch_cdeg / 100.0:7.2f}  "
                f"yaw={telemetry.yaw_cdeg / 100.0:7.2f}  "
                f"status=0x{telemetry.status_flags:04X}",
                end="",
                flush=True,
            )


def bounded_axis(value: str) -> int:
    result = int(value)
    if not -1000 <= result <= 1000:
        raise ValueError("axis command must be between -1000 and +1000")
    return result


def print_help() -> None:
    print(
        """
Commands:
  status             show current command and latest telemetry
  watch on|off       enable/disable the live telemetry line
  ping               test the HC-06 link
  clear              clear Emergency Stop, remaining disarmed
  arm                request arm (needed before depth hold can move thrusters)
  disarm             clear arm and motion commands
  estop              Emergency Stop and neutral commands
  depth <metres>     set depth target and enable depth hold on vertical motors
  hold on|off        enable/disable depth hold
  surge <value>      currently ignored in depth-commissioning firmware
  sway <value>       currently ignored in depth-commissioning firmware
  heave <value>      ignored while depth hold is on
  yaw <value>        currently ignored in depth-commissioning firmware
  m1+ .. m8+         pulse one motor forward for mapping check
  m1- .. m8-         pulse one motor reverse for mapping check
  s1- .. s8-         reverse one motor sign (m1..m4 vertical, m5..m8 horizontal)
  s1+ .. s8+         restore that motor sign to normal
  pid                read live depth-hold PID gains (classic floats)
  pid <kp> <ki> <kd> set classic PID gains (e.g. 0.2 0.0 0.0, max 50)
  rise on|off        open-loop: all 4 verticals push ROV UP (lift test)
  dive on|off        open-loop: all 4 verticals push ROV DOWN
  vstop              stop rise/dive open-loop (same as rise off)
  forward on|off     open-loop surge forward (can drift; needs arm)
  backward on|off    open-loop surge backward (can drift; needs arm)
  cruise on|off      after depth settles (if hold on), lock yaw + surge fwd
  cruiseback on|off  same; reverse surge (waits for depth if hold on)
  yawhold on|off     yaw PID only (no surge) — twist hull by hand to tune
  yaw180             in-place 180 turn using mag yaw PID (needs arm + YAW_VALID)
  left [deg]         in-place turn LEFT (default 90 deg, closed loop on mag yaw)
  right [deg]        in-place turn RIGHT (default 90 deg)
  strafe left|right  open-loop sideways thrust; 'strafe off' stops
  yawdir +|-         flip heading polarity if turns go the wrong way / time out
  mstop              stop forward/backward/yaw/strafe motion
  yawpid             read yaw PID gains
  yawpid <kp> <ki> <kd>  set yaw PID (classic floats, max 50)
  neutral            zero all manual axes
  up                 request STM32 ROM bootloader over HC-06, then close console
  help               show this list
  quit               send Emergency Stop and exit
""".strip()
    )


def handle_command(console: RovConsole, line: str) -> str:
    """Run one console/GUI command line. Returns "quit" to end the session."""
    words = line.split()
    command = words[0].lower()

    try:
        if command == "help":
            print_help()
        elif command == "status":
            print(f"Command: {console.get_command()}")
            telemetry = console.latest_telemetry
            if telemetry is None:
                print("Telemetry: not received yet")
            else:
                print(
                    f"Telemetry: depth={telemetry.depth_mm / 1000:.3f} m, "
                    f"roll={telemetry.roll_cdeg / 100:.2f}, "
                    f"pitch={telemetry.pitch_cdeg / 100:.2f}, "
                    f"yaw={telemetry.yaw_cdeg / 100:.2f}, "
                    f"flags={status_text(telemetry.status_flags)}"
                )
        elif command == "watch" and len(words) == 2:
            if words[1].lower() not in ("on", "off"):
                raise ValueError("use 'watch on' or 'watch off'")
            console.show_live = words[1].lower() == "on"
            if console.show_live:
                print(
                    "Live telemetry enabled. You should see a updating depth/roll/pitch/yaw line. "
                    "If nothing appears after ~2 s, the HC-06 link is not delivering binary telemetry "
                    "(check COM port, parity=even, STM32 powered, and that the GUI is NOT also open)."
                )
                telemetry = console.latest_telemetry
                if telemetry is None:
                    print("No telemetry frame received yet.")
                else:
                    print(
                        f"Latest: depth={telemetry.depth_mm/1000:.3f} m  "
                        f"yaw={telemetry.yaw_cdeg/100:.1f}  "
                        f"flags={status_text(telemetry.status_flags)}"
                    )
            else:
                print("Live telemetry disabled.")
        elif command == "ping":
            console.send_ascii("PING")
        elif command == "clear":
            console.update_command(emergency_stop=False, armed=False)
            print("Emergency Stop cleared; ROV remains disarmed.")
        elif command == "arm":
            state = console.get_command()
            if state.emergency_stop:
                print("Run 'clear' before 'arm'.")
            else:
                console.update_command(armed=True)
                print(
                    "Arm requested. Motors can move when a mode is active "
                    "(yawhold / cruise / depth / m1+ ...)."
                )
        elif command == "disarm":
            console.update_command(
                armed=False, surge=0, sway=0, heave=0, yaw=0
            )
        elif command == "estop":
            console.send_ascii("VSTOP")
            console.send_ascii("MSTOP")
            console.update_command(
                emergency_stop=True,
                armed=False,
                depth_hold=False,
                surge=0,
                sway=0,
                heave=0,
                yaw=0,
            )
            print("Emergency Stop sent (VSTOP+MSTOP).")
        elif command == "depth" and len(words) == 2:
            depth_m = float(words[1])
            if not 0.0 <= depth_m <= 5.0:
                raise ValueError("depth must be between 0.0 and 5.0 metres")
            console.update_command(
                depth_mm=round(depth_m * 1000.0), depth_hold=True
            )
            print(f"Depth target set to {depth_m:.3f} m.")
        elif command == "hold" and len(words) == 2:
            if words[1].lower() not in ("on", "off"):
                raise ValueError("use 'hold on' or 'hold off'")
            console.update_command(depth_hold=words[1].lower() == "on")
        elif command in ("surge", "sway", "heave", "yaw") and len(words) == 2:
            console.update_command(**{command: bounded_axis(words[1])})
        elif command == "neutral":
            console.update_command(surge=0, sway=0, heave=0, yaw=0)
        elif (
            len(command) == 3
            and command[0] == "m"
            and command[1] in "12345678"
            and command[2] in "+-"
        ):
            # Firmware expects ASCII like M3+ / M3-
            console.send_ascii(command.upper())
            print(
                f"Motor pulse queued: {command.upper()} "
                "(watch which physical thruster moves for ~2.5 s)"
            )
        elif (
            len(command) == 3
            and command[0] == "s"
            and command[1] in "12345678"
            and command[2] in "+-"
        ):
            # Firmware expects ASCII like S2- / S2+
            console.send_ascii(command.upper())
            print(
                f"Sent {command.upper()} to STM32 — wait for MSIGN{command[1]}{command[2]}. "
                "Do not type the MSIGN reply; only use s1-..s8- / s1+..s8+. "
                "Then recheck with m2+ (resets on reboot)."
            )
        elif command == "pid":
            if len(words) == 1:
                console.send_ascii("PID")
                print(
                    "Requested live PID gains; wait for STM32: "
                    "PID <kp> <ki> <kd> (classic floats)"
                )
            elif len(words) == 4:
                kp = float(words[1])
                ki = float(words[2])
                kd = float(words[3])
                for name, value in (("kp", kp), ("ki", ki), ("kd", kd)):
                    if not 0.0 <= value <= 50.0:
                        raise ValueError(f"{name} must be between 0 and 50")
                console.send_ascii(f"PID {kp} {ki} {kd}")
                print(
                    f"Sent PID {kp} {ki} {kd} — classic gains like bare-metal. "
                    "Applies live; reverts to app_mode.h on reboot."
                )
            else:
                raise ValueError("use 'pid' or 'pid <kp> <ki> <kd>'")
        elif command == "rise":
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'rise on' or 'rise off'")
            if words[1].lower() == "on":
                console.update_command(
                    depth_hold=False, heave=0, surge=0, sway=0, yaw=0
                )
                console.send_ascii("RISE")
                print(
                    "RISE ON — all 4 verticals full UP (open-loop). "
                    "Watch if the ROV actually lifts. 'rise off' or 'estop' to stop."
                )
            else:
                console.send_ascii("VSTOP")
                print("RISE/DIVE stopped (VSTOP).")
        elif command == "dive":
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'dive on' or 'dive off'")
            if words[1].lower() == "on":
                console.update_command(
                    depth_hold=False, heave=0, surge=0, sway=0, yaw=0
                )
                console.send_ascii("DIVE")
                print(
                    "DIVE ON — all 4 verticals full DOWN (open-loop). "
                    "'dive off' or 'estop' to stop."
                )
            else:
                console.send_ascii("VSTOP")
                print("RISE/DIVE stopped (VSTOP).")
        elif command == "vstop":
            console.send_ascii("VSTOP")
            print("RISE/DIVE stopped (VSTOP).")
        elif command in ("forward", "fwd"):
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'forward on' or 'forward off'")
            if words[1].lower() == "on":
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before forward.")
                else:
                    console.send_ascii("FWD")
                    print(
                        "FORWARD ON — open-loop surge (may drift). "
                        "Use 'cruise on' for a straight line with yaw PID."
                    )
            else:
                console.send_ascii("MSTOP")
                print("Motion stopped (MSTOP).")
        elif command in ("backward", "back"):
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'backward on' or 'backward off'")
            if words[1].lower() == "on":
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before backward.")
                else:
                    console.send_ascii("BACK")
                    print(
                        "BACKWARD ON — open-loop surge (may drift). "
                        "Use 'cruiseback on' for a straight line with yaw PID."
                    )
            else:
                console.send_ascii("MSTOP")
                print("Motion stopped (MSTOP).")
        elif command == "cruise":
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'cruise on' or 'cruise off'")
            if words[1].lower() == "on":
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before cruise.")
                else:
                    console.send_ascii("CRUISE")
                    print(
                        "CRUISE ON — forward + yaw PID heading lock (no depth needed). "
                        "If it drifts left/right, motors correct to stay straight. "
                        "'cruise off' / mstop to stop. Needs YAW_VALID."
                    )
            else:
                console.send_ascii("MSTOP")
                print("Motion stopped (MSTOP).")
        elif command == "cruiseback":
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'cruiseback on' or 'cruiseback off'")
            if words[1].lower() == "on":
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before cruiseback.")
                else:
                    console.send_ascii("CRUISEBACK")
                    print(
                        "CRUISEBACK ON — backward + yaw PID heading lock (no depth needed). "
                        "'cruiseback off' / mstop to stop. Needs YAW_VALID."
                    )
            else:
                console.send_ascii("MSTOP")
                print("Motion stopped (MSTOP).")
        elif command in ("yawhold", "heading"):
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'yawhold on' or 'yawhold off'")
            if words[1].lower() == "on":
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before yawhold.")
                else:
                    console.send_ascii("YAWHOLD")
                    print(
                        "YAWHOLD ON — locks current mag heading (no forward thrust). "
                        "Twist the ROV left/right by hand and watch M5–M8 fight the twist "
                        "in the GUI (like early depth PID). Tune with yawpid / yawdir. "
                        "'yawhold off' / mstop to stop. Needs YAW_VALID."
                    )
            else:
                console.send_ascii("MSTOP")
                print("Motion stopped (MSTOP).")
        elif command == "yaw180":
            state = console.get_command()
            if state.emergency_stop or (not state.armed):
                print("Run 'clear' then 'arm' before yaw180.")
            else:
                console.send_ascii("YAW180")
                print(
                    "YAW180 started — spins in place using mag yaw PID. "
                    "Wait for STM32: YAW DONE (or YAW TIMEOUT / mstop)."
                )
        elif command in ("left", "right"):
            state = console.get_command()
            if state.emergency_stop or (not state.armed):
                print(f"Run 'clear' then 'arm' before {command}.")
            else:
                degrees = 90.0
                if len(words) == 2:
                    degrees = float(words[1])
                elif len(words) > 2:
                    raise ValueError(f"use '{command}' or '{command} <degrees>'")
                if not 1.0 <= degrees <= 180.0:
                    raise ValueError("degrees must be between 1 and 180")
                console.send_ascii(f"{command.upper()} {degrees:g}")
                print(
                    f"{command.upper()} {degrees:g} deg started - in-place yaw turn "
                    "using mag yaw PID. Wait for STM32: YAW DONE (or YAW TIMEOUT / mstop)."
                )
        elif command == "strafe":
            if len(words) != 2 or words[1].lower() not in ("left", "right", "off"):
                raise ValueError("use 'strafe left', 'strafe right' or 'strafe off'")
            side = words[1].lower()
            if side == "off":
                console.send_ascii("MSTOP")
                print("Motion stopped (MSTOP).")
            else:
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before strafe.")
                else:
                    console.send_ascii("SLEFT" if side == "left" else "SRIGHT")
                    print(f"STRAFE {side.upper()} - sideways thrust. 'strafe off' / mstop to stop.")
        elif command == "yawdir":
            if len(words) != 2 or words[1] not in ("+", "-"):
                raise ValueError("use 'yawdir +' or 'yawdir -'")
            console.send_ascii(f"YAWDIR{words[1]}")
            print(
                f"Yaw heading polarity {words[1]} (live). Use '-' if turns spin the "
                "wrong way or end in YAW TIMEOUT."
            )
        elif command == "mstop":
            console.send_ascii("MSTOP")
            print("Motion stopped (MSTOP).")
        elif command == "yawpid":
            if len(words) == 1:
                console.send_ascii("YAWPID")
                print("Requested yaw PID gains; wait for STM32: YAWPID <kp> <ki> <kd>")
            elif len(words) == 4:
                kp = float(words[1])
                ki = float(words[2])
                kd = float(words[3])
                for name, value in (("kp", kp), ("ki", ki), ("kd", kd)):
                    if not 0.0 <= value <= 50.0:
                        raise ValueError(f"{name} must be between 0 and 50")
                console.send_ascii(f"YAWPID {kp} {ki} {kd}")
                print(
                    f"Sent YAWPID {kp} {ki} {kd} — classic yaw gains. "
                    "Applies live; reverts on reboot."
                )
            else:
                raise ValueError("use 'yawpid' or 'yawpid <kp> <ki> <kd>'")
        elif command == "up":
            confirmation = input("Type BOOT to enter the STM32 bootloader: ")
            if confirmation == "BOOT":
                console.stop()
                console.send_ascii("UP")
                time.sleep(0.5)
                return "quit"
        elif command in ("quit", "exit"):
            return "quit"
        else:
            print("Unknown command. Type 'help'.")
    except ValueError as error:
        print(f"Invalid value: {error}")
    return "ok"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Control and monitor the ROV over the sealed-hull HC-06 link."
    )
    parser.add_argument("port", help="Paired Bluetooth serial port, for example COM7")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument(
        "--parity", choices=("even", "none"), default="even",
        help="USART1 firmware currently uses even parity",
    )
    parser.add_argument("--log", type=Path)
    args = parser.parse_args()

    parity = serial.PARITY_EVEN if args.parity == "even" else serial.PARITY_NONE
    log_path = args.log or Path(
        f"rov_telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    )

    try:
        uart = serial.Serial(
            args.port,
            args.baud,
            bytesize=serial.EIGHTBITS,
            parity=parity,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
            write_timeout=1.0,
        )
    except serial.SerialException as error:
        print(f"Cannot open Bluetooth port {args.port}: {error}")
        return 2

    console = RovConsole(uart, log_path)
    console.start()
    print(f"Connected to HC-06 on {args.port} at {args.baud}, parity={args.parity}")
    print("Starting in EMERGENCY STOP. Current firmware is neutral-only.")
    print(f"Telemetry log: {log_path.resolve()}")
    print_help()

    try:
        while console.running.is_set():
            line = input("\nrov> ").strip()
            if not line:
                continue
            if handle_command(console, line) == "quit":
                break
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        console.stop()
        uart.close()
        print(f"Emergency Stop sent. Log saved to {log_path.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
