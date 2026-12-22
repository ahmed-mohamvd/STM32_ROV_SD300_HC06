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


# Telemetry older than this means the link cannot be trusted.
TELEMETRY_STALE_S = 2.0
# Telemetry uptime lagging the host clock by more than this, for this long,
# means the STM32 restarted (short lags are only Bluetooth buffering).
REBOOT_TOLERANCE_S = 3.0
REOPEN_PERIOD_S = 1.0


class LinkDownError(Exception):
    """A command could not be delivered to the ROV."""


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
        # Keep the interactive prompt readable. Live print is off by default;
        # CSV still records everything. Use "watch on" / "quiet off" if needed.
        self.show_live = False
        self.print_ascii = False
        # Latest motor report from the STM32 ("MOT" lines), used by the GUI.
        self.motor_pwm = [1500] * 8
        self.motion_mode = 0
        self.vertical_mode = 0
        self.motor_updated_at = 0.0
        # Latest yaw-hold debug from STM32 ("YAWDBG" lines).
        self.yaw_dbg: dict | None = None
        self.yaw_dbg_updated_at = 0.0
        self.depth_dbg: dict | None = None
        self.depth_dbg_updated_at = 0.0
        self.ascii_log: deque = deque(maxlen=200)
        self.yaw_dbg_log_path = log_path.with_name(
            log_path.stem.replace("rov_telemetry", "yaw_debug") + ".csv"
            if "rov_telemetry" in log_path.stem
            else log_path.stem + "_yaw_debug.csv"
        )
        self.depth_dbg_log_path = log_path.with_name(
            log_path.stem.replace("rov_telemetry", "depth_debug") + ".csv"
            if "rov_telemetry" in log_path.stem
            else log_path.stem + "_depth_debug.csv"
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
        self.depth_dbg_log = self.depth_dbg_log_path.open(
            "w", newline="", encoding="utf-8"
        )
        self.depth_dbg_writer = csv.writer(self.depth_dbg_log)
        self.depth_dbg_writer.writerow(
            [
                "host_time",
                "depth_set_m",
                "depth_m",
                "depth_error_m",
                "heave_permille",
                "active",
                "m1",
                "m2",
                "m3",
                "m4",
            ]
        )
        # Bluetooth link supervision (see _service_link).
        self.on_notice = print
        self.started_at = time.time()
        self.estop_at = self.started_at
        self.io_down = False
        self.io_error = ""
        self.needs_reopen = False
        self.write_failures = 0
        self.last_reopen = 0.0
        # While True, "armed + depth hold" frames are withheld until telemetry
        # proves the ROV did not restart during the outage.
        self.resync = False
        self.rebooted = False
        self.boot_epoch: float | None = None
        self.epoch_mismatch_since: float | None = None
        self.pending_stops: list[str] = []
        self.rx_lock = threading.Lock()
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
                "depth_set_m",
                "depth_error_m",
                "heave_permille",
                "roll_deg",
                "pitch_deg",
                "yaw_deg",
                "yaw_target_deg",
                "yaw_error_deg",
                "yaw_cmd_permille",
                "status_hex",
                "status_names",
                "telemetry_sequence",
                "last_command_sequence",
            ]
        )

    def start(self) -> None:
        self.reader_thread.start()
        self.sender_thread.start()

    def stop(self) -> bool:
        """Send Emergency Stop and close. False if it could not be sent."""
        if self.stopped:
            return True
        self.stopped = True
        self.latch_estop()
        delivered = False
        for _ in range(3):
            delivered = self._send_current_command() or delivered
            time.sleep(0.05)
        self.running.clear()
        self.reader_thread.join(timeout=1.0)
        self.sender_thread.join(timeout=1.0)
        self.log_stream.flush()
        self.log_stream.close()
        self.yaw_dbg_log.flush()
        self.yaw_dbg_log.close()
        self.depth_dbg_log.flush()
        self.depth_dbg_log.close()
        return delivered

    def latch_estop(self) -> None:
        """Set E-Stop in the repeated command state. Never blocks on I/O."""
        self.estop_at = time.time()
        self.update_command(
            emergency_stop=True,
            armed=False,
            depth_hold=False,
            surge=0,
            sway=0,
            heave=0,
            yaw=0,
        )

    def update_command(self, **changes: object) -> None:
        with self.state_lock:
            self.command = replace(self.command, **changes)

    def get_command(self) -> CommandState:
        with self.state_lock:
            return self.command

    def block_reason(self) -> str | None:
        """Why commands that start something must be refused, or None."""
        if self.io_down:
            return "Bluetooth link is down"
        if self.resync:
            return "no fresh telemetry from the ROV"
        return None

    def _mark_down(self, error: object) -> None:
        self.io_error = str(error)
        self.resync = True
        if not self.io_down:
            self.io_down = True
            self.on_notice(
                f"BLUETOOTH DOWN: {error}. Commands are NOT reaching the ROV. "
                "Reconnecting..."
            )

    def _write_locked(self, data: bytes) -> bool:
        """Write with tx_lock held. Records link up/down; never raises."""
        try:
            count = self.uart.write(data)
            if count is not None and count != len(data):
                raise serial.SerialTimeoutException("short write")
        except (serial.SerialException, OSError, TypeError, AttributeError) as error:
            self.write_failures += 1
            if (
                not isinstance(error, serial.SerialTimeoutException)
                or self.write_failures >= 3
            ):
                self.needs_reopen = True
            self._mark_down(error)
            return False
        self.write_failures = 0
        if self.io_down and not self.needs_reopen:
            self.io_down = False
            self.io_error = ""
            self.on_notice("Bluetooth link is back.")
        return True

    def _flush_stops_locked(self) -> bool:
        while self.pending_stops:
            if not self._write_locked((self.pending_stops[0] + "\n").encode("ascii")):
                return False
            self.pending_stops.pop(0)
        return True

    def send_ascii(self, command: str) -> None:
        with self.tx_lock:
            if (
                self.io_down
                or not self._flush_stops_locked()
                or not self._write_locked((command.strip() + "\n").encode("ascii"))
            ):
                raise LinkDownError(self.io_error or "Bluetooth link is down")

    def send_stop(self, *commands: str) -> bool:
        """Send stop lines now, or queue them for when the link returns."""
        with self.tx_lock:
            for command in commands:
                if command not in self.pending_stops:
                    self.pending_stops.append(command)
            return not self.io_down and self._flush_stops_locked()

    def _reopen(self) -> bool:
        """Close and reopen the COM port (sender thread only)."""
        self.last_reopen = time.monotonic()
        got_rx = self.rx_lock.acquire(timeout=2.0)
        try:
            with self.tx_lock:
                try:
                    self.uart.close()
                except Exception:  # a dead port may fail to close
                    pass
                try:
                    self.uart.open()
                except (serial.SerialException, OSError) as error:
                    self.io_error = str(error)
                    return False
                self.needs_reopen = False
                self.write_failures = 0
                return True
        finally:
            if got_rx:
                self.rx_lock.release()

    def _service_link(self) -> None:
        """One sender tick: recover the link if needed, then send the state."""
        telemetry = self.latest_telemetry
        if (
            telemetry is not None
            and time.time() - telemetry.received_at > TELEMETRY_STALE_S
        ):
            self.resync = True
        if self.needs_reopen:
            if time.monotonic() - self.last_reopen < REOPEN_PERIOD_S:
                return
            if not self._reopen():
                return
        with self.tx_lock:
            if not self._flush_stops_locked():
                return
        state = self.get_command()
        if self.resync and state.armed and state.depth_hold:
            # The ROV keeps a running mission by itself, so waiting is safe;
            # re-arming a freshly restarted ROV is not.
            if self.io_down:
                with self.tx_lock:
                    self._write_locked(b"PING\n")
            return
        self._send_current_command()

    def _check_reboot(self, telemetry: Telemetry) -> None:
        """Clear resync, or set E-Stop if the STM32 restarted."""
        previous = self.latest_telemetry
        epoch = telemetry.received_at - telemetry.uptime_ms / 1000.0
        if previous is None or self.boot_epoch is None:
            self.boot_epoch = epoch
            self.resync = False
            return
        rebooted = telemetry.uptime_ms < previous.uptime_ms
        if not rebooted and epoch - self.boot_epoch > REBOOT_TOLERANCE_S:
            if self.epoch_mismatch_since is None:
                self.epoch_mismatch_since = telemetry.received_at
            if telemetry.received_at - self.epoch_mismatch_since < REBOOT_TOLERANCE_S:
                self.resync = True
                return
            rebooted = True
        self.epoch_mismatch_since = None
        self.boot_epoch = epoch
        if rebooted:
            self.latch_estop()
            self.rebooted = True
            self.on_notice(
                "ROV RESTARTED: E-STOP set, so it does not move by itself. "
                "PID and other live settings are back to defaults."
            )
        self.resync = False

    def _send_current_command(self) -> bool:
        with self.state_lock:
            state = self.command
            sequence = self.sequence
            self.sequence = (self.sequence + 1) & 0xFF
        frame = build_command_frame(state, sequence)
        with self.tx_lock:
            return self._write_locked(frame)

    def _sender_loop(self) -> None:
        next_send = time.monotonic()
        while self.running.is_set():
            try:
                self._service_link()
            except Exception as error:  # this thread must never die
                self.on_notice(f"Sender error (continuing): {error!r}")
            # Do not send a burst to catch up after an outage.
            next_send = max(next_send + 0.10, time.monotonic())
            time.sleep(max(0.0, next_send - time.monotonic()))
            if self.io_down:
                time.sleep(0.10)

    def _reader_loop(self) -> None:
        buffer = bytearray()
        while self.running.is_set():
            if self.needs_reopen:
                buffer.clear()
                time.sleep(0.05)
                continue
            try:
                with self.rx_lock:
                    chunk = self.uart.read(max(1, self.uart.in_waiting))
            except Exception as error:  # the sender thread reopens the port
                if self.running.is_set():
                    self.needs_reopen = True
                    self._mark_down(error)
                continue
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
            if line.startswith("DEPTHDBG "):
                self._parse_depth_dbg_line(line)
                continue
            self.ascii_log.append((time.time(), line))
            # Replies you asked for are always shown, even with quiet on.
            if self.print_ascii or line.startswith(
                ("PID ", "DTUNE", "DSTAT", "FW ", "PONG", "UNKNOWN", "RESETTING",
                 "OMNI ")
            ) or line.endswith((" ON", " BAD", " BUSY")):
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

    def _parse_depth_dbg_line(self, line: str) -> None:
        try:
            info = dict(p.split("=", 1) for p in line[9:].split() if "=" in p)
            dbg = {
                "depth_set_m": int(info["s"]) / 1000.0,
                "depth_m": int(info["m"]) / 1000.0,
                "depth_error_m": int(info["e"]) / 1000.0,
                "heave_permille": int(info["h"]),
                "active": info.get("a", "0") == "1",
            }
            self.depth_dbg = dbg
            self.depth_dbg_updated_at = time.time()
            self.depth_dbg_writer.writerow(
                [
                    datetime.now().isoformat(timespec="milliseconds"),
                    f"{dbg['depth_set_m']:.3f}",
                    f"{dbg['depth_m']:.3f}",
                    f"{dbg['depth_error_m']:.3f}",
                    dbg["heave_permille"],
                    int(dbg["active"]),
                    self.motor_pwm[0],
                    self.motor_pwm[1],
                    self.motor_pwm[2],
                    self.motor_pwm[3],
                ]
            )
            self.depth_dbg_log.flush()
        except (ValueError, KeyError, IndexError):
            pass

    def _handle_telemetry(self, telemetry: Telemetry) -> None:
        self._check_reboot(telemetry)
        self.latest_telemetry = telemetry
        names = status_text(telemetry.status_flags)
        depth_dbg = self.depth_dbg
        yaw_dbg = self.yaw_dbg
        self.log_writer.writerow(
            [
                datetime.fromtimestamp(telemetry.received_at).isoformat(timespec="milliseconds"),
                telemetry.uptime_ms,
                f"{telemetry.depth_mm / 1000.0:.3f}",
                f"{depth_dbg['depth_set_m']:.3f}" if depth_dbg else "",
                f"{depth_dbg['depth_error_m']:.3f}" if depth_dbg else "",
                depth_dbg["heave_permille"] if depth_dbg else "",
                f"{telemetry.roll_cdeg / 100.0:.2f}",
                f"{telemetry.pitch_cdeg / 100.0:.2f}",
                f"{telemetry.yaw_cdeg / 100.0:.2f}",
                f"{yaw_dbg['target_deg']:.2f}" if yaw_dbg else "",
                f"{yaw_dbg['error_deg']:.2f}" if yaw_dbg else "",
                yaw_dbg["yaw_cmd_permille"] if yaw_dbg else "",
                f"0x{telemetry.status_flags:04X}",
                names,
                telemetry.sequence,
                telemetry.last_command_sequence,
            ]
        )
        self.log_stream.flush()
        if self.show_live:
            d_err = f"{depth_dbg['depth_error_m']:+.3f}" if depth_dbg else "n/a"
            y_err = f"{yaw_dbg['error_deg']:+.2f}" if yaw_dbg else "n/a"
            print(
                "\r"
                f"depth={telemetry.depth_mm / 1000.0:6.3f} m  "
                f"derr={d_err:>7}  "
                f"yaw={telemetry.yaw_cdeg / 100.0:7.2f}  "
                f"yerr={y_err:>7}  "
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
  quiet on|off       hide STM32 ascii spam (CSV still records). Default: on
  logs               print paths of telemetry / yaw / depth CSV logs
  ping               test the HC-06 link
  clear              clear Emergency Stop, remaining disarmed
  arm                request arm (needed before depth hold can move thrusters)
  disarm             disarm, turn depth hold off and stop rise/dive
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
  pid                read live depth-hold PID gains + DTUNE values
  pid <kp> <ki> <kd> set depth PID (default 2.0 0 0, max 50)
                     kp: 1.0 = 1 m error -> full 300 us; ki per m*s;
                     kd per m/s of vertical speed (braking)
  dtune              read depth hover / deadband / dive boost / rise boost
  dtune <hover> <deadband_m> <dive_boost_us> <rise_boost_us>
                     hover permille (-1000..1000, - = push UP; -350 = 105 us up)
                     deadband 0..0.5 m, boosts 0..300 us. Default after reboot:
                     dtune -350 0.04 40 120
  dstat              depth health since last arm / 'dstat clear': samples,
                     I2C errors, bus recoveries, frozen sensor, dropouts,
                     longest dropout, failsafe count/time, over-depth cutoffs,
                     max/min depth, last error code. Run after surfacing.
  dstat clear        reset those counters
  ver                show the flashed firmware version
  rise on|off        open-loop: all 4 verticals push ROV UP (lift test)
  dive on|off        open-loop: all 4 verticals push ROV DOWN
  vstop              stop rise/dive open-loop (same as rise off)
  forward on|off     open-loop surge forward (can drift; needs arm)
  backward on|off    open-loop surge backward (can drift; needs arm)
  cruise on|off      after depth settles (if hold on), lock yaw + surge fwd
  cruiseback on|off  same; reverse surge (waits for depth if hold on)
  startvideo <m> <s> video run: dive → latch yaw → cruise out → IMU 180 → return
                     (aliases: video, starsvideo). Needs clear/arm first.
  videohardcoded <m> <leg_s> <turn_s> [yaw_speed] [settle_s]
                     same path but timed open-loop right yaw (no IMU 180),
                     then settle, then latch NEW IMU heading for return.
                     aliases: video_hardcoded, videohc. yaw_speed default 250,
                     settle default 3 s.
  yawhold on|off     yaw PID only (no surge) — twist hull by hand to tune
  pitchhold on|off   pitch PID only (no surge/yaw) — tip nose, watch M1–M4
  yaw180             in-place 180 turn using IMU yaw PID (needs arm + YAW_VALID)
  left [deg]         in-place turn LEFT (default 90 deg, closed loop on IMU yaw)
  right [deg]        in-place turn RIGHT (default 90 deg)
  strafe left|right  open-loop sideways thrust; 'strafe off' stops
  omni <forward> <side> <turn> <seconds>
                     all directions at once, in % (-100..100), 0.5 to 60 s.
                     + = forward / right / turn right, - = the opposite.
                     turn 0 locks the heading. Depth hold keeps running and
                     the ROV stops the move by itself when the time is over.
                     omni 40 40 0 5 = diagonal forward-right for 5 s;
                     'omni off' stops early
  yawdir +|-         flip heading polarity if turns go the wrong way / time out
  pitchdir +|-       flip pitch polarity if nose fights the wrong way
  mstop              stop forward/backward/yaw/strafe/pitch motion
  yawpid             read yaw PID gains
  yawpid <kp> <ki> <kd>  set yaw PID (classic floats, max 50)
  pitchpid           read pitch PID gains (IMU level hold on verticals)
  pitchpid <kp> <ki> <kd>  set pitch PID (classic floats, max 50)
  neutral            zero all manual axes
  reset              restart the STM32 over Bluetooth (motors stop, E-Stop
                     set). Depth zero is re-taken at boot: ROV AT THE SURFACE.
                     Afterwards: clear, arm, set PID/dtune again.
  up                 request STM32 ROM bootloader over HC-06, then close console
  help               show this list
  quit               send Emergency Stop and exit
""".strip()
    )


STOP_WORDS = {
    "help", "status", "watch", "quiet", "logs", "disarm", "estop", "vstop",
    "mstop", "neutral", "up", "quit", "exit",
}


def print_stop_result(sent: bool, text: str) -> None:
    if sent:
        print(text)
    else:
        print(
            "NOT SENT YET: Bluetooth is down. The stop will be sent when the link "
            "returns. The ROV may still be running: use the kill switch."
        )


def handle_command(console: RovConsole, line: str) -> str:
    """Run one console/GUI command line. Returns "quit" to end the session."""
    words = line.split()
    command = words[0].lower()

    # Never queue something that starts motion while the link is uncertain.
    is_stop = command in STOP_WORDS or (len(words) == 2 and words[1].lower() == "off")
    reason = console.block_reason()
    if reason and not is_stop:
        print(f"NOT SENT ({line}): {reason}.")
        return "ok"

    try:
        if command == "help":
            print_help()
        elif command == "status":
            console.send_ascii("VER")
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
                    "Live telemetry enabled (depth + depth_err + yaw + yaw_err). "
                    "CSV keeps recording either way."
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
                print("Live telemetry line disabled (CSV still recording).")
        elif command == "quiet" and len(words) == 2:
            if words[1].lower() not in ("on", "off"):
                raise ValueError("use 'quiet on' or 'quiet off'")
            console.print_ascii = words[1].lower() == "off"
            print(
                "STM32 ascii print "
                + ("hidden" if not console.print_ascii else "shown")
                + ". CSV logs keep recording."
            )
        elif command == "logs":
            print(f"Telemetry: {console.log_path.resolve()}")
            print(f"Yaw debug: {console.yaw_dbg_log_path.resolve()}")
            print(f"Depth debug: {console.depth_dbg_log_path.resolve()}")
        elif command == "ping":
            console.send_ascii("PING")
        elif command == "clear":
            console.update_command(
                emergency_stop=False, armed=False, depth_hold=False
            )
            console.rebooted = False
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
                armed=False, depth_hold=False, surge=0, sway=0, heave=0, yaw=0
            )
            print_stop_result(
                console.send_stop("VSTOP"),
                "Disarmed: depth hold off, rise/dive stopped.",
            )
        elif command == "estop":
            # State first: the sender repeats it even if these lines fail.
            console.latch_estop()
            print_stop_result(
                console.send_stop("VSTOP", "MSTOP"),
                "Emergency Stop sent (VSTOP+MSTOP).",
            )
        elif command == "depth" and len(words) == 2:
            depth_m = float(words[1])
            if not 0.0 <= depth_m <= 5.0:
                raise ValueError("depth must be between 0.0 and 5.0 metres")
            # Rise/dive overrides depth hold in the firmware: cancel it first.
            console.send_ascii("VSTOP")
            console.update_command(
                depth_mm=round(depth_m * 1000.0), depth_hold=True
            )
            print(f"Depth target set to {depth_m:.3f} m.")
        elif command == "hold" and len(words) == 2:
            if words[1].lower() not in ("on", "off"):
                raise ValueError("use 'hold on' or 'hold off'")
            if words[1].lower() == "on":
                console.send_ascii("VSTOP")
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
                    "PID <kp> <ki> <kd> then DTUNE h= db= dive= rise= and FW ..."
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
        elif command == "dtune":
            if len(words) == 1:
                console.send_ascii("DTUNE")
                print(
                    "Requested depth tuning; wait for STM32: "
                    "DTUNE h= db= dive= rise="
                )
            elif len(words) == 5:
                values = [float(w) for w in words[1:]]
                limits = [
                    ("hover", -1000.0, 1000.0),
                    ("deadband_m", 0.0, 0.5),
                    ("dive_boost_us", 0.0, 300.0),
                    ("rise_boost_us", 0.0, 300.0),
                ]
                for value, (name, low, high) in zip(values, limits):
                    if not low <= value <= high:
                        raise ValueError(f"{name} must be between {low:g} and {high:g}")
                text = " ".join(f"{v:.3f}".rstrip("0").rstrip(".") for v in values)
                console.send_ascii(f"DTUNE {text}")
                print(
                    f"Sent DTUNE {text} — applies live; reverts to app_mode.h "
                    "on reboot."
                )
            else:
                raise ValueError(
                    "use 'dtune' or 'dtune <hover> <deadband_m> "
                    "<dive_boost_us> <rise_boost_us>'"
                )
        elif command == "dstat":
            if len(words) == 2 and words[1].lower() == "clear":
                console.send_ascii("DSTAT CLEAR")
                print("Depth stats cleared on the STM32.")
            elif len(words) == 1:
                console.send_ascii("DSTAT")
                print("Requested depth stats; wait for STM32: FW ... / DSTAT ...")
            else:
                raise ValueError("use 'dstat' or 'dstat clear'")
        elif command == "reset":
            # Stop everything first; the reboot also re-latches E-Stop here.
            console.latch_estop()
            console.send_ascii("RESET")
            print(
                "Sent RESET - STM32 restarts in ~0.1 s (wait for RESETTING / "
                "ROV RESTARTED). Depth zero is taken at boot: do this only at "
                "the surface. Then clear, arm and set PID/dtune again."
            )
        elif command == "ver":
            console.send_ascii("VER")
            print("Requested firmware version; wait for STM32: FW ...")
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
                print_stop_result(
                    console.send_stop("VSTOP"), "RISE/DIVE stopped (VSTOP)."
                )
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
                print_stop_result(
                    console.send_stop("VSTOP"), "RISE/DIVE stopped (VSTOP)."
                )
        elif command == "vstop":
            print_stop_result(
                console.send_stop("VSTOP"), "RISE/DIVE stopped (VSTOP)."
            )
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
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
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
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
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
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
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
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
        elif command in ("startvideo", "video", "starsvideo"):
            if len(words) != 3:
                raise ValueError(
                    "use 'startvideo <depth_m> <time_s>' "
                    "(aliases: video, starsvideo)"
                )
            depth_m = float(words[1])
            time_s = float(words[2])
            if not 0.0 <= depth_m <= 5.0:
                raise ValueError("depth must be between 0.0 and 5.0 metres")
            if not 3.0 <= time_s <= 300.0:
                raise ValueError("time must be between 3 and 300 seconds")
            state = console.get_command()
            if state.emergency_stop or (not state.armed):
                print("Run 'clear' then 'arm' before startvideo.")
            else:
                console.send_ascii(f"STARTVIDEO {depth_m:g} {time_s:g}")
                console.update_command(
                    depth_mm=round(depth_m * 1000.0), depth_hold=True
                )
                print(
                    f"STARTVIDEO depth={depth_m:.3f} m  leg={time_s:g} s — "
                    "dive → latch IMU yaw → cruise out → IMU 180° → cruise back. "
                    "STM32: VIDEO START / OUT / TURN / RETURN / DONE. "
                    "Stop with mstop / estop."
                )
        elif command in ("videohardcoded", "video_hardcoded", "videohc"):
            if len(words) not in (4, 5, 6):
                raise ValueError(
                    "use 'videohardcoded <depth_m> <leg_s> <turn_s> "
                    "[yaw_speed] [settle_s]' "
                    "(aliases: video_hardcoded, videohc)"
                )
            depth_m = float(words[1])
            leg_s = float(words[2])
            turn_s = float(words[3])
            yaw_speed = float(words[4]) if len(words) >= 5 else 250.0
            settle_s = float(words[5]) if len(words) >= 6 else 3.0
            if not 0.0 <= depth_m <= 5.0:
                raise ValueError("depth must be between 0.0 and 5.0 metres")
            if not 3.0 <= leg_s <= 300.0:
                raise ValueError("leg time must be between 3 and 300 seconds")
            if not 0.3 <= turn_s <= 30.0:
                raise ValueError("turn time must be between 0.3 and 30 seconds")
            if not 0.5 <= settle_s <= 15.0:
                raise ValueError("settle time must be between 0.5 and 15 seconds")
            if yaw_speed == 0.0 or not -600.0 <= yaw_speed <= 600.0:
                raise ValueError(
                    "yaw_speed must be non-zero and between -600 and +600 "
                    "(+ = right, - = left; try 200–300 first)"
                )
            state = console.get_command()
            if state.emergency_stop or (not state.armed):
                print("Run 'clear' then 'arm' before videohardcoded.")
            else:
                console.send_ascii(
                    f"VIDEOHC {depth_m:g} {leg_s:g} {turn_s:g} "
                    f"{yaw_speed:g} {settle_s:g}"
                )
                console.update_command(
                    depth_mm=round(depth_m * 1000.0), depth_hold=True
                )
                print(
                    f"VIDEOHC depth={depth_m:.3f} m  leg={leg_s:g} s  "
                    f"turn={turn_s:g} s  yaw={yaw_speed:g}  settle={settle_s:g} s — "
                    "dive → IMU cruise out → timed open-loop yaw → settle → "
                    "NEW IMU latch → cruise back. "
                    "STM32: VIDEOHC START / OUT / HTURN / SETTLE / RETURN / DONE. "
                    "Stop with mstop / estop."
                )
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
                        "YAWHOLD ON — locks current IMU heading (no forward thrust). "
                        "Twist the ROV left/right by hand and watch M5–M8 fight the twist "
                        "in the GUI (like early depth PID). Tune with yawpid / yawdir. "
                        "'yawhold off' / mstop to stop. Needs YAW_VALID."
                    )
            else:
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
        elif command in ("pitchhold", "pitch"):
            if len(words) != 2 or words[1].lower() not in ("on", "off"):
                raise ValueError("use 'pitchhold on' or 'pitchhold off'")
            if words[1].lower() == "on":
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before pitchhold.")
                else:
                    console.send_ascii("PITCHHOLD")
                    print(
                        "PITCHHOLD ON — holds pitch level ~0° (no surge/yaw). "
                        "Tip the nose up/down by hand and watch M1–M4 (verticals) "
                        "fight the tip. Tune with pitchpid / pitchdir. "
                        "'pitchhold off' / mstop to stop. Needs ATTITUDE_VALID."
                    )
            else:
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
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
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
            else:
                state = console.get_command()
                if state.emergency_stop or (not state.armed):
                    print("Run 'clear' then 'arm' before strafe.")
                else:
                    console.send_ascii("SLEFT" if side == "left" else "SRIGHT")
                    print(f"STRAFE {side.upper()} - sideways thrust. 'strafe off' / mstop to stop.")
        elif command == "omni":
            if len(words) == 2 and words[1].lower() == "off":
                print_stop_result(
                    console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
                )
                return "ok"
            if len(words) != 5:
                raise ValueError(
                    "use 'omni <forward> <side> <turn> <seconds>' or 'omni off'"
                )
            forward, side, turn, seconds = (float(word) for word in words[1:])
            if not all(-100.0 <= axis <= 100.0 for axis in (forward, side, turn)):
                raise ValueError("forward, side and turn must be -100 to 100 (%)")
            # The firmware works in 0.1 % steps.
            forward, side, turn = (round(axis, 1) for axis in (forward, side, turn))
            if not (forward or side or turn):
                raise ValueError("forward, side and turn are all 0: nothing to do")
            if not 0.5 <= seconds <= 60.0:
                raise ValueError("seconds must be between 0.5 and 60")
            state = console.get_command()
            if state.emergency_stop or (not state.armed):
                print("Run 'clear' then 'arm' before omni.")
            else:
                console.send_ascii(
                    f"OMNI {forward:.1f} {side:.1f} {turn:.1f} {seconds:.2f}"
                )
                print(
                    f"OMNI forward={forward:g}% side={side:g}% turn={turn:g}% for "
                    f"{seconds:g} s. The ROV stops by itself (STM32: OMNI DONE); "
                    "'omni off' / mstop to stop early."
                )
        elif command == "yawdir":
            if len(words) != 2 or words[1] not in ("+", "-"):
                raise ValueError("use 'yawdir +' or 'yawdir -'")
            console.send_ascii(f"YAWDIR{words[1]}")
            print(
                f"Yaw heading polarity {words[1]} (live). Use '-' if turns spin the "
                "wrong way or end in YAW TIMEOUT."
            )
        elif command == "pitchdir":
            if len(words) != 2 or words[1] not in ("+", "-"):
                raise ValueError("use 'pitchdir +' or 'pitchdir -'")
            console.send_ascii(f"PITCHDIR{words[1]}")
            print(
                f"Pitch polarity {words[1]} (live). Use the opposite sign if the "
                "nose fights the wrong way when you tip it."
            )
        elif command == "mstop":
            print_stop_result(
                console.send_stop("MSTOP"), "Motion stopped (MSTOP)."
            )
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
        elif command == "pitchpid":
            if len(words) == 1:
                console.send_ascii("PITCHPID")
                print(
                    "Requested pitch PID gains; wait for STM32: "
                    "PITCHPID <kp> <ki> <kd>"
                )
            elif len(words) == 4:
                kp = float(words[1])
                ki = float(words[2])
                kd = float(words[3])
                for name, value in (("kp", kp), ("ki", ki), ("kd", kd)):
                    if not 0.0 <= value <= 50.0:
                        raise ValueError(f"{name} must be between 0 and 50")
                console.send_ascii(f"PITCHPID {kp} {ki} {kd}")
                print(
                    f"Sent PITCHPID {kp} {ki} {kd} — IMU pitch level hold "
                    "(front/rear verticals). Applies live; reverts on reboot."
                )
            else:
                raise ValueError("use 'pitchpid' or 'pitchpid <kp> <ki> <kd>'")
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
    except LinkDownError as error:
        print(f"NOT SENT ({line}): {error}.")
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
    print("Starting in EMERGENCY STOP. Ascii spam quiet by default; CSV still records.")
    print(f"Telemetry log: {log_path.resolve()}")
    print(f"Yaw debug log: {console.yaw_dbg_log_path.resolve()}")
    print(f"Depth debug log: {console.depth_dbg_log_path.resolve()}")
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
        delivered = console.stop()
        uart.close()
        print(
            "Emergency Stop sent. Logs saved:"
            if delivered
            else "WARNING: Emergency Stop could NOT be sent. Use the kill switch. "
            "Logs saved:"
        )
        print(f"  {log_path.resolve()}")
        print(f"  {console.yaw_dbg_log_path.resolve()}")
        print(f"  {console.depth_dbg_log_path.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
