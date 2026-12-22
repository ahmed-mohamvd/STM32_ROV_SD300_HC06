#!/usr/bin/env python3
"""Local web GUI for the STM32 ROV (robot photo + live motors + telemetry).

Run (instead of hc06_rov_console.py, they share the same COM port):

    py Tools\\rov_gui.py COM10

then open http://127.0.0.1:8765 (opens automatically). Telemetry (depth, roll,
pitch, yaw) and the eight motor outputs appear as soon as the page opens. All
console commands (arm, depth, rise, forward, left, right, yaw180, ...) can be
sent with the buttons or the command box.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import re
import threading
import time
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import serial

import hc06_rov_console as rc

ASSET_DIR = Path(__file__).resolve().parent / "rov_gui_assets"

# Defaults must match Core/Inc/app_mode.h (runtime s1..s8 changes are tracked).
DEFAULT_SIGNS = [1, -1, -1, 1, 1, -1, -1, -1]

MSIGN_RE = re.compile(r"^MSIGN([1-8])([+-])$")


class GuiState:
    def __init__(self, console: rc.RovConsole) -> None:
        self.console = console
        self.lock = threading.Lock()  # serialises command execution
        self.log_lock = threading.Lock()
        self.log: list[tuple[int, str]] = []
        self.log_id = 0
        self.signs = list(DEFAULT_SIGNS)
        self.ascii_cursor = 0.0
        self.last_motion_cmd = ""
        console.on_notice = self._append

    def _append(self, text: str) -> None:
        with self.log_lock:
            self.log_id += 1
            self.log.append((self.log_id, text))
            del self.log[:-300]

    def sync_ascii(self) -> None:
        for stamp, line in list(self.console.ascii_log):
            if stamp <= self.ascii_cursor:
                continue
            self.ascii_cursor = stamp
            match = MSIGN_RE.match(line)
            if match:
                self.signs[int(match.group(1)) - 1] = 1 if match.group(2) == "+" else -1
            self._append(f"STM32: {line}")

    def run_command(self, line: str) -> str:
        line = line.strip()
        if not line:
            return ""
        word = line.split()[0].lower()
        if word in ("up", "quit", "exit"):
            return f"'{word}' is only available in the terminal console."
        if word == "estop":
            # Take effect now, even if another command is still blocked on I/O.
            self.console.latch_estop()
        buffer = io.StringIO()
        with self.lock:
            with contextlib.redirect_stdout(buffer):
                try:
                    rc.handle_command(self.console, line)
                except Exception as error:
                    print(f"COMMAND FAILED ({line}): {error}")
            if word in ("left", "right", "yaw180", "forward", "fwd", "backward",
                        "back", "strafe", "omni", "cruise", "cruiseback", "startvideo",
                        "video", "starsvideo", "videohardcoded", "video_hardcoded",
                        "videohc", "yawhold", "heading", "mstop", "estop",
                        "disarm"):
                self.last_motion_cmd = line
            self._append(f">> {line}")
            for out in buffer.getvalue().splitlines():
                if out.strip():
                    self._append(out)
        return buffer.getvalue().strip()

    def estop_confirmed(self) -> bool:
        """The ROV itself reports E-Stop: link up but failsafe active."""
        telemetry = self.console.latest_telemetry
        return (
            telemetry is not None
            and time.time() - telemetry.received_at < 1.5
            and telemetry.status_flags & 0b110 == 0b110  # LINK_OK + FAILSAFE
        )

    def alert(self) -> str:
        """Text for the red banner, or an empty string."""
        console = self.console
        now = time.time()
        telemetry = console.latest_telemetry
        estop = console.get_command().emergency_stop
        parts = []
        if console.io_down:
            parts.append(
                "BLUETOOTH DOWN: commands are NOT reaching the ROV. Reconnecting..."
            )
        elif telemetry is None:
            if now - console.started_at > 3.0:
                parts.append("NO TELEMETRY: the ROV is not answering.")
        elif now - telemetry.received_at > rc.TELEMETRY_STALE_S:
            parts.append(
                "LINK LOST: no telemetry for "
                f"{now - telemetry.received_at:.0f} s. Commands may not arrive."
            )
        if (
            estop
            and telemetry is not None
            and now - console.estop_at > 1.5
            and not self.estop_confirmed()
        ):
            parts.append(
                "E-STOP NOT CONFIRMED: the ROV may still be running. "
                "Use the kill switch."
            )
        if console.rebooted and estop:
            parts.append("ROV RESTARTED: E-STOP set. Press Clear E-Stop, then ARM.")
        return " ".join(parts)

    def snapshot(self, since: int) -> dict:
        console = self.console
        self.sync_ascii()
        telemetry = console.latest_telemetry
        command = console.get_command()
        now = time.time()
        with self.log_lock:
            log_entries = [{"id": i, "text": t} for i, t in self.log if i > since]
            log_id = self.log_id
        tel = None
        if telemetry is not None:
            flags = [
                name
                for bit, name in rc.STATUS_NAMES.items()
                if telemetry.status_flags & (1 << bit)
            ]
            tel = {
                "depth_m": telemetry.depth_mm / 1000.0,
                "roll": telemetry.roll_cdeg / 100.0,
                "pitch": telemetry.pitch_cdeg / 100.0,
                "yaw": telemetry.yaw_cdeg / 100.0,
                "uptime_ms": telemetry.uptime_ms,
                "flags": flags,
                "age_s": now - telemetry.received_at,
            }
        return {
            "running": console.running.is_set(),
            "alert": self.alert(),
            "estop_confirmed": self.estop_confirmed(),
            "telemetry": tel,
            "command": {
                "armed": command.armed,
                "estop": command.emergency_stop,
                "depth_hold": command.depth_hold,
                "depth_target_m": command.depth_mm / 1000.0,
            },
            "motors": {
                "pwm": list(console.motor_pwm),
                "signs": list(self.signs),
                "motion_mode": console.motion_mode,
                "vertical_mode": console.vertical_mode,
                "age_s": (now - console.motor_updated_at)
                if console.motor_updated_at
                else None,
            },
            "yaw_dbg": console.yaw_dbg,
            "yaw_dbg_age_s": (now - console.yaw_dbg_updated_at)
            if console.yaw_dbg_updated_at
            else None,
            "last_motion_cmd": self.last_motion_cmd,
            "log": log_entries,
            "log_id": log_id,
        }


def make_handler(state: GuiState):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: object) -> None:  # silence
            pass

        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            url = urlparse(self.path)
            if url.path in ("/", "/index.html"):
                page = ASSET_DIR / "index.html"
                self._send(200, page.read_bytes(), "text/html; charset=utf-8")
            elif url.path == "/robot.jpg":
                image = ASSET_DIR / "robot.jpg"
                if image.exists():
                    self._send(200, image.read_bytes(), "image/jpeg")
                else:
                    self._send(404, b"missing", "text/plain")
            elif url.path == "/api/state":
                since = int(parse_qs(url.query).get("since", ["0"])[0])
                body = json.dumps(state.snapshot(since)).encode("utf-8")
                self._send(200, body, "application/json")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self) -> None:
            if urlparse(self.path).path != "/api/cmd":
                self._send(404, b"not found", "text/plain")
                return
            length = int(self.headers.get("Content-Length", "0"))
            try:
                payload = json.loads(self.rfile.read(length) or b"{}")
                output = state.run_command(str(payload.get("line", "")))
                body = json.dumps({"ok": True, "output": output})
            except Exception as error:  # report any command failure to the page
                body = json.dumps({"ok": False, "output": f"error: {error}"})
            self._send(200, body.encode("utf-8"), "application/json")

    return Handler


def main() -> int:
    parser = argparse.ArgumentParser(description="ROV web GUI over the HC-06 link.")
    parser.add_argument("port", help="Paired Bluetooth serial port, e.g. COM10")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--parity", choices=("even", "none"), default="even")
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    parity = serial.PARITY_EVEN if args.parity == "even" else serial.PARITY_NONE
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
        print("Close hc06_rov_console.py / other programs using this port first.")
        return 2

    log_path = Path(f"rov_telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    console = rc.RovConsole(uart, log_path)
    console.print_ascii = False
    console.start()
    state = GuiState(console)

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), make_handler(state))
    url = f"http://127.0.0.1:{args.http_port}"
    print(f"Connected to HC-06 on {args.port}. Starting in EMERGENCY STOP.")
    print(f"GUI: {url}   (Ctrl+C to quit, sends Emergency Stop)")
    print(f"Telemetry log: {log_path.resolve()}")
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()
    finally:
        server.server_close()
        delivered = console.stop()
        uart.close()
        if delivered:
            print("Emergency Stop sent. Bye.")
        else:
            print("WARNING: Emergency Stop could NOT be sent. Use the kill switch.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
