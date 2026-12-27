#!/usr/bin/env python3
"""The same ROV web GUI as rov_gui.py, over the Ethernet cable, not Bluetooth.

    py Tools\\rov_gui_cable.py

then open http://127.0.0.1:8766 (opens automatically).

Path: this laptop -> Ethernet cable -> Jetson -> ST-Link -> STM32. Page,
buttons, commands and CSV logs are the ones of the Bluetooth GUI (rov_gui.py
and hc06_rov_console.py are used unchanged). Close the Bluetooth GUI first: two
GUIs would send opposite commands.

If the cable link drops, the Jetson sends Emergency Stop after 1.5 s and this
GUI stays in E-Stop until you press Clear E-Stop and ARM. With --keep-running a
mission goes on without the cable, as it does when Bluetooth drops.

The STM32 needs the RTT=1 firmware build. See Tools/rov_cable_bridge.py.
"""

from __future__ import annotations

import argparse
import socket
import subprocess
import threading
import time
import webbrowser
from datetime import datetime
from http.server import ThreadingHTTPServer
from pathlib import Path

import serial

import hc06_rov_console as rc
import rov_gui

JETSON_IP = "192.168.137.2"
# The Jetson's SSH key is saved on this laptop under this address. Its key is
# checked against that entry whatever address is used now.
KEY_NAME = "192.168.0.108"
BRIDGE = Path(__file__).resolve().parent / "rov_cable_bridge.py"
KEEPALIVE_S = 0.2
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)  # also shields ssh from Ctrl+C


class SshPort:
    """Looks like a pyserial port to RovConsole, but runs over SSH."""

    def __init__(self, host: str, user: str, bridge_args: list[str]) -> None:
        self.ssh = [
            "ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
            "-o", "StrictHostKeyChecking=yes", "-o", f"HostKeyAlias={KEY_NAME}",
            "-o", "ServerAliveInterval=1", "-o", "ServerAliveCountMax=3",
            f"{user}@{host}",
        ]
        self.bridge_args = bridge_args
        self.proc: subprocess.Popen | None = None
        self.cond = threading.Condition()
        self.write_lock = threading.Lock()
        self.rx = bytearray()
        self.ready = False
        self.message = ""
        self.copied = False

    def _copy_bridge(self) -> None:
        try:
            done = subprocess.run(
                self.ssh + ["mkdir -p rov_cable && cat > rov_cable/new.py && "
                            "mv rov_cable/new.py rov_cable/rov_cable_bridge.py"],
                input=BRIDGE.read_bytes(), capture_output=True, timeout=10,
                creationflags=NO_WINDOW,
            )
        except subprocess.TimeoutExpired:
            raise serial.SerialException("the Jetson does not answer") from None
        if done.returncode != 0:
            text = done.stderr.decode(errors="replace").strip().splitlines()
            raise serial.SerialException(text[-1] if text else "ssh failed")
        self.copied = True

    def open(self) -> None:
        if not self.copied:
            self._copy_bridge()
        with self.cond:
            self.rx.clear()
            self.ready = False
            self.message = ""
        command = " ".join(["exec python3 -u rov_cable/rov_cable_bridge.py", *self.bridge_args])
        proc = subprocess.Popen(
            self.ssh + [command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, bufsize=0, creationflags=NO_WINDOW,
        )
        self.proc = proc
        for target in (self._read_data, self._read_messages, self._keep_alive):
            threading.Thread(target=target, args=(proc,), daemon=True).start()
        deadline = time.monotonic() + 15.0
        with self.cond:
            while not self.ready and proc.poll() is None and time.monotonic() < deadline:
                self.cond.wait(0.1)
            if self.ready:
                return
        time.sleep(0.2)  # let the last message arrive
        text = self.message or "no answer from the Jetson"
        self.close()
        raise serial.SerialException(text)

    def close(self) -> None:
        proc, self.proc = self.proc, None
        if proc is None:
            return
        try:
            with self.write_lock:
                proc.stdin.close()   # the Jetson end sends Emergency Stop and ends
        except OSError:
            pass
        try:
            proc.wait(2.0)
        except subprocess.TimeoutExpired:
            proc.kill()

    # ---- background threads, one set for each connection
    def _read_data(self, proc: subprocess.Popen) -> None:
        while chunk := proc.stdout.read(4096):
            with self.cond:
                if proc is self.proc:
                    self.rx += chunk
                self.cond.notify_all()
        with self.cond:
            self.cond.notify_all()

    def _read_messages(self, proc: subprocess.Popen) -> None:
        for raw in proc.stderr:
            line = raw.decode(errors="replace").strip()
            with self.cond:
                if line == "READY":
                    self.ready = True
                elif line:
                    self.message = line.removeprefix("ERROR ").removeprefix("STOPPED ")
                self.cond.notify_all()

    def _keep_alive(self, proc: subprocess.Popen) -> None:
        while proc.poll() is None and proc is self.proc:
            try:
                with self.write_lock:
                    proc.stdin.write(b"\x00")
            except (OSError, ValueError):
                return
            time.sleep(KEEPALIVE_S)

    # ---- the pyserial calls RovConsole uses
    def _check(self) -> subprocess.Popen:
        proc = self.proc
        if proc is None or proc.poll() is not None:
            raise serial.SerialException(self.message or "cable connection closed")
        return proc

    @property
    def in_waiting(self) -> int:
        return len(self.rx)

    def read(self, size: int = 1) -> bytes:
        with self.cond:
            if not self.rx:
                self._check()
                self.cond.wait(0.1)
            data = bytes(self.rx[:size])
            del self.rx[:size]
            return data

    def write(self, data: bytes) -> int:
        proc = self._check()
        try:
            with self.write_lock:
                for i in range(0, len(data), 200):
                    part = data[i:i + 200]
                    proc.stdin.write(bytes([len(part)]) + part)
        except (OSError, ValueError) as error:
            raise serial.SerialException(self.message or str(error)) from error
        return len(data)


def cable_words(text: str) -> str:
    return text.replace("BLUETOOTH", "CABLE").replace("Bluetooth", "Cable")


class CableConsole(rc.RovConsole):
    keep_running = False

    def _mark_down(self, error: object) -> None:
        was_down = self.io_down
        super()._mark_down(error)
        if not was_down and not self.keep_running and not self.stopped:
            # The Jetson has stopped the ROV. Do not re-arm on reconnect.
            self.latch_estop()
            self.on_notice(
                "CABLE LOST: E-STOP set. When the link is back press "
                "Clear E-Stop, then ARM."
            )


class CableGuiState(rov_gui.GuiState):
    def _append(self, text: str) -> None:
        super()._append(cable_words(text))

    def run_command(self, line: str) -> str:
        return cable_words(super().run_command(line))

    def alert(self) -> str:
        return cable_words(super().alert())


def make_handler(state: CableGuiState):
    class Handler(rov_gui.make_handler(state)):
        def _send(self, code: int, body: bytes, ctype: str) -> None:
            if ctype.startswith("text/html"):
                body = body.replace(
                    b"<title>ROV Control</title>", b"<title>ROV Control (cable)</title>"
                )
            super()._send(code, body, ctype)

    return Handler


def port_in_use(port: int) -> bool:
    with socket.socket() as probe:
        probe.settimeout(0.5)
        return probe.connect_ex(("127.0.0.1", port)) == 0


def main() -> int:
    parser = argparse.ArgumentParser(description="ROV web GUI over the Ethernet cable.")
    parser.add_argument("--host", default=JETSON_IP, help=f"Jetson address (default {JETSON_IP})")
    parser.add_argument("--user", default="ahmed")
    parser.add_argument("--http-port", type=int, default=8766)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--keep-running", action="store_true",
                        help="do not stop the ROV when the cable link drops")
    parser.add_argument("--test-port", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()

    if port_in_use(8765) and not args.test_port:
        print("The Bluetooth GUI is running (port 8765). Close it first: two GUIs "
              "would send opposite commands.")
        return 2
    if port_in_use(args.http_port):
        print(f"Port {args.http_port} is in use. Is the cable GUI already open?")
        return 2

    bridge_args = ["--keep-running"] if args.keep_running else []
    if args.test_port:
        bridge_args += ["--test-port", str(args.test_port)]
    uart = SshPort(args.host, args.user, bridge_args)
    print(f"Connecting to the Jetson at {args.host} ...")
    try:
        uart.open()
    except (serial.SerialException, OSError) as error:
        print(f"Cannot connect: {error}")
        return 2

    log_path = Path(f"rov_telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    console = CableConsole(uart, log_path)
    console.keep_running = args.keep_running
    console.print_ascii = False
    state = CableGuiState(console)
    console.start()

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), make_handler(state))
    url = f"http://127.0.0.1:{args.http_port}"
    print("Connected over the cable. Starting in EMERGENCY STOP.")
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
