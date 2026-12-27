"""Serial-port stand-in that talks to the STM32 over the ST-Link (SEGGER RTT).

Used by rov_bridge.py --port rtt, with firmware built `make -f Makefile.linux
JETSON_RAW=1 RTT=1`. Runs OpenOCD in the background (`rtt server` on a local
TCP port) and offers the few pyserial calls the bridge uses. Errors are raised
as serial.SerialException so the bridge's link-loss handling (ESTOP etc.) works
unchanged.

While the file PAUSE_FILE exists (flash.sh creates it) OpenOCD is stopped so
st-flash can use the ST-Link; the port reconnects by itself afterwards.
"""

from __future__ import annotations

import socket
import subprocess
import threading
import time
from pathlib import Path

import serial

PAUSE_FILE = Path.home() / "rov_logs" / "rtt.pause"
LOG_FILE = Path.home() / "rov_logs" / "openocd_rtt.log"


class RttPort:
    def __init__(self, tcp_port: int = 9090) -> None:
        self.tcp_port = tcp_port
        self.lock = threading.RLock()   # reader and sender threads both reconnect
        self.baudrate = 230400          # informational only (no baud over SWD)
        self.proc: subprocess.Popen | None = None
        self.sock: socket.socket | None = None
        self.last_data = 0.0
        self.next_try = 0.0
        try:
            self._connect()             # first attempt; failures retried in read()
        except serial.SerialException:
            pass

    # ---- connection management
    def _stop_openocd(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(3)
        self.proc = None

    def _connect(self) -> None:
        self._stop_openocd()
        self.next_try = time.monotonic() + 3.0
        if PAUSE_FILE.exists():
            raise serial.SerialException("RTT paused (flashing)")
        LOG_FILE.parent.mkdir(parents=True, exist_ok=True)
        log = open(LOG_FILE, "w")
        self.proc = subprocess.Popen(
            ["openocd", "-f", "interface/stlink.cfg", "-f", "target/stm32f4x.cfg",
             "-c", "gdb_port disabled", "-c", "telnet_port disabled",
             "-c", "tcl_port disabled", "-c", "init",
             "-c", 'rtt setup 0x20000000 0x20000 "SEGGER RTT"',
             "-c", "rtt polling_interval 5", "-c", "rtt start",
             "-c", f"rtt server start {self.tcp_port} 0"],
            stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        for _ in range(30):
            time.sleep(0.2)
            if self.proc.poll() is not None:
                raise serial.SerialException(f"openocd exited (ST-Link?), see {LOG_FILE}")
            try:
                self.sock = socket.create_connection(("127.0.0.1", self.tcp_port), timeout=1)
                self.sock.settimeout(0.05)
                self.last_data = time.monotonic()
                return
            except OSError:
                continue
        raise serial.SerialException(f"no RTT server, see {LOG_FILE}")

    def _ensure(self) -> None:
        with self.lock:
            self._ensure_locked()

    def _ensure_locked(self) -> None:
        if PAUSE_FILE.exists():
            if self.proc is not None:
                self._stop_openocd()
            raise serial.SerialException("RTT paused (flashing)")
        # No data for 3 s: control block not found yet (board booting/flashing)
        # or ST-Link hiccup -> restart OpenOCD, which searches again.
        stale = self.sock is not None and time.monotonic() - self.last_data > 3.0
        if self.sock is None or stale:
            if time.monotonic() < self.next_try:
                raise serial.SerialException("RTT link down, retrying")
            self._connect()

    # ---- pyserial-like API used by the bridge
    @property
    def in_waiting(self) -> int:
        return 4096

    def read(self, size: int = 1) -> bytes:
        self._ensure()
        try:
            data = self.sock.recv(max(1, size))
        except socket.timeout:
            return b""
        except OSError as error:
            self._stop_openocd()
            raise serial.SerialException(f"RTT read: {error}") from error
        if not data:
            self._stop_openocd()
            raise serial.SerialException("RTT server closed")
        self.last_data = time.monotonic()
        return data

    def write(self, data: bytes) -> int:
        self._ensure()
        try:
            self.sock.sendall(data)
        except OSError as error:
            self._stop_openocd()
            raise serial.SerialException(f"RTT write: {error}") from error
        return len(data)

    def reset_input_buffer(self) -> None:
        pass

    def close(self) -> None:
        self._stop_openocd()
