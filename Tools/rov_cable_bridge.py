#!/usr/bin/env python3
"""Jetson end of the cable GUI (Tools/rov_gui_cable.py). Do not start by hand.

The laptop GUI copies this file to the Jetson and runs it through SSH:

    laptop GUI --(SSH over the Ethernet cable)--> this --(ST-Link, RTT)--> STM32

stdin   messages from the laptop: 1 length byte + data. Length 0 = keep-alive.
stdout  the bytes the STM32 sends, unchanged (same as on the HC-06).
stderr  "READY", or "ERROR ..." / "STOPPED ..." text for the laptop.

Safety: if the laptop is silent for LOSS_S (cable out, laptop asleep, GUI
closed) this sends Emergency Stop to the STM32 and ends. --keep-running turns
that off, so a running mission goes on as it does when Bluetooth drops.

The STM32 firmware must be built with RTT=1.
"""
import argparse
import binascii
import ctypes
import fcntl
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import time

LOSS_S = 1.5           # laptop silent this long -> Emergency Stop
STM32_SILENT_S = 3.0   # no data from the STM32 this long -> give up, laptop retries
HERE = os.path.dirname(os.path.abspath(__file__))
OPENOCD_LOG = os.path.join(HERE, "openocd.log")


def say(text):
    try:
        os.write(2, (text + "\n").encode())
    except OSError:
        pass


def estop_frame(sequence):
    """Same bytes as build_command_frame(CommandState()) on the laptop."""
    body = struct.pack("<BBBB", 1, 1, 14, sequence) + struct.pack("<Hhhhhi", 4, 0, 0, 0, 0, 0)
    return b"\xAA\x55" + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def die_with_parent():
    ctypes.CDLL(None).prctl(1, signal.SIGTERM)   # PR_SET_PDEATHSIG


def start_openocd(port):
    log = open(OPENOCD_LOG, "w")
    proc = subprocess.Popen(
        ["openocd", "-f", "interface/stlink.cfg", "-f", "target/stm32f4x.cfg",
         "-c", "gdb_port disabled", "-c", "telnet_port disabled",
         "-c", "tcl_port disabled", "-c", "init",
         "-c", 'rtt setup 0x20000000 0x20000 "SEGGER RTT"',
         "-c", "rtt polling_interval 5", "-c", "rtt start",
         "-c", "rtt server start %d 0" % port],
        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
        preexec_fn=die_with_parent)
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline:
        time.sleep(0.1)
        with open(OPENOCD_LOG, errors="replace") as f:
            text = f.read()
        if proc.poll() is not None:
            last = [x for x in text.splitlines() if x.startswith("Error")][:1]
            raise RuntimeError("ST-Link problem: %s" % (last[0] if last else "OpenOCD ended"))
        if "Listening on port" in text:
            if "Control block found" not in text:
                proc.terminate()
                raise RuntimeError("the firmware on the STM32 has no cable link (needs the RTT=1 build)")
            return proc
    proc.terminate()
    raise RuntimeError("OpenOCD did not start in time")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep-running", action="store_true")
    ap.add_argument("--test-port", type=int, help="use a simulator on this TCP port, no ST-Link")
    args = ap.parse_args()

    lock = open(os.path.join(HERE, "bridge.lock"), "w")
    for _ in range(40):          # an old copy ends by itself within about 2 s
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            break
        except OSError:
            time.sleep(0.1)
    else:
        say("ERROR another cable GUI is already connected")
        return 3

    proc = None
    try:
        port = args.test_port
        if port is None:
            port = 9091
            proc = start_openocd(port)
        sock = socket.create_connection(("127.0.0.1", port), timeout=2)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(0.5)
    except (RuntimeError, OSError) as error:
        say("ERROR %s" % error)
        if proc is not None and proc.poll() is None:
            proc.terminate()
        return 3

    stop = {"signal": False}
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.update(signal=True))

    os.set_blocking(1, False)
    say("READY")
    buf = b""
    now = time.monotonic()
    last_laptop = last_stm32 = now
    why = ""
    while not why:
        ready, _, _ = select.select([0, sock], [], [], 0.05)
        now = time.monotonic()
        if stop["signal"]:
            why = "bridge told to end"
        if 0 in ready:
            data = os.read(0, 4096)
            if not data:
                why = "laptop disconnected"
            # A late burst after a long silence is old: do not pass it on.
            elif args.keep_running or now - last_laptop <= LOSS_S:
                last_laptop = now
                buf += data
                while buf and len(buf) > buf[0]:
                    message, buf = buf[1:1 + buf[0]], buf[1 + buf[0]:]
                    if message:
                        try:
                            sock.sendall(message)
                        except OSError:
                            why = "ST-Link connection lost"
                            break
        if sock in ready:
            try:
                data = sock.recv(4096)
            except OSError:
                data = b""
            if data:
                last_stm32 = now
                try:
                    os.write(1, data)
                except OSError:      # full (cable out) or closed: drop it
                    pass
            else:
                why = why or "ST-Link connection lost"
        if not why and not args.keep_running and now - last_laptop > LOSS_S:
            why = "no signal from the laptop for %.1f s" % (now - last_laptop)
        if not why and now - last_stm32 > STM32_SILENT_S:
            why = "the STM32 is not answering"

    if not args.keep_running:
        for sequence in range(5):
            try:
                sock.sendall(estop_frame(sequence))
            except OSError:
                break
            time.sleep(0.1)
        why += "; Emergency Stop sent to the STM32"
    say("STOPPED " + why)
    sock.close()
    if proc is not None:
        proc.terminate()
        try:
            proc.wait(3)
        except subprocess.TimeoutExpired:
            proc.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
