#!/usr/bin/env python3
"""Validate boot-relative MS5837 depth against measured water depths.

This test never arms the vehicle and never transmits a motor command. The ROV's
integrated power board must run the sensor-validation firmware, which actively
locks all eight ESC PWM outputs at neutral.
"""

import argparse
import csv
import statistics
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import serial
except ImportError:
    print("pyserial is missing. Install it with: python -m pip install pyserial")
    raise SystemExit(2)


SOF_1 = 0xAA
SOF_2 = 0x55
PROTOCOL_VERSION = 0x01
TELEMETRY_TYPE = 0x02
TELEMETRY_PAYLOAD_SIZE = 18
STATUS_DEPTH_VALID = 1 << 3


@dataclass(frozen=True)
class DepthSample:
    host_time_s: float
    uptime_ms: int
    depth_mm: int
    status_flags: int


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (
                crc << 1
            ) & 0xFFFF
    return crc


def read_exact(uart: serial.Serial, size: int) -> bytes | None:
    data = bytearray()
    while len(data) < size:
        chunk = uart.read(size - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    return bytes(data)


def find_start(uart: serial.Serial) -> bool:
    saw_first = False
    while True:
        value = uart.read(1)
        if not value:
            return False
        if not saw_first:
            saw_first = value[0] == SOF_1
        elif value[0] == SOF_2:
            return True
        else:
            saw_first = value[0] == SOF_1


def read_depth_sample(uart: serial.Serial) -> DepthSample | None:
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if not find_start(uart):
            return None
        header = read_exact(uart, 4)
        if header is None:
            return None
        version, message_type, payload_length, _sequence = header
        tail = read_exact(uart, payload_length + 2)
        if tail is None:
            return None
        if (
            version != PROTOCOL_VERSION
            or message_type != TELEMETRY_TYPE
            or payload_length != TELEMETRY_PAYLOAD_SIZE
        ):
            continue
        payload = tail[:-2]
        received_crc = struct.unpack("<H", tail[-2:])[0]
        if received_crc != crc16_ccitt_false(header + payload):
            continue
        values = struct.unpack("<IihhhHBB", payload)
        return DepthSample(
            host_time_s=time.time(),
            uptime_ms=values[0],
            depth_mm=values[1],
            status_flags=values[5],
        )
    return None


def collect_level(
    uart: serial.Serial, known_depth_m: float, sample_count: int
) -> list[DepthSample]:
    samples: list[DepthSample] = []
    invalid_count = 0
    while len(samples) < sample_count:
        sample = read_depth_sample(uart)
        if sample is None:
            raise RuntimeError("timed out waiting for STM32 telemetry")
        if not sample.status_flags & STATUS_DEPTH_VALID:
            invalid_count += 1
            if invalid_count > 30:
                raise RuntimeError("depth remained invalid for more than 30 packets")
            continue
        samples.append(sample)
        print(
            f"\rKnown {known_depth_m:5.2f} m | measured "
            f"{sample.depth_mm / 1000:7.3f} m | "
            f"{len(samples):3d}/{sample_count}",
            end="",
            flush=True,
        )
    print()
    return samples


def linear_fit(known_m: list[float], measured_m: list[float]) -> tuple[float, float]:
    known_mean = statistics.fmean(known_m)
    measured_mean = statistics.fmean(measured_m)
    denominator = sum((value - known_mean) ** 2 for value in known_m)
    if denominator == 0.0:
        return 0.0, measured_mean
    slope = sum(
        (known - known_mean) * (measured - measured_mean)
        for known, measured in zip(known_m, measured_m)
    ) / denominator
    intercept = measured_mean - slope * known_mean
    return slope, intercept


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Compare MS5837 telemetry with measured immersion depths."
    )
    parser.add_argument("port", help="Serial port, for example COM5 or /dev/ttyUSB0")
    parser.add_argument(
        "--levels",
        type=float,
        nargs="+",
        default=[0.0, 0.20, 0.50],
        help="Known sensor depths below the water surface in metres",
    )
    parser.add_argument("--samples", type=int, default=50)
    parser.add_argument("--output", type=Path, default=Path("depth_validation.csv"))
    args = parser.parse_args()

    if args.samples < 10:
        parser.error("--samples must be at least 10")
    if any(level < 0.0 for level in args.levels):
        parser.error("depth levels cannot be negative")

    rows: list[tuple[float, DepthSample]] = []
    try:
        with serial.Serial(args.port, 115200, timeout=2.0) as uart:
            time.sleep(0.5)
            uart.reset_input_buffer()
            print(f"Connected to {args.port} at 115200 8N1")
            print(
                "Use the neutral-only sensor-validation firmware; keep the "
                "integrated ROV restrained and clear of every propeller."
            )

            for level in args.levels:
                input(
                    f"\nPlace only the pressure-sensor face at {level:.2f} m "
                    "below the water surface, hold it still, then press Enter..."
                )
                uart.reset_input_buffer()
                samples = collect_level(uart, level, args.samples)
                rows.extend((level, sample) for sample in samples)
                values_m = [sample.depth_mm / 1000.0 for sample in samples]
                mean_m = statistics.fmean(values_m)
                noise_mm = statistics.pstdev(values_m) * 1000.0
                print(
                    f"Mean={mean_m:.4f} m, error={mean_m - level:+.4f} m, "
                    f"noise sigma={noise_mm:.1f} mm"
                )
    except (serial.SerialException, RuntimeError) as error:
        print(f"FAIL: {error}")
        return 2

    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["known_depth_m", "measured_depth_m", "uptime_ms", "host_time_s", "status"]
        )
        for known_depth_m, sample in rows:
            writer.writerow(
                [
                    f"{known_depth_m:.4f}",
                    f"{sample.depth_mm / 1000.0:.4f}",
                    sample.uptime_ms,
                    f"{sample.host_time_s:.3f}",
                    f"0x{sample.status_flags:04X}",
                ]
            )

    known_values = [known for known, _sample in rows]
    measured_values = [sample.depth_mm / 1000.0 for _known, sample in rows]
    slope, intercept = linear_fit(known_values, measured_values)
    maximum_error = max(
        abs(measured - known)
        for known, measured in zip(known_values, measured_values)
    )

    print(f"\nSaved raw results to {args.output}")
    print(
        f"Calibration fit: measured = {slope:.4f} * known "
        f"{intercept:+.4f} m"
    )
    print(f"Maximum individual error: {maximum_error * 1000.0:.1f} mm")

    if not 0.90 <= slope <= 1.10:
        print("FAIL: depth scale differs from the measured water depth by more than 10%")
        return 1
    if abs(intercept) > 0.05:
        print("FAIL: zero-depth offset is larger than 50 mm")
        return 1
    print("PASS: sensor direction and depth scale are suitable for initial PID tuning")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
