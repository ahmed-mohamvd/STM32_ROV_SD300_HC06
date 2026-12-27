# Session handoff (2026-12-17 ~22:05)

## Where things stand
- Board: Black Pill runs the **raw build** (230400 8E1, FW "depthfix2 Dec 17 2026 21:28:47"), flashed + verified.
  Original flash backup: ~/rov_fw_backups/flash_before_jetson_20261217_212645.bin
- ST-Link: OK (chipid 0x431). CPU running (checked DHCSR), not halted.
- UART: **BROKEN at the wire.** STM32 USART1 is configured right and PA9 is toggling (transmitting),
  but the Jetson reads 0 bytes on /dev/ttyTHS1 at any baud. Jetson unchanged since it worked at 21:38
  (no reboot, same pinmux). → Reseat PA9 -> Jetson pin 10, PA10 -> pin 8, GND -> pin 6;
  unplug HC-06 if the robot harness also connects it to PA9/PA10.
- Sensors: both BNO055 (I2C1 PB6/PB7) and MS5837 (I2C3 PA8/PB4) showed NOT DETECTED while the
  link last worked (bench, no robot). Re-check once UART is back.
- Bridge: running (`rov st`), auto-baud, starts in ESTOP. Nothing tested with real sensors/thrusters yet.

## Changed today (bench tools only, firmware control logic untouched)
- arm / plans refused without live telemetry; plan -> ESTOP if telemetry lost 2 s; reset mid-plan aborts plan
- ESTOP state applied before UART writes (a failed write can't skip ESTOP)
- auto-analysis after each plan: `rov last` + dashboard "LAST RUN" box; dashboard "start plan" button
- PID boxes auto-fill from the board's PID/YAWPID replies
- Fixed CRLF line endings in bno055.c/.h, usart.c (diff vs v3.zip is now only real changes, 239 lines)
- Docs/TESTER_QUICK_START.md written

## Next steps
1. Fix UART wire -> `rov st` shows link ok.
2. Sensors detected? (`rov st`)
3. Dry: `rov plan bench_noise` (props clear, ask first) -> `rov last` for spike analysis.
4. Pool: follow Docs/PID_RETUNE_GUIDE.md.

## Lesson
Don't read flash/memory over SWD casually during a session: st-flash read once left the CPU halted.
A full power-off (ST-Link unplugged too) clears it.

## Update 2026-12-17 22:52 — USART6 link verified
- Jetson /dev/ttyTHS1 <-> Black Pill PA11/PA12 (USART6) works both ways at 230400 8N1
  (VER, PONG, telemetry, 0 CRC errors). Flashed build: build_jetson_raw_u6_rtt (JETSON_RAW=1 JETSON_USART6=1 RTT=1).
- Bug fixed: main.c HAL_UART_{Rx,Tx}Cplt/Error callbacks only handled USART1, so USART6 builds
  ignored commands and cut off telemetry frames. They now use COMM_UART_INSTANCE (USART1 in the default build, so no change there).
- Start bridge: ROV_BRIDGE_ARGS="--port /dev/ttyTHS1 --baud 230400 --parity none" Jetson/bench/rov start <name>
- After the second soft-reset flash the BNO055 shows NOT DETECTED (it was detected one flash earlier) -> power-cycle the board fully.
