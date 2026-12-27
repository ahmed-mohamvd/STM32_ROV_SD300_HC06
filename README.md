# STM32F411 ROV Controller (HC-06)

**Pool / cruise handbook:** [`Docs/ROV_POOL_TEST_HANDBOOK.md`](Docs/ROV_POOL_TEST_HANDBOOK.md)

Low-level controller for a student ROV on an **STM32F411CEU6 BlackPill**:
sensors, FreeRTOS safety, motor mix, and PWM. A Windows laptop talks to the
sealed hull over **HC-06 Bluetooth** (no Jetson required for pool runs).

```text
Laptop console -> HC-06 UART -> STM32 parser -> safety / modes
                         -> mixer -> 8 ESC PWM outputs

Sensors -> telemetry + YAWDBG/DEPTHDBG -> HC-06 -> CSV logs on the PC
```

This repository is intended to stay **private** on GitHub.

## Current status

| Area | Status |
|---|---|
| Binary protocol + CRC-16 | Done |
| HC-06 command / telemetry | Done (9600 8E1) |
| Depth hold (MS5837 + vertical PID) | Done — pool tuned ongoing |
| Attitude / yaw | **GY-BNO08X** on I2C1 (`APP_USE_BNO08X=1`), no magnetometer: heading is 0 at IMU start, not north |
| Cruise + heading hold | Done — survives BT drop |
| `startvideo` mission | Done — dive → forward → **clockwise IMU ~180°** → return |
| `videohc` timed turn | Done — open-loop yaw alternative |
| Pitch hold | Code ready; default **only** in `pitchhold` test mode |
| PC logging | `rov_telemetry_*.csv`, `yaw_debug_*.csv`, `depth_debug_*.csv` |

The old BNO055 (`APP_USE_BNO055`) and MPU6050 + HW-290 paths remain in the tree but are not used.

## Hardware

- STM32F411CEU6 BlackPill @ 100 MHz from the 25 MHz crystal (falls back to HSI; `ver` shows `CLK=HSE` or `CLK=HSI`) + FreeRTOS
- HC-06 (USART1)
- **GY-BNO08X** (I2C1: PB6 SCL, PB7 SDA, 3V3, address 0x4B) — replaces the BNO055
- MS5837 depth (I2C3: PA8 SCL, PB4 SDA)
- 8 bidirectional ESC thrusters
- ST-Link for flash/debug

### HC-06

| HC-06 | STM32 | Notes |
|---|---|---|
| TX | PA10 | USART1 RX |
| RX | PA9 | USART1 TX |
| GND | GND | Common ground |

Baud: **9600**, 8 data bits, **even parity**, 1 stop bit.

### Thrusters

| Motor | Role | Timer | Pin |
|---|---|---|---|
| M1 | V_FL | TIM2 CH1 | PA0 |
| M2 | V_FR | TIM3 CH1 | PA6 |
| M3 | V_RL | TIM4 CH4 | PB9 |
| M4 | V_RR | TIM3 CH3 | PB0 |
| M5 | O_FL | TIM2 CH2 | PA1 |
| M6 | O_FR | TIM3 CH4 | PB1 |
| M7 | O_RL | TIM3 CH2 | PA7 |
| M8 | O_RR | TIM4 CH3 | PB8 |

PWM 50 Hz, neutral `1500 us`. Live clamp is set in `Core/Inc/app_mode.h`
(`APP_MOTOR_OUTPUT_LIMIT_US`).

## Main features (firmware)

Configured in `Core/Inc/app_mode.h`:

- **Depth hold** — vertical heave PID; heavy ROV uses upward hover bias
- **Cruise / cruiseback** — surge + yaw PID after optional depth settle
- **Yaw turns** — `left` / `right` / `yaw180` closed-loop on IMU yaw
- **STARTVIDEO** `<depth_m> <leg_s>` — settle depth → latch heading → surge out →
  clockwise IMU turn (`APP_VIDEO_TURN_SIGN=+1`, extra deg, soft yaw cap) → return
- **VIDEOHC** — same legs with timed open-loop yaw instead of IMU 180
- **Motion survives Bluetooth loss** — mission keeps running; PC CSV stops if link drops
- **Pitch hold** — tip test via `pitchhold`; cruise/video pitch mix gated by
  `APP_PITCH_HOLD_IN_MOTION` (default `0`)

Live PID: `pid` / `yawpid` / `pitchpid` from the console (reset on reboot).

## Windows console

```powershell
py -m pip install pyserial
py Tools\hc06_rov_console.py COMx
```

Useful commands:

```text
clear / arm / estop
depth <m> / hold on|off
cruise on|off
startvideo <depth_m> <time_s>
videohc <depth_m> <leg_s> <turn_s> [yaw_speed] [settle_s]
omni <forward%> <side%> <turn%> <seconds>   (+ = forward / right / turn right)
yawhold on|off / left 90 / right 90 / yaw180
pitchhold on|off
yawpid / pitchpid / pid
mstop / quiet on|off / watch on|off / logs
```

GUI: `Tools/rov_gui.py`. Ascii spam is quiet by default; CSVs still record while
Bluetooth is connected.

GUI over the Ethernet cable: `py Tools\rov_gui_cable.py` (same page, port 8766).
Path: laptop -> Ethernet -> Jetson (192.168.137.2) -> ST-Link -> STM32. Needs firmware
built with `RTT=1` (`-DAPP_RTT_LINK=1U`); Bluetooth keeps working in that build. If the
cable link drops, the Jetson sends Emergency Stop after 1.5 s (`--keep-running` = off).
Use one GUI at a time.

Addresses on the cable: laptop `192.168.137.1`, Jetson `192.168.137.2` (fixed). They are
only for the cable. The Jetson's Wi-Fi address is separate and changes with the network
(`--host <address>` uses another one).

First time on another laptop:

1. Set its Ethernet adapter to `192.168.137.1`, mask `255.255.255.0`, no gateway. Only one
   laptop can be on the cable.
2. Add your own SSH key to the Jetson user (the GUI cannot ask for a password).
3. Save the Jetson's host key once, under the name the GUI looks for:
   `ssh -o HostKeyAlias=192.168.0.108 ahmed@192.168.137.2`

## Known issues (27 December 2026)

- **`rise`, `dive` and the single-motor tests ignore `disarm`.** The motors can run while
  the ROV is disarmed, and `rise` / `dive` also continue if the link is lost. `vstop` stops
  `rise` / `dive`. Disconnect thruster power before anyone touches the ROV.
- **Older firmware can freeze after `pid` or `dstat`** (the UART task stack was too small).
  Fixed in this version. Do not use these commands on older builds or on `teleop3`.
- **Not tested yet with this version:** arming, motors, and water. Tested on the real board while
  disarmed: telemetry and commands over the cable, and the yaw sign (left turn = yaw goes up).

## Build and flash

1. Open the project in STM32CubeIDE (or build `Debug/` with the GNU ARM toolchain).
2. Flash `Debug/STM32_ROV_SD300_HC06.elf` over ST-Link.
3. Confirm LED heartbeat before enabling propulsion power.

The STM32CubeIDE build above has no cable link. For the cable GUI, build with GNU ARM
tools and `make` (this is what is on the robot now):

    make -f Makefile.linux RTT=1 -j8

Output: `build_rtt/STM32_ROV_SD300_HC06.elf` and `.bin`.

`Jetson/record_sensors.py` records the raw sensor stream on the Jetson. The keyboard-driving
firmware is separate, on the `teleop3` branch.

Key sources: `Core/Src/freertos.c`, `Core/Src/imu_service.c`, `Core/Src/bno08x.c`, `Core/Src/movement.c`,
`Core/Src/depth_controller.c`, `Core/Src/yaw_controller.c`,
`Core/Src/pitch_controller.c`.

## Safety

- Invalid packets are ignored
- `EMERGENCY_STOP` clears arm and forces neutral
- Link-loss: laptop failsafe vs latched motion (see `APP_MOTION_SURVIVES_LINK_LOSS`)
- Console sends Emergency Stop on exit

Protocol details: [`Docs/packet_protocol_spec.md`](Docs/packet_protocol_spec.md).

## Repository layout

```text
Core/       Application, sensors, FreeRTOS tasks
Drivers/    STM32 HAL / CMSIS
Middlewares/FreeRTOS
Tools/      HC-06 console + GUI
Docs/       Handbook, protocol, commissioning notes
Jetson/     Optional wired UART tests (legacy path)
```

`Debug/`, `*.csv`, and local IDE caches are gitignored.

## Author

**Ahmed** — student underwater robotics project.
