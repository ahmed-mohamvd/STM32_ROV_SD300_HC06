# STM32F411 ROV Controller (HC-06)

> **teleop3 branch:** keyboard driving from the Jetson, now for the GY-BNO08X IMU.
> This version has been built but never run on the robot. Test it with the propellers off.
> The version for the old BNO055 is the commit before this one.
> Do not use `pid` or `dstat` here: the UART task stack is too small and the board can
> freeze (fixed on `main`). Commands go only over the ST-Link, so start the Jetson bridge
> with `--port rtt`. Bluetooth does not work with this build.
>
> `make -f Makefile.linux JETSON_RAW=1 JETSON_USART6=1 RTT=1 SWD_LINK=1 TELEOP=1 -j8`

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
| Attitude / yaw | **Adafruit BNO055** NDOF on I2C1 (`APP_USE_BNO055=1`) |
| Cruise + heading hold | Done — survives BT drop |
| `startvideo` mission | Done — dive → forward → **clockwise IMU ~180°** → return |
| `videohc` timed turn | Done — open-loop yaw alternative |
| Pitch hold | Code ready; default **only** in `pitchhold` test mode |
| PC logging | `rov_telemetry_*.csv`, `yaw_debug_*.csv`, `depth_debug_*.csv` |

Legacy MPU6050 + HW-290 mag path remains in the tree behind `#if !APP_USE_BNO055`.

## Hardware

- STM32F411CEU6 BlackPill @ 100 MHz + FreeRTOS
- HC-06 (USART1)
- **Adafruit BNO055** (I2C1: PB6 SCL, PB7 SDA) — replace MPU6050/HW-290 for yaw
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
- **Yaw turns** — `left` / `right` / `yaw180` closed-loop on BNO055 yaw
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
yawhold on|off / left 90 / right 90 / yaw180
pitchhold on|off
yawpid / pitchpid / pid
mstop / quiet on|off / watch on|off / logs
```

GUI: `Tools/rov_gui.py`. Ascii spam is quiet by default; CSVs still record while
Bluetooth is connected.

## Build and flash

1. Open the project in STM32CubeIDE (or build `Debug/` with the GNU ARM toolchain).
2. Flash `Debug/STM32_ROV_SD300_HC06.elf` over ST-Link.
3. Confirm LED heartbeat before enabling propulsion power.

Key sources: `Core/Src/freertos.c`, `Core/Src/bno055.c`, `Core/Src/movement.c`,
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
