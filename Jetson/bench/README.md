# ROV PID bench — Jetson + laptop setup and daily use

```text
 LAPTOP (any OS, nothing to install)          JETSON ORIN NANO (in the ROV)            BLACK PILL STM32F411
 ───────────────────────────────────          ─────────────────────────────            ────────────────────
 terminal:  ssh  ─────── Wi-Fi / USB-C ─────► tmux ► claude  (Claude Code)
 browser:   http://localhost:8765  ◄─ tunnel─ rov_bridge.py (always running) ── UART ─► USART1  PA9/PA10
                                              │  logs ~/rov_logs/<session>/*.csv        (pins 8/10, GND 6)
                                              └─ st-flash ──────────── ST-Link USB ───► SWD (flashing)
```

Wi-Fi does not work underwater. The bridge and its test plans run **on the
Jetson** and keep recording while the link is down. The laptop only watches
and starts things when the ROV is at the surface.

## 1. Wiring (once)

| Jetson 40-pin header | Black Pill | Note |
|---|---|---|
| pin 8  (UART1 TX) | **PA10** (USART1 RX) | TX goes to RX |
| pin 10 (UART1 RX) | **PA9**  (USART1 TX) | RX goes to TX |
| pin 6  (GND)      | GND | **required** |
| ST-Link SWDIO / SWCLK / GND (/ 3V3) | SWDIO / SWCLK / GND | ST-Link USB goes into the Jetson |

* **Remove the HC-06 from PA9/PA10.** Two devices cannot share those pins, and an
  unpowered HC-06 pulls both lines to 0 V. Both sides use 3.3 V logic, so no
  level shifter is needed.
* Device on the Jetson: `/dev/ttyTHS1` (UART controller 3100000 = header pins 8/10).

## 2. Jetson setup (once, already done on deeptech-jetson)

```bash
~/rov_fw_v3/STM32_ROV_SD300_HC06/Jetson/bench/setup_jetson.sh   # checks everything, prints FIX lines
```
Already applied: user in `dialout` and `plugdev`, ST-Link udev rules, toolchain,
`rov` on the PATH, `tmux` installed, and all saved Wi-Fi networks set to
**reconnect forever** (autoconnect-retries 0, power-save off).

Optional: start the bridge automatically at boot, so it records even if the Jetson reboots:
```bash
sudo loginctl enable-linger $USER
mkdir -p ~/.config/systemd/user && cp ~/rov_fw_v3/STM32_ROV_SD300_HC06/Jetson/bench/rov-bridge.service ~/.config/systemd/user/
systemctl --user enable --now rov-bridge
```
To add the pool hotspot and prefer it over other networks:
`nmcli dev wifi connect "<name>" password "<pw>"`, then
`nmcli con modify "<name>" connection.autoconnect-priority 10 connection.autoconnect-retries 0`.

## 3. Laptop (any laptop, nothing to install)

Windows 10/11 (PowerShell), macOS and Linux all ship `ssh`.

| Situation | Command |
|---|---|
| Robot at the surface, same Wi-Fi | `ssh -L 8765:localhost:8765 ahmed@deeptech-jetson.local` |
| `.local` name does not resolve (some Windows setups) | use the IP from the router/hotspot list, e.g. `ssh -L 8765:localhost:8765 ahmed@192.168.0.107` |
| On the bench with a cable | USB-C cable laptop to Jetson: `ssh -L 8765:localhost:8765 ahmed@192.168.55.1` |
| Different networks | Tailscale on both machines: `ssh -L 8765:localhost:8765 ahmed@100.73.157.104` |

Then open **http://localhost:8765** in the laptop's browser for the live dashboard
(plots, ESTOP button, PID boxes, event log). The `-L` part carries it through SSH,
so the control page is never exposed on the network.

Inside SSH, always work in tmux so nothing dies when the Wi-Fi drops:
```bash
tmux new -A -s rov          # re-run the same command after reconnecting: you are back where you were
cd ~/rov_fw_v3/STM32_ROV_SD300_HC06
claude                      # Claude Code; it knows this bench (skill: rov-pid-tuning)
```

## 4. Daily use

```bash
rov start                   # bridge on (starts in EMERGENCY STOP, finds 9600 or 230400 baud by itself)
rov st                      # link / mode / depth / IMU calibration / spike counters
rov watch                   # live one-line status
rov flash --raw             # flash the raw-logging build (230400). 'rov flash' = original 9600 build
rov clear; rov arm; rov depth 0.5; rov pid 2 0.05 1.5   # same commands as the HC-06 console
rov mark "added 200 g ballast"                           # note in the log
rov plan depth_steps        # run a test plan INSIDE the bridge (keeps going underwater)
rov plan status | rov plan abort                          # abort = EMERGENCY STOP
rov analyze                 # spike / noise / PID report of the latest session
rov estop                   # (or Esc / the red button on the dashboard)
rov stop                    # bridge off (sends ESTOP first)
```

Plans live in `plans/*.plan`: one command per line, plus `wait <seconds>` and `# comment`.
Templates: `bench_noise` (dry), `depth_hold`, `depth_steps`, `yaw_hold`. A plan
starts a new log session, stops with ESTOP on any error, has a 15-minute cap,
and if it ends while still armed it surfaces (`depth 0`) and disarms.

## 5. Firmware builds

| Build | Command | Link | Raw stream | Use |
|---|---|---|---|---|
| original | `rov flash` | 9600 8E1 | off (`raw on` possible, but too slow) | colleague / HC-06 console, same behaviour as before |
| Jetson raw | `rov flash --raw` | 230400 8E1 | **on**: RD 10 Hz, RI 50 Hz, RP 10 Hz | tuning and spike hunting |

Both builds have **identical control behaviour**. The raw build only changes the
UART speed and adds output lines. The flash before this work was backed up to
`~/rov_fw_backups/flash_before_jetson_*.bin` (restore with
`st-flash write <file> 0x08000000`). STM32CubeIDE on Windows still works as
before (`Debug/`).

## 6. What gets recorded (`~/rov_logs/<session>/`, `~/rov_logs/latest`)

| File | Rate | Content |
|---|---|---|
| depth_raw.csv | 10 Hz | every MS5837 read: raw D1/D2 ADC, Pa, °C×100, depth mm, ok, I2C errors, bus recoveries, UART errors, stream drops |
| imu_raw.csv | 50 Hz | BNO055 heading/roll/pitch, raw accel (÷100 = m/s²), gyro (÷16 = dps), mag (÷16 = µT), CALIB_STAT |
| depth_pid.csv | 10 Hz | setpoint, raw and filtered depth, velocity, P, I, D, output u, flags (1 snap, 2 failsafe, 4 over-depth, 8 rejected) |
| telemetry.csv | 10 Hz | binary telemetry plus the command state sent |
| motors.csv | 10 Hz | PWM M1..M8 |
| events.csv | – | commands, STM32 replies, marks, plan steps, live spike alerts |

PID tuning procedure: [`Docs/PID_RETUNE_GUIDE.md`](../../Docs/PID_RETUNE_GUIDE.md).
