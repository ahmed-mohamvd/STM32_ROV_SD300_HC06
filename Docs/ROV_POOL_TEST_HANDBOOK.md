# STM32 ROV — Pool / Cruise Handbook

Project: `STM32_ROV_SD300_HC06`  
Board: STM32F411 (Black Pill) · Link: HC-06 Bluetooth · GUI: `py Tools\rov_gui.py COM10`

---

## 1. Flash this firmware

```
C:\Users\ahmed\Documents\ROV\STM32_ROV_SD300_HC06\Debug\STM32_ROV_SD300_HC06.elf
```

Use STM32CubeIDE / ST-Link. After flash, power-cycle the ROV.

---

## 2. Pool video command sequence

One-shot mission (depth + leg time only):

```
clear
arm
startvideo 0.5 20
```

Aliases: `video 0.5 20` · `starsvideo 0.5 20`  
GUI: **Start Video** (depth m + time s fields).

What happens:

1. Depth hold dives toward the target (e.g. 0.5 m).
2. Waits until depth is stable (~±8 cm for ~1.5 s).
3. Locks **current IMU yaw**, cruises **forward** for the leg time (e.g. 20 s).
4. Turns **180°** in place (`VIDEO TURN` → then `VIDEO RETURN`).
5. Cruises forward again for the same leg time (back toward the start).
6. Stops surge, keeps depth hold (`VIDEO DONE`).
7. If Bluetooth drops mid-run, mission keeps going on the latest ELF.
8. Abort with `mstop` / Stop video / `disarm` / estop when the link is up.

Hardcoded-turn video (no IMU 180 — timed right yaw, then settle + new IMU):

```
clear
arm
videohardcoded 0.5 20 1.5 250 2
```

Params: depth_m · leg_s · turn_s · yaw_speed(+right) · settle_s  
GUI: **Video_hardcoded**. STM32: `VIDEOHC START` → `OUT` → `HTURN` → `SETTLE` → `RETURN` → `DONE`.

Manual cruise (no auto 180/return) still works:

```
clear
arm
depth 0.5
cruise on
```

---

## 3. Console / GUI

- GUI: `cd C:\Users\ahmed\Documents\ROV\STM32_ROV_SD300_HC06` then `py Tools\rov_gui.py COM10`
- Same protocol as the text console — either is fine.
- Only **one** program may open COM10.

---

## 4. Logs (CSV)

Written next to the project when GUI/console runs:

| File | Contents |
|------|----------|
| `rov_telemetry_YYYYMMDD_HHMMSS.csv` | depth, roll, pitch, yaw, status |
| `yaw_debug_YYYYMMDD_HHMMSS.csv` | target, yaw, error, cmd, LEFT/RIGHT/HOLD, IMU raw, m5–m8 |

Notes:

- CSV is recorded **on the PC**. If BT disconnects, **logging pauses** (gaps). The robot can still move.
- `target_deg` must stay fixed in cruise. `yaw_deg` moves when you twist the hull.
- In open-loop `forward`, `target_deg` is logged as `0` (no heading lock).

---

## 5. Yaw / straight-line tuning

Soft defaults (latest ELF):

- `APP_YAW_HOLD_KP` ≈ 0.08  
- Cruise yaw cmd limit ±200  
- Deadband ~8°  

If it still snakes in water:

```
yawpid 0.05 0.0 0.02
```

Polarity: if it spins the wrong way when correcting:

```
yawdir-
```
or `yawdir+`

---

## 6. Motors (horizontal m5–m8)

On pure surge (yaw cmd ≈ 0), PWM should look roughly **two high / two low** (balanced forward), not three-vs-one.

If one thruster pushes the wrong way, flip that motor only (`s5-` … `s8-` live, or `APP_MOTOR_SIGN_H_*` in `Core/Inc/app_mode.h`).

---

## 7. Why it used to stop and sink

Old firmware: BT link timeout (~0.5 s) cancelled motion → vertical thrusters stopped → heavy ROV sank.

Latest ELF: motion + depth **latched** across link loss; transient sensor faults must not wipe the mission.

---

## 8. Dry vs water

| Dry | Water |
|-----|--------|
| Flash OK, yaw lock, ESC sound, CSV | Straight cruise, depth, BT under water |

Pool test is the real check for the video run.

---

## 9. After Jetson

Bluetooth/WiFi RF do **not** work well underwater. Options:

- Tether (Ethernet/serial) for live control, or  
- Fully autonomous mission on Jetson/STM32 after surface start.

---

## 10. Chat / backup note

Cursor chats stay on the laptop unless you Share/export.  
This handbook + the repo are what you need tomorrow — not the full chat.

Key paths:

- Project: `C:\Users\ahmed\Documents\ROV\STM32_ROV_SD300_HC06`
- ELF: `Debug\STM32_ROV_SD300_HC06.elf`
- GUI: `Tools\rov_gui.py`
- Settings: `Core\Inc\app_mode.h`
