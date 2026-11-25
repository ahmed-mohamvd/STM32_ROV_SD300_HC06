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

```
clear
arm
depth 0.5
cruise on
```

What happens:

1. Depth hold starts (dives toward 0.5 m).
2. Cruise **waits** until depth is stable (~±8 cm for ~1.5 s).
3. Then locks **current yaw as target** and drives **forward**.
4. If Bluetooth drops, **mission should keep running** (depth + cruise) on the latest ELF.
5. Stop only with `mstop` / `cruise off` / `disarm` / estop when link is up again.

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
