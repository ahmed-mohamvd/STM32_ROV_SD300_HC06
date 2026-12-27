# Pool day flow: depth, then yaw

Current wiring: Jetson pins 8/10 ↔ Black Pill **A12/A11 (USART6)**, 230400 8N1.
Firmware: `rov flash --u6`. The bridge reads these settings itself from
`~/.config/rov/bridge_args`.

**Data is safe on power cut.** Every sensor file (`depth_raw`, `imu_raw`, `depth_pid`,
`yaw_dbg`, `motors`, …) is written to the SD card every 0.5 s. If the physical E-stop
cuts power, you lose at most the last half second. Logs are in `~/rov_logs/<time>_<plan>/`,
and `~/rov_logs/latest` points to the newest one.

## A. On land (15 min, once per day)

| # | Do | Check |
|---|---|---|
| 1 | Power on, `ssh -L 8765:localhost:8765 ahmed@deeptech-jetson.local`, `tmux new -A -s rov` | |
| 2 | `rov start` (skip if it's already running), `rov st` | **link ok**, IMU_DETECTED, DEPTH_DETECTED |
| 3 | Dashboard http://localhost:8765 | ESTOP button works |
| 4 | Props clear: `rov plan bench_noise`, then `rov last` | no depth spikes or heading jumps when motors run |
| 5 | Calibrate IMU: figure-8, then roll and turn slowly | `imu[sys3 gyr3 acc3 mag3]` |

If step 4 shows spikes when motors run, fix the wiring first. Tuning on noisy data doesn't work.

## B. Depth (in the water)

Each run: **set gains, then plan, then the robot surfaces, then `rov last`, then change one thing.**

| Stage | Command | Goal | Next |
|---|---|---|---|
| B1 hover bias | `rov pid 2.0 0.05 1.5`, then `rov plan depth_hold` | report section 4: mean **I** within ±50 | new hover = hover + mean I: `rov dtune <hover> 0.04 1500 0.3 300 0.3`, repeat |
| B2 Kp | `rov pid 1.0 0 0.5`, then `rov plan depth_steps` | it oscillates | raise Kp +30 % each run; when it oscillates, write down Kp_osc and period T and use **0.6 × Kp_osc** |
| B3 Kd | same plan | overshoot < 15 % | Kd starts at Kp·T/8, +20 % each run; stop when the report says "D noisier than P" |
| B4 Ki | same plan | final error < 3 cm | Ki 0.02, then 0.05, then 0.1 |

Done: overshoot < 15 %, settles to ±5 cm in < 5 s, no oscillation.
**Write the gains down** (`rov mark "GOOD depth kp.. ki.. kd.. hover.."`). They're lost on reset.

## C. Yaw (only after depth is done, the IMU shows mag3, and depth gains are re-sent)

| Stage | Command | Goal | Next |
|---|---|---|---|
| C1 direction | `rov yawpid 0.05 0 0`, then `rov plan yaw_hold`, push the hull by hand | it turns **back** | report says "error grows" → `rov yawdir -` |
| C2 Kp | same plan | report section 4b: > 90 % within ±5° | steady but off → Kp +30 %; weaving → back off 25 % |
| C3 Kd | same plan | no weaving after a push | add a small Kd |

## D. Make it permanent (on land)

Ask Claude Code: "put depth gains X and yaw gains Y into the firmware". It edits
`app_mode.h`, then you run `rov flash --u6` and `rov pid` / `rov yawpid` to confirm.

## If something goes wrong

| You see | Do |
|---|---|
| physical E-stop / power cut | power up, `rov st` (or `rov start`); the last run is already on disk, run `rov analyze` |
| link NO DATA | check the A11/A12 wires and GND; leave the Black Pill USB-C unplugged |
| IMU NOT DETECTED after a flash | power-cycle everything (ST-Link too) |
| robot goes the wrong way | ESTOP, then check motor signs (`m1+` …) or `yawdir` |
