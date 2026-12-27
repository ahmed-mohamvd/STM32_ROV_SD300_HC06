# Re-tuning the PID after the mechanical redesign

The new frame changes mass, buoyancy, centre of gravity vs centre of buoyancy,
drag, and maybe thruster positions. All of these change the PID, so the old gains
(`Kp 2.0 Ki 0.05 Kd 1.5`, hover `150`) are **only a starting point**. Work in
this order. Each step depends on the one before it.

| # | Step | Where | Plan / command | Done when |
|---|---|---|---|---|
| 0 | Wiring, flash raw build, bridge up | bench | `rov flash --u6`, `rov start`, `rov st` | `rov st` shows link ok, RD/RI lines arriving |
| 1 | Motor directions and signs | bench, dry | `m1+` … `m8+`, `s1-` … | every thruster pushes the logical way |
| 2 | Sensor noise baseline | bench, dry | `rov plan bench_noise` + `rov analyze` | no spikes with motors on (or fixed) |
| 3 | IMU calibration | bench | watch `imu[sys gyr acc mag]` | all **3** before going in the water |
| 4 | Ballast / trim | pool | by eye + step 5 | slightly positive, level |
| 5 | Hover bias | pool | `rov plan depth_hold` | mean I term near 0 |
| 6 | Depth Kp → Kd → Ki | pool | `rov plan depth_steps` × N | overshoot < 15 %, settles < 5 s, no oscillation |
| 7 | Yaw (then pitch) | pool | `rov plan yaw_hold` | holds heading ±5° without weaving |
| 8 | Make permanent | Jetson | edit `Core/Inc/app_mode.h`, `rov flash --u6` | `rov pid` after reboot shows the new gains |

> Live gains (`pid`, `yawpid`, `dtune`) are lost on reboot. Write every good set
> into the tuning log (bottom of this file) the moment you find it.

## Units used by this firmware (read once)

* Output `u` is in **permille**: 1000 = full vertical thrust = ±300 µs around 1500 µs.
  Positive = **push down** (`APP_DEPTH_HOLD_HEAVE_DIRECTION = +1`).
* `u = hover + 1000·Kp·e + I + D`, where `e = target − depth` in metres (positive = need to go deeper).
  * **Kp 2.0**: 0.5 m error → full thrust. 0.1 m error → 200 permille (60 µs).
  * **Ki**: permille per metre-second, clamped to ±300 (`dtune ... iclamp`), and only active within 0.3 m of target.
  * **Kd**: per m/s of measured vertical speed. Kd 1.5 at 0.2 m/s → 300 permille of braking.
* Extra shaping (`dtune <hover> <deadband_m> <slew> <margin_m> <iclamp> <izone_m>`): no P inside the 4 cm deadband, output slew 1500 permille/s, no push-down when more than 0.3 m too deep.

## Step 1: motors (dry)

```bash
rov clear; rov arm
rov m1+        # each spins ~2.5 s; check it pushes the hull the right way
...            # m1..m4 vertical (+ = down), m5..m8 horizontal (+ = forward-ish)
rov s2-        # flip one motor live if it is backwards, then put it in app_mode.h (APP_MOTOR_SIGN_*)
rov disarm
```

## Step 2: is there a spike/noise problem? (dry, ~75 s)

```bash
rov plan bench_noise      # 15 s quiet, then pulses every motor, then 10 s quiet
rov analyze               # report + plots in ~/rov_logs/latest/analysis/
```
The report says whether depth or heading spike **when a motor runs**, and whether
the spike is in the raw ADC (D1), in both ADC channels (corrupted read), or comes
with I2C errors or bus recoveries. **Fix noise before tuning.** A PID tuned on
spiky data is tuned to the noise. Typical fixes are listed in the report
(I2C cable away from ESC wires, twisted with GND, decoupling at the sensor,
2.2–4.7 kΩ pull-ups). For heading jumps, calibrate the IMU or keep it away from motor wires.

Known issue: a single depth spike ≥ 12 cm is **not filtered**. The controller
snaps its filter to the raw value (`APP_DEPTH_HOLD_MEASUREMENT_JUMP_M`). The
report counts these as "filter snaps". If they appear, the fix is a median-of-3
or reject-once gate in firmware. Decide that with the data; it is not changed yet.

## Step 3: IMU calibration

The old logs show the BNO055 at **mag 0 / sys 0 about 98 % of the time**. With an
uncalibrated magnetometer the heading can step by several degrees without the
robot moving, and the yaw PID chases it. Before every water run, move the robot
slowly in a figure-8 and rotate it on each axis until the dashboard shows
`sys3 gyr3 acc3 mag3`. A calibration lost after power-off must be repeated, until
offset saving is added to the firmware.

## Step 4: ballast and trim

Aim for **slightly positive buoyancy** (it rises slowly with motors off: this is
the failsafe), level in pitch and roll. Whatever ballast you add, log it with
`rov mark "..."`.

## Step 5: hover bias (pool)

```bash
rov pid 2.0 0.05 1.5          # known-safe start
rov plan depth_hold           # 0.5 m for 60 s, then surfaces
rov analyze
```
In section 4 of the report, look at the **mean I** while holding:
* `I` settles at, say, `+120` → the hull needs 120 permille more push-down than
  the bias gives. New hover = old hover + 120. Example: `rov dtune 270 0.04 1500 0.3 300 0.3`.
* `I` pinned at ±300 (the clamp) → the bias is far off: change hover by 200 and repeat.
* Repeat until mean I is within about ±50. The integral then only trims and doesn't carry the load.

## Step 6: depth gains (pool, one change at a time)

Each trial: set the gains, then run the step plan, then analyze.
```bash
rov pid <kp> <ki> <kd>
rov plan depth_steps          # 0.4 → 0.8 → 0.4 m, 30 s each (~2 min), surfaces at the end
# robot surfaces, Wi-Fi reconnects, then:
rov analyze                   # rise time, overshoot, settle time, final error, oscillation period
```
1. **Kp first, Ki 0, Kd small** (start `pid 1.0 0 0.5`). Raise Kp by ~30 % per trial
   until the step overshoots or starts to oscillate. Note that Kp (`Kp_osc`) and the
   oscillation period (`T`) from the report. Use **Kp ≈ 0.6 × Kp_osc**.
2. **Kd** removes overshoot. Start at about `Kp × T / 8` and raise by 20 % per trial
   while overshoot drops. If the report says *"D term noisier than P"*, you've
   gone too far (or the depth signal is noisy). Back off, or lower `APP_DEPTH_HOLD_KN`.
3. **Ki last**, small: 0.02 → 0.05 → 0.1, only to remove the final error. If the
   step response gets slower and overshoots late, Ki is too big.
4. Targets: overshoot < 15 %, settles (±5 cm) in < 5 s, final error < 3 cm, `u`
   not saturated except right after a step.

| Symptom in report / plot | Change |
|---|---|
| slow, never overshoots, big final error | Kp +30 % |
| overshoot > 25 % | Kd +20 % (or Kp −20 %) |
| keeps oscillating, period > 2 s | Kp −25 % |
| fast jitter, D noisy | Kd −30 % or KN 10 → 5 |
| ends 5–10 cm off target | Ki up a little, or fix hover (step 5) |
| sinks or rises as soon as hold engages | hover bias wrong (step 5) |
| goes the wrong way | STOP. Check heave direction / motor signs (step 1) |

## Step 7: yaw and pitch

`rov yawpid <kp> <ki> <kd>`, then `rov plan yaw_hold`, then `rov analyze`. Start from the
current `0.05 0 0`. If a correction turns the wrong way: `rov yawdir -`. Same
method as depth: Kp until it weaves, back off, then a little Kd. Pitch: `pitchpid`
in `pitchhold` mode. Heading jumps in the report mean calibrate the IMU first (step 3).

## Step 8: make it permanent

Edit `Core/Inc/app_mode.h`:
```c
#define APP_DEPTH_HOLD_KP   <kp>
#define APP_DEPTH_HOLD_KI   <ki>
#define APP_DEPTH_HOLD_KD   <kd>
#define APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE  (<hover>)
#define APP_YAW_HOLD_KP ...
```
Then `rov flash --u6` (or `rov flash` for the colleague's 9600 / HC-06 build),
and `rov pid` to confirm. Commit to git with the date and the session folder name.

## Safety rules (every session)

* ESTOP is always reachable: the dashboard button, the **Esc** key, or `rov estop`. A running plan stops with ESTOP on any error.
* Underwater there is **no** link to the laptop. Only start plans that end at the surface (all templates do). Max plan length is 15 min.
* Never flash while armed (`rov flash` forces ESTOP first).
* After a reboot or flash, the bridge forces ESTOP. Re-`clear` / `arm` on purpose.
* If something looks wrong, `rov estop` first and analyse later. Every byte is already logged.

## Tuning log (fill in)

| date | session folder | hover | Kp | Ki | Kd | overshoot | settle | final err | notes |
|---|---|---|---|---|---|---|---|---|---|
| 2026-12-17 | (old frame) | 150 | 2.0 | 0.05 | 1.5 | | | | pre-redesign defaults |
