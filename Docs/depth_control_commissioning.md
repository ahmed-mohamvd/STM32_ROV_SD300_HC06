# Depth-control commissioning

This document separates sensor validation, thruster-direction validation, and
PID tuning. Do not tune all three at once: a wrong depth sign or vertical
thruster sign can look like a bad PID and can make positive feedback.

## Confirmed hardware assumptions

- Controller: STM32F411CEU6 BlackPill.
- IMU: MPU6050 on the HW-290 board.
- Pressure sensor: configured as MS5837-30BA at I2C address `0x76`.
- Runtime pressure-sensor bus: I2C3, PA8 SCL and PB4 SDA, 100 kHz.
- Bluetooth service link: HC-06 on USART1, PA9 TX and PA10 RX.
- ESC: the photographed unit appears to be the generic/ZMR-style bidirectional
  brushless family marked LiPo 2S-6S and UBEC 5 V/3 A. Its exact PWM deadband
  is not printed on the case and must be measured.

The HW-290 silkscreen shows +X along the long/forward arrow and +Y to the left
when the text is upright. In the installation photograph, +X appears to point
towards the transparent nose of the ROV. Confirm this in telemetry before
enabling attitude control: nose-up must change pitch consistently, and rolling
the starboard side down must change roll consistently.

## Why the previous depth loop did not hold depth

The old loop was not a complete depth-hold controller:

1. `Ki` and `Kd` were both zero. With non-neutral buoyancy, a P-only controller
   returns to neutral at zero error and cannot maintain the steady thrust needed
   to hold depth.
2. A fixed `+/-80 us` dead-zone jump was added for every non-zero error. Close
   to the target, this behaves like bang-bang control and encourages oscillation.
3. The front vertical motors received `+u_depth`, while both rear motors
   received `-u_depth`. Unless the installed rear thrust directions are
   deliberately reversed, this produces pitch torque instead of common heave.
4. The sensor was started about every 100 ms, but the PID function ran as fast
   as the foreground loop using repeated old samples.
5. The old driver used fixed standard atmospheric pressure as zero. The new
   sensor task uses measured boot pressure as the surface reference.

## Mandatory sensor-only test

The ROV uses an integrated power board, so the ESCs and controller cannot be
powered separately. Flash the **sensor-validation build** first: it keeps all
eight ESC outputs actively locked at `1500 us`, and received motion commands
cannot reach the PWM outputs. Start with the MS5837 pressure face at the water
surface and wait for `DEPTH_VALID`.

Pair the HC-06 with the Windows laptop, find its outgoing COM port in Device
Manager, then run from the repository directory (replace `COM7` with the real
port):

```powershell
py -m pip install pyserial
py Tools\hc06_rov_console.py COM7
```

The console starts in Emergency Stop, saves every telemetry sample to a
timestamped CSV file, and shows depth, roll, pitch, yaw and status flags. Run
`ping` and expect `PONG`, then run `status`. `DEPTH_DETECTED`, `DEPTH_VALID`,
`IMU_DETECTED`, and `ATTITUDE_VALID` should be present before using the log to
check:

- increasing pressure produces increasing positive depth;
- the measured scale is within 10% of the known water depth;
- the zero offset is within 50 mm;
- readings remain valid throughout the test.

At the surface, allow the firmware to collect its boot pressure reference
before lowering the vehicle. The `arm` and `depth` console commands cannot
move a motor in this sensor-validation build.

Secure the complete ROV so an unexpected ESC fault cannot move it, keep hands
and loose objects away from every propeller, and keep the magnetic/main power
disconnect immediately reachable. If any motor turns instead of remaining
neutral at startup, cut power and do not continue the water test.

The pressure face must be exposed to water. If the sensor is inside the sealed
electronics tube with no pressure port, it can only measure the tube's air
pressure and cannot control vehicle depth.

## Vertical-thruster direction test

Restrain the ROV in shallow water. Test one motor at a time at no more than
`1500 +/- 50 us` and record whether `1550 us` pushes the vehicle up or down:

| Motor | Pin | Position | `1550 us` result |
|---|---|---|---|
| M1 | PA0 | vertical front-left | pending |
| M2 | PA6 | vertical front-right | pending |
| M3 | PB9 | vertical rear-left | pending |
| M4 | PB0 | vertical rear-right | pending |

All four depth commands must produce the same vehicle heave direction after
per-motor sign correction. Do not compensate for an incorrect motor sign by
changing PID gains.

## New controller behavior

The new controller:

- updates only when a new depth sample arrives;
- rejects depth data older than 200 ms;
- filters pressure-derived depth and the derivative term separately;
- differentiates the measurement, avoiding setpoint derivative kick;
- uses conditional-integration anti-windup;
- rate-limits the requested heave command;
- returns every thruster to neutral on invalid/stale depth or control failure;
- reports `CONTROL_FAULT` and `DEPTH_HOLD_ACTIVE` in telemetry;
- still applies the final validation limit of `1500 +/- 60 us`.

Initial gains in `Core/Inc/app_mode.h` are conservative starting values, not
final tuned values. `DEPTH_HOLD_ENABLE` and `ARM_REQUEST` must both be present
in a fresh command packet before closed-loop output is allowed.

## Tuning sequence

1. Adjust ballast until the unpowered ROV is close to neutral buoyancy and
   slightly positively buoyant.
2. Confirm depth sign and all four vertical motor signs.
3. Start with `Ki=0` and `Kd=0`; increase `Kp` until the response is firm but
   does not oscillate continuously.
4. Add a small `Kd` to reduce overshoot and vertical speed near the target.
5. Add `Ki` slowly until steady buoyancy error disappears.
6. Repeat at several targets, for example 0.20 m, 0.40 m, and 0.60 m.
7. Only then increase `APP_MOTOR_OUTPUT_LIMIT_US` in small steps.

Always keep a physical battery disconnect within reach and repeat link-loss
and emergency-stop tests after every material control change.
