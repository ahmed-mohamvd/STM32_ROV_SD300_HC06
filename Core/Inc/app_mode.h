#ifndef APP_MODE_H
#define APP_MODE_H

/*
 * HC-06 integration build:
 * - sensors + IMU/mag telemetry stay active over Bluetooth
 * - depth-hold PID drives vertical thrusters
 * - motion modes (forward/back/yaw180) may drive horizontals with depth-hold
 * - PWM is hard-clamped around 1500 us for first live tests
 */
/* 1 = Adafruit BNO055 on I2C1 (replaces MPU6050 + HW-290 yaw path). */
#define APP_USE_BNO055                          1U
#define APP_SENSOR_TASK_ENABLED        1U
#define APP_MOTOR_NEUTRAL_TEST         0U
#define APP_SINGLE_MOTOR_TEST_ENABLED  1U
#define APP_MOTOR_OUTPUTS_ENABLED      1U
/* Live depth-hold thrust clamp around neutral 1500 us. Hard ceiling is 300 us. */
#define APP_MOTOR_OUTPUT_LIMIT_US      300U
/* Laptop surge/sway/yaw axes stay ignored; firmware motion modes inject them. */
#define APP_MANUAL_HORIZONTAL_ENABLED  0U
#define APP_MOTION_MODES_ENABLED       1U
/* Open-loop surge for forward/backward pool tests (permille). */
#define APP_MOTION_SURGE_PERMILLE      550
/* Open-loop strafe (sideways) for LEFT/RIGHT strafe tests (permille). */
#define APP_MOTION_SWAY_PERMILLE       450
/* Keep mag yaw locked while surging/strafing so thruster imbalance does not drift. */
#define APP_MOTION_HEADING_HOLD_ENABLED 1U
/* Any motion mode (fwd/cruise/yawhold/…) keeps running if Bluetooth drops.
 * Laptop link timeout used to cancel FWD after ~0.5 s of silence. */
#define APP_MOTION_SURVIVES_LINK_LOSS  1U
#define APP_CRUISE_SURVIVES_LINK_LOSS  APP_MOTION_SURVIVES_LINK_LOSS
/* If depth-hold is also on, wait until depth is stable before locking yaw
 * and applying surge — so "arm + depth 0.5 + cruise on" together still
 * captures heading at the target depth, not at the surface. */
#define APP_CRUISE_WAIT_DEPTH_SETTLE   1U
#define APP_CRUISE_DEPTH_SETTLE_BAND_M 0.08f
#define APP_CRUISE_DEPTH_SETTLE_MS     1500U
/* Default turn for the LEFT / RIGHT commands (degrees) and safety timeout. */
#define APP_MOTION_TURN_DEFAULT_DEG    90.0f
/* Extra time so a soft video 180 can finish without YAW TIMEOUT. */
#define APP_MOTION_TURN_TIMEOUT_MS     25000U

/* One-shot video run: dive → latch yaw → cruise out T → 180° → cruise back T.
 * Command: STARTVIDEO <depth_m> <time_s>  (aliases on PC: startvideo / video). */
#define APP_VIDEO_MISSION_ENABLED      1U
#define APP_VIDEO_MIN_LEG_S            3.0f
#define APP_VIDEO_MAX_LEG_S          300.0f
/* Forward legs in STARTVIDEO (outbound + return). Higher than normal cruise. */
#define APP_VIDEO_SURGE_PERMILLE       650
/* Soft cap on IMU 180° yaw cmd during STARTVIDEO turn (slower spin). */
#define APP_VIDEO_TURN_YAW_CMD_LIMIT_PERMILLE  300
/* Video dive→forward: looser/faster than normal cruise settle so verticals
 * keep working while surge starts sooner (was waiting ~1.5 s inside 8 cm). */
#define APP_VIDEO_DEPTH_SETTLE_BAND_M  0.20f
#define APP_VIDEO_DEPTH_SETTLE_MS      600U
/* Video IMU turn: +1 = RIGHT/clockwise, -1 = LEFT/CCW (same sign as RIGHT/LEFT).
 * Extra is added under 179° so Wrap180 does not flip to the other side. */
#define APP_VIDEO_TURN_SIGN            1
#define APP_VIDEO_TURN_EXTRA_DEG       10.0f

/* Hardcoded-turn video: open-loop right yaw for N seconds (no IMU 180),
 * then settle, then latch a NEW IMU heading for the return leg.
 * Command: VIDEOHC <depth_m> <leg_s> <turn_s> [yaw_permille] [settle_s] */
#define APP_VIDEO_HC_DEFAULT_YAW_PERMILLE  250
#define APP_VIDEO_HC_MAX_YAW_PERMILLE      600
#define APP_VIDEO_HC_MIN_TURN_S            0.3f
#define APP_VIDEO_HC_MAX_TURN_S           30.0f
#define APP_VIDEO_HC_DEFAULT_SETTLE_S      3.0f
#define APP_VIDEO_HC_MIN_SETTLE_S          0.5f
#define APP_VIDEO_HC_MAX_SETTLE_S         15.0f

/* Runtime command and telemetry link. 1 selects the sealed-hull HC-06 link on
 * USART1 (PA9/PA10, 9600 baud, 8 data bits + even parity, one stop bit).
 * 0 selects the wired USART6/USB-TTL development link at 115200 8N1. */
#define APP_COMM_USE_HC06              1U

/* Closed-loop depth hold is requested from the HC-06 console with arm+depth.
 * The PWM clamp above remains the last thrust boundary. */
#define APP_DEPTH_HOLD_ENABLED                  1U
/* Once depth-hold is latched from the laptop, keep chasing the target even if
 * Bluetooth drops (expected underwater). Clear only on disarm/estop/sensor fault. */
#define APP_DEPTH_HOLD_SURVIVES_LINK_LOSS       1U
/*
 * Classic depth PID (same units as bare-metal PIDGainInit):
 *   PIDGainInit(ts, sat=1, ke=1, ku=100, kp, ki, kd, kn=10)
 * then u_us = out*2 +/- boost, clamp +/-pwm_limit.
 * Tune live with: pid 0.2 0.0 0.0  (floats, max 50)
 */
#define APP_DEPTH_HOLD_KP                       0.2f
#define APP_DEPTH_HOLD_KI                       0.0f
#define APP_DEPTH_HOLD_KD                       0.0f
#define APP_DEPTH_HOLD_KE                       1.0f
#define APP_DEPTH_HOLD_KU                     100.0f
#define APP_DEPTH_HOLD_SAT                      1.0f
#define APP_DEPTH_HOLD_KN                      10.0f
#define APP_DEPTH_HOLD_SAMPLE_TIME_S            0.02f
#define APP_DEPTH_HOLD_PWM_BOOST_US            80.0f
/* Extra boost only when rising (ROV is heavy; lift needs more than dive). */
#define APP_DEPTH_HOLD_RISE_BOOST_US          140.0f
#define APP_DEPTH_HOLD_PWM_LIMIT_US           300.0f
/*
 * Constant upward heave while depth-hold is active (permille, same sign as
 * rise: negative when APP_DEPTH_HOLD_HEAVE_DIRECTION = +1). Keeps the heavy
 * ROV from sinking when the depth error enters the deadband. Raise toward
 * -600 if it still sinks; lower toward -200 if it creeps up.
 */
#define APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE   (-400)
/* Light LPF only used if APP_KALMAN_ENABLED is 0. */
#define APP_DEPTH_HOLD_MEASUREMENT_TAU_S        0.12f
/* Ignore depth error inside this band so zero-noise does not spin thrusters. */
#define APP_DEPTH_HOLD_ERROR_DEADBAND_M         0.04f
/* If raw depth jumps more than this vs filter, snap filter (hand lift / surge). */
#define APP_DEPTH_HOLD_MEASUREMENT_JUMP_M       0.12f

/* 1D Kalman on depth + attitude (roll/pitch) + yaw (gyro predict, mag/accel update). */
#define APP_KALMAN_ENABLED                      1U
/* Process / measurement noise (tune: larger R = trust sensor less / smoother). */
#define APP_KALMAN_DEPTH_Q                      1.0e-4f
#define APP_KALMAN_DEPTH_R                      2.5e-3f
#define APP_KALMAN_ATTITUDE_Q                   2.0e-3f
#define APP_KALMAN_ATTITUDE_R                   2.5e-2f
#define APP_KALMAN_YAW_Q                        5.0e-2f
#define APP_KALMAN_YAW_R                        4.0f
/* Effectively no slew: heave tracks PID immediately. */
#define APP_DEPTH_HOLD_OUTPUT_RATE_PER_S     20000.0f
#define APP_DEPTH_HOLD_MAX_SETPOINT_M           5.0f
#define APP_DEPTH_HOLD_SENSOR_STALE_MS         500U

/* +1 / -1 flips vertical thruster direction for depth hold.
 * Set to -1 so the ROV descends when target depth is below current depth. */
#define APP_DEPTH_HOLD_HEAVE_DIRECTION          1

/* Classic yaw PID for in-place 180° turn (mag yaw). Same gain style as depth. */
#define APP_YAW_HOLD_ENABLED                    1U
/* Gentle yaw: a little Ki removes steady drift; Kd damps weave. */
#define APP_YAW_HOLD_KP                         0.05f
#define APP_YAW_HOLD_KI                         0.00f
#define APP_YAW_HOLD_KD                         0.00f
#define APP_YAW_HOLD_KE                         1.0f
#define APP_YAW_HOLD_KU                       100.0f
#define APP_YAW_HOLD_SAT                        1.0f
#define APP_YAW_HOLD_KN                        10.0f
#define APP_YAW_HOLD_SAMPLE_TIME_S              0.02f
#define APP_YAW_HOLD_DEADBAND_DEG               4.0f
/* Was 10° — turn declared done early → return path a few deg off. */
#define APP_YAW_HOLD_COMPLETE_DEG               5.0f
#define APP_YAW_HOLD_PWM_BOOST_US              20.0f
#define APP_YAW_HOLD_PWM_LIMIT_US             120.0f
/* Log 2026-11-25: error and cmd same sign while yaw ran away → invert. */
#define APP_YAW_HOLD_DIRECTION                 (-1)
/* While cruising, cap yaw soft so surge dominates (straight line first). */
#define APP_CRUISE_YAW_CMD_LIMIT_PERMILLE       300
#define APP_YAW_SENSOR_STALE_MS               300U

/* Pitch hold from IMU (front/rear vertical differential).
 * Target 0° = keep level. Flip APP_PITCH_HOLD_DIRECTION if nose fights wrong.
 * IN_MOTION=0 → pitch PID only in pitchhold test mode (cruise/video stay clean).
 * Set IN_MOTION=1 later when pool pitch leveling is wanted with cruise. */
#define APP_PITCH_HOLD_ENABLED                  1U
#define APP_PITCH_HOLD_IN_MOTION                0U
#define APP_PITCH_HOLD_TARGET_LEVEL             1U
#define APP_PITCH_HOLD_KP                       0.20f
#define APP_PITCH_HOLD_KI                       0.02f
#define APP_PITCH_HOLD_KD                       0.05f
#define APP_PITCH_HOLD_KE                       1.0f
#define APP_PITCH_HOLD_KU                     100.0f
#define APP_PITCH_HOLD_SAT                      1.0f
#define APP_PITCH_HOLD_KN                      10.0f
#define APP_PITCH_HOLD_SAMPLE_TIME_S            0.02f
/* Wider band so small hand-yaw / noise does not twitch verticals (~was 3). */
#define APP_PITCH_HOLD_DEADBAND_DEG             5.0f
#define APP_PITCH_HOLD_PWM_BOOST_US            25.0f
#define APP_PITCH_HOLD_PWM_LIMIT_US           150.0f
#define APP_PITCH_HOLD_DIRECTION                1
#define APP_PITCH_CMD_LIMIT_PERMILLE          400
#define APP_PITCH_SENSOR_STALE_MS             300U

/* Per-motor spin sign for vertical thrusters (+1 normal, -1 reverse one motor).
 * If one thruster spins opposite to the other three, set only that one to -1. */
#define APP_MOTOR_SIGN_V_FL                     1
#define APP_MOTOR_SIGN_V_FR                     -1  /* odd spinner: m2 / V_FR */
#define APP_MOTOR_SIGN_V_RL                     -1
#define APP_MOTOR_SIGN_V_RR                     -1

/* Same idea for the four horizontal thrusters (m5..m8). Logical "+" must push
 * the ROV forward-ish (m5+ ... m8+). If one pushes backward, set it to -1
 * here or live with s5- .. s8-. */
/* Diagonal pair signs so pure surge is [hi,lo,lo,hi] (no net yaw torque).
 * Previous RR=-1 made three motors one way and one the other → circle. */
#define APP_MOTOR_SIGN_H_FL                     -1
#define APP_MOTOR_SIGN_H_FR                     -1
#define APP_MOTOR_SIGN_H_RL                     1
#define APP_MOTOR_SIGN_H_RR                     -1

#if (APP_MOTOR_NEUTRAL_TEST != 0U) && (APP_MOTOR_OUTPUTS_ENABLED != 0U)
#error "Neutral-test mode cannot enable commanded motor outputs"
#endif

#if (APP_MOTOR_OUTPUT_LIMIT_US > 300U)
#error "Motor validation limit cannot exceed the configured PWM range"
#endif

#if (APP_DEPTH_HOLD_HEAVE_DIRECTION != 1) && \
    (APP_DEPTH_HOLD_HEAVE_DIRECTION != -1)
#error "Depth hold heave direction must be +1 or -1"
#endif

#if (APP_MOTOR_SIGN_V_FL != 1) && (APP_MOTOR_SIGN_V_FL != -1)
#error "V_FL motor sign must be +1 or -1"
#endif
#if (APP_MOTOR_SIGN_V_FR != 1) && (APP_MOTOR_SIGN_V_FR != -1)
#error "V_FR motor sign must be +1 or -1"
#endif
#if (APP_MOTOR_SIGN_V_RL != 1) && (APP_MOTOR_SIGN_V_RL != -1)
#error "V_RL motor sign must be +1 or -1"
#endif
#if (APP_MOTOR_SIGN_V_RR != 1) && (APP_MOTOR_SIGN_V_RR != -1)
#error "V_RR motor sign must be +1 or -1"
#endif

#endif /* APP_MODE_H */
