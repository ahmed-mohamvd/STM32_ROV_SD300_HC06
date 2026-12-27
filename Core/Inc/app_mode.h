#ifndef APP_MODE_H
#define APP_MODE_H

/*
 * HC-06 integration build:
 * - sensors + IMU/mag telemetry stay active over Bluetooth
 * - depth-hold PID drives vertical thrusters
 * - motion modes (forward/back/yaw180) may drive horizontals with depth-hold
 * - PWM is hard-clamped around 1500 us for first live tests
 */
/* IMU on I2C1 (PB6 SCL, PB7 SDA). Set at most one to 1; both 0 = the legacy
 * MPU6050 + HW-290 path.
 * BNO08X: GY-BNO08X, own task (imu_service.c), no magnetometer.
 * BNO055: old Adafruit board, kept in the tree but not used. */
#define APP_USE_BNO08X                          1U
#define APP_USE_BNO055                          0U
#if APP_USE_BNO08X && APP_USE_BNO055
#error "Select only one IMU"
#endif
#define APP_USE_MPU6050 ((APP_USE_BNO08X == 0U) && (APP_USE_BNO055 == 0U))
#define APP_SENSOR_TASK_ENABLED        1U
#define APP_MOTOR_NEUTRAL_TEST         0U
#define APP_SINGLE_MOTOR_TEST_ENABLED  1U
/* Bench-only: on boot wait 10 s, then spin M1..M8 forward one at a time
 * (single-motor-test PWM, 2.5 s each, 2 s gap), then stop. Needs no UART.
 * OFF in every normal build; enabled only by `make AUTO_MOTOR_TEST=1`. */
/* Bench-only: also carry the USART1 link over the ST-Link (SEGGER RTT), see
 * rtt_link.h. OFF in every normal build; enabled only by `make RTT=1`. */
#ifndef APP_RTT_LINK
#define APP_RTT_LINK                   0U
#endif
#ifndef APP_AUTO_MOTOR_TEST
#define APP_AUTO_MOTOR_TEST            0U
#endif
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
/* OMNI <forward%> <side%> <turn%> <seconds>: all horizontal axes at once.
 * + = forward / right / turn right. Always timed on the STM32, so the move
 * ends by itself even if Bluetooth drops. Depth hold keeps running. */
#define APP_OMNI_MIN_TIME_S            0.5f
#define APP_OMNI_MAX_TIME_S            60.0f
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
/* Forward legs in STARTVIDEO / VIDEOHC (outbound + return): full surge
 * (+-300 us = 1800/1200). The mixer normalizes surge+yaw so heading hold
 * keeps the same steering ratio at full power. */
#define APP_VIDEO_SURGE_PERMILLE       1000
/* Quiet time on the surface after STARTVIDEO / VIDEOHC before diving. */
#define APP_VIDEO_START_DELAY_MS       3000U
/* Max time (from dive start) to wait for depth settle before driving
 * forward anyway (depth PID keeps working). Sends VIDEO DEPTH SLOW. */
#define APP_VIDEO_DEPTH_SETTLE_TIMEOUT_MS  6000U
/* Soft cap on IMU 180° yaw cmd during STARTVIDEO turn (slower spin). */
#define APP_VIDEO_TURN_YAW_CMD_LIMIT_PERMILLE  300
/* Video dive→forward: looser/faster than normal cruise settle so verticals
 * keep working while surge starts sooner (was waiting ~1.5 s inside 8 cm). */
#define APP_VIDEO_DEPTH_SETTLE_BAND_M  0.20f
#define APP_VIDEO_DEPTH_SETTLE_MS      600U
/* Video IMU turn: +1 = RIGHT/clockwise, -1 = LEFT/CCW (same sign as RIGHT/LEFT).
 * The PID turn aims 179° (more would wrap to the other side) and finishes
 * inside APP_YAW_HOLD_COMPLETE_DEG, i.e. ~174°. The RETURN heading is then
 * set to outbound heading + 180° + EXTRA, so heading hold finishes the turn.
 * Raise EXTRA a degree or two if the return still drifts the same way. */
#define APP_VIDEO_TURN_SIGN            1
#define APP_VIDEO_TURN_EXTRA_DEG       2.0f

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
#ifndef APP_COMM_USE_HC06
#define APP_COMM_USE_HC06              1U
#endif
/* USART1 baud. Default 9600 = unchanged HC-06 behaviour (colleague's console
 * and the Jetson bridge both work). The Jetson raw-logging build passes
 * -DAPP_COMM_UART1_BAUD=230400U (make -f Makefile.linux JETSON_RAW=1) so the
 * RD/RI/RP raw sensor stream fits; the HC-06 cannot run at that speed. */
#ifndef APP_COMM_UART1_BAUD
#define APP_COMM_UART1_BAUD            9600U
#endif

/* Raw sensor + depth-PID internals stream (RD / RI / RP lines, raw_stream.h).
 * Only ADDS output; control behaviour is unchanged. On by default only when
 * the link is fast enough. Toggle live with RAW ON / RAW OFF. */
#define APP_RAW_STREAM_ENABLED         1U

/* Jetson recorder build (make -f Makefile.linux JETSON_LOG=1).
 * Commands + telemetry stay on the HC-06 (USART1, 9600 8E1) exactly as in
 * the original build. The RD/RI/RP raw stream goes OUT ONLY on USART6
 * (PA11 TX -> Jetson RX pin 10) at APP_JETSON_LOG_BAUD 8N1, always on. The
 * Jetson never sends anything; USART6 RX is not used. */
#ifndef APP_JETSON_LOG_USART6
#define APP_JETSON_LOG_USART6          1U  /* ON: raw IMU/depth stream to Jetson on PA11 */
#endif
#define APP_JETSON_LOG_BAUD            230400U

#if APP_JETSON_LOG_USART6
#if !APP_COMM_USE_HC06
#error "JETSON_LOG=1 keeps the HC-06 link: do not combine with JETSON_USART6=1"
#endif
#define APP_RAW_STREAM_BAUD            APP_JETSON_LOG_BAUD
#define APP_RAW_STREAM_DEFAULT_ON      1U
#else
#define APP_RAW_STREAM_BAUD            APP_COMM_UART1_BAUD
#define APP_RAW_STREAM_DEFAULT_ON      ((APP_COMM_UART1_BAUD >= 115200U) ? 1U : 0U)
#endif
/* 1 = re-arm UART RX after an overrun/noise error (recommended fix: without it
 * one UART error can leave the STM32 deaf until reboot). 0 = original
 * behaviour. Kept 0 so the firmware behaves exactly as before. */
#ifndef APP_COMM_UART_ERROR_RECOVERY
#define APP_COMM_UART_ERROR_RECOVERY   0U
#endif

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
 * Tune live with: pid 2.0 0.0 0.0  (floats, max 50)
 * and: dtune <hover_permille> <deadband_m> <dive_boost_us> <rise_boost_us>
 */
/* Shown by pid / dstat / ver so you can confirm what is flashed. */
#define APP_FW_VERSION_NAME                     "olddepth-hover1-omni-bno08x"
#define APP_DEPTH_HOLD_KP                       2.0f
#define APP_DEPTH_HOLD_KI                       0.0f
#define APP_DEPTH_HOLD_KD                       0.7f
#define APP_DEPTH_HOLD_KE                       1.0f
#define APP_DEPTH_HOLD_KU                     100.0f
#define APP_DEPTH_HOLD_SAT                      1.0f
#define APP_DEPTH_HOLD_KN                      10.0f
#define APP_DEPTH_HOLD_SAMPLE_TIME_S            0.02f
/* Pool logs of 2026-12-18: the ROV is HEAVY once submerged, so the dive boost
 * is small and the rise boost large. Starting guesses; tune with dtune. */
#define APP_DEPTH_HOLD_PWM_BOOST_US            40.0f
#define APP_DEPTH_HOLD_RISE_BOOST_US          120.0f
#define APP_DEPTH_HOLD_PWM_LIMIT_US           300.0f
/*
 * Hover bias only applied when depth error is inside the deadband.
 * Sign with HEAVE_DIRECTION=+1:
 *   negative = upward bias (ROV heavy when submerged)
 *   positive = downward / dive bias (floating ROV — stay submerged)
 *   0        = no constant bias
 * -350 permille = 105 us up.
 */
#define APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE    (-350)
/* Deeper than target + this: never push down, always push up at least with the
 * rise boost (zero thrust would let a heavy ROV keep sinking). */
#define APP_DEPTH_HOLD_OVERDEPTH_MARGIN_M       0.30f
/* Deeper than this, whatever the target: full rise. */
#define APP_DEPTH_HOLD_ABSOLUTE_MAX_M           2.0f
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
/* No good depth sample for this long (or frozen sensor): rise instead of
 * holding the last command; back to PID after this many good samples. */
#define APP_DEPTH_HOLD_SENSOR_STALE_MS         300U
#define APP_DEPTH_HOLD_FAILSAFE_RISE_PERMILLE  600
#define APP_DEPTH_HOLD_FAILSAFE_GOOD_SAMPLES   5U

/* +1 / -1 flips vertical thruster direction for depth hold.
 * +1 (verified in the pool): positive heave = dive, so the ROV descends when
 * the target is deeper than the measured depth. Set -1 only if it runs away. */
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

/* M8 (H_RR, PB8) now has a Blue Robotics Basic ESC (1100-1900 us) and spins
 * slower than the ZMR ESCs at the same command. Its distance from 1500 us is
 * multiplied by this percentage: 100 = unchanged, 130 = 30 % stronger.
 * Example at 130: 1600 -> 1630, 1400 -> 1370. Output clamped to 1100-1900. */
#define APP_MOTOR_GAIN_M8_PERCENT             145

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
