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
/* TELEOP=1 (Makefile.linux): tethered keyboard teleop build. Fails closed:
 * any link loss > 0.5 s, ESTOP or reboot -> neutral, and it stays neutral until
 * a disarmed command frame is seen. Default builds are unchanged. */
/* SWD_LINK=1: commands come only over the ST-Link (RTT); UART RX is not
 * started, so a loose or shorted RX wire cannot inject anything. */
#ifndef APP_RTT_RX_ONLY
#define APP_RTT_RX_ONLY                0U
#endif
#if APP_RTT_RX_ONLY && !APP_RTT_LINK
#error "SWD_LINK=1 needs RTT=1"
#endif
#ifndef APP_TELEOP_ENABLED
#define APP_TELEOP_ENABLED             0U
#endif
#if APP_TELEOP_ENABLED
#define APP_MOTOR_OUTPUT_LIMIT_US      300U   /* 1200..1800 us, horizontals incl. M8 */
#define APP_TELEOP_VERTICAL_LIMIT_US   200U   /* 1300..1700 us, verticals */
#define APP_TELEOP_AXIS_LIMIT_PERMILLE 300    /* yaw keys and heading lock, 300 = 90 us */
#define APP_TELEOP_MOVE_LIMIT_PERMILLE 700    /* surge and sway, 700 = 210 us (M8: 300 us) */
#define APP_TELEOP_YAW_TRIM_PERCENT    (-18)  /* yaw push per surge, from the Dec 24 2026 pool log */
#define APP_TELEOP_SUM_LIMIT_PERMILLE  1000   /* |surge|+|sway|+|yaw| */
#define APP_TELEOP_SLEW_PER_TICK       30     /* permille per 20 ms; release = instant 0 */
#define APP_TELEOP_YAW_SETTLE_MS       400U   /* after Q/E release, before heading lock */
#else
#define APP_MOTOR_OUTPUT_LIMIT_US      300U
#endif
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
#define APP_MOTION_SURVIVES_LINK_LOSS  (!APP_TELEOP_ENABLED)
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
#define APP_JETSON_LOG_USART6          0U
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
#define APP_COMM_UART_ERROR_RECOVERY   APP_TELEOP_ENABLED
#endif

/* Closed-loop depth hold is requested from the HC-06 console with arm+depth.
 * The PWM clamp above remains the last thrust boundary. */
#define APP_DEPTH_HOLD_ENABLED                  1U
/* Once depth-hold is latched from the laptop, keep chasing the target even if
 * Bluetooth drops (expected underwater). Clear only on disarm/estop/sensor fault. */
#define APP_DEPTH_HOLD_SURVIVES_LINK_LOSS       (!APP_TELEOP_ENABLED)
/*
 * Depth-hold PID (depth_controller.c). Output in heave permille:
 * 1000 = full vertical thrust = 300 us from 1500 (range stays 1200-1800).
 *   u = HOVER_BIAS + 1000*KP*e + I + D,   e = target - depth [m]
 *   KP 2.0  -> 0.5 m error gives full 300 us
 *   KI      -> per metre-second (learns the buoyancy offset), |I| <= limit
 *   KD      -> per m/s of measured vertical speed (brakes, no setpoint kick)
 * Tune live with:  pid <kp> <ki> <kd>    (floats, max 50)
 *                  dtune <hover> <deadband_m> <slew> [margin_m] [iclamp] [izone_m]
 */
/* Shown by pid / dstat / ver so you can confirm what is flashed. */
#if APP_TELEOP_ENABLED
#define APP_FW_VERSION_NAME                     "teleop3-bno08x"
#else
#define APP_FW_VERSION_NAME                     "depthfix2-bno08x"
#endif
#define APP_DEPTH_HOLD_KP                       2.0f
#define APP_DEPTH_HOLD_KI                       0.05f
#define APP_DEPTH_HOLD_KD                       1.5f
/* Derivative low-pass (rad/s). 10 = ~0.1 s on the 10 Hz depth samples. */
#define APP_DEPTH_HOLD_KN                      10.0f
/* Nominal depth sample period (MS5837 read every 100 ms). */
#define APP_DEPTH_HOLD_SAMPLE_TIME_S            0.10f
/*
 * Constant feed-forward (permille), always added. Sign with HEAVE_DIRECTION=+1:
 *   positive = push DOWN (floating hull - keeps it under)
 *   negative = push UP   (heavy hull)
 * 150 = 45 us. Integral adds the rest of what the hull really needs.
 */
#if APP_TELEOP_ENABLED
#define APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE (-230)  /* heavy hull, fitted on the Dec 24 2026 pool log */
#else
#define APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE    (150)
#endif
/* Max integral contribution (permille). Small: the integral is only a trim;
 * a big wound-up integral is what drove the ROV to the pool bottom. */
#define APP_DEPTH_HOLD_INTEGRAL_LIMIT_PERMILLE  300.0f
/* Integrate only while |error| is smaller than this (m). */
#define APP_DEPTH_HOLD_INTEGRAL_ZONE_M          0.30f
/* Deeper than target + this (m): no push-down at all until back inside. */
#define APP_DEPTH_HOLD_OVERDEPTH_MARGIN_M       0.30f
/* Deeper than this (m) whatever the target: forced rise. */
#define APP_DEPTH_HOLD_ABSOLUTE_MAX_DEPTH_M     2.0f
/* Output while depth is missing / frozen / bad (permille, before heave
 * direction). Negative = small RISE; the buoyant hull surfaces. */
#define APP_DEPTH_HOLD_FAILSAFE_PERMILLE      (-150.0f)
/* Good depth samples in a row before the PID takes over again. */
#define APP_DEPTH_HOLD_RESUME_GOOD_SAMPLES      5U
/* Max depth output (permille). 1000 = full 300 us both dive and rise. */
#if APP_TELEOP_ENABLED
/* 667 permille = the 200 us vertical limit, so the integral sees saturation. */
#define APP_DEPTH_HOLD_OUTPUT_LIMIT_PERMILLE   667.0f
#else
#define APP_DEPTH_HOLD_OUTPUT_LIMIT_PERMILLE   1000.0f
#endif
/* Light LPF only used if APP_KALMAN_ENABLED is 0. */
#define APP_DEPTH_HOLD_MEASUREMENT_TAU_S        0.12f
/* No P inside this band (integral and D keep running). */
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
/* Output slew (permille/s), applied always incl. dive<->rise reversal.
 * 1500 = 0 -> full thrust in ~0.7 s. */
#define APP_DEPTH_HOLD_OUTPUT_RATE_PER_S      1500.0f
#define APP_DEPTH_HOLD_MAX_SETPOINT_M           5.0f
/* No fresh depth sample for this long -> failsafe (samples every 100 ms). */
#define APP_DEPTH_HOLD_SENSOR_STALE_MS         300U

/* +1 / -1 flips vertical thruster direction for depth hold.
 * +1 (verified in the pool): positive heave = dive, so the ROV descends when
 * the target is deeper than the measured depth. Set -1 only if it runs away. */
#define APP_DEPTH_HOLD_HEAVE_DIRECTION          1

/* Classic yaw PID for in-place 180° turn (mag yaw). Same gain style as depth. */
#define APP_YAW_HOLD_ENABLED                    1U
/* Gentle yaw: a little Ki removes steady drift; Kd damps weave. */
#if APP_TELEOP_ENABLED
#define APP_YAW_HOLD_KP 0.03f  /* 50 permille per degree */
#else
#define APP_YAW_HOLD_KP                         0.05f
#endif
#if APP_TELEOP_ENABLED
#define APP_YAW_HOLD_KI 0.01f  /* finds the steady push the hull needs */
#else
#define APP_YAW_HOLD_KI                         0.00f
#endif
#define APP_YAW_HOLD_KD                         0.00f
#define APP_YAW_HOLD_KE                         1.0f
#define APP_YAW_HOLD_KU                       100.0f
#if APP_TELEOP_ENABLED
#define APP_YAW_HOLD_SAT 0.18f  /* = the 300 permille yaw limit, so the integral cannot wind up */
#else
#define APP_YAW_HOLD_SAT                        1.0f
#endif
#define APP_YAW_HOLD_KN                        10.0f
#define APP_YAW_HOLD_SAMPLE_TIME_S              0.02f
#if APP_TELEOP_ENABLED
#define APP_YAW_HOLD_DEADBAND_DEG 1.0f  /* was 4: allowed 4 deg of drift, then full kick */
#else
#define APP_YAW_HOLD_DEADBAND_DEG               4.0f
#endif
/* Was 10° — turn declared done early → return path a few deg off. */
#define APP_YAW_HOLD_COMPLETE_DEG               5.0f
#if APP_TELEOP_ENABLED
#define APP_YAW_HOLD_PWM_BOOST_US 0.0f  /* no fixed kick */
#else
#define APP_YAW_HOLD_PWM_BOOST_US              20.0f
#endif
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

#if APP_TELEOP_ENABLED && APP_COMM_USE_HC06
#error "TELEOP=1 needs the wired link: JETSON_RAW=1 JETSON_USART6=1"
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
