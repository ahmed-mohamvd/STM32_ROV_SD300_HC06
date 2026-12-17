#ifndef DEPTH_CONTROLLER_H
#define DEPTH_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "kalman_1d.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * Depth-hold PID (positional form, own implementation).
 *
 * Output unit is heave permille: 1000 = full vertical thrust = 300 us from
 * 1500 (Movement maps +-1000 to 1200..1800 us). Positive = dive when
 * heave_direction = +1.
 *
 *   u = hover_bias + P + I + D
 *   P = 1000 * kp * e                  e = setpoint - depth [m] (deadband
 *                                      subtracted, continuous)
 *   I = sum(1000 * ki * e_raw * dt)    only while |e| < integral_zone_m,
 *                                      clamped to +-integral_limit_permille,
 *                                      frozen when u saturates the same way
 *   D = -1000 * kd * v_filt            v = d(filtered depth)/dt [m/s]
 *                                      (on measurement: no setpoint kick)
 *
 * So kp = 2.0 means 0.5 m error -> 1000 permille (full 300 us).
 */
typedef struct
{
  float kp;                      /* per metre of error            */
  float ki;                      /* per metre-second              */
  float kd;                      /* per metre/second of velocity  */
  float kn;                      /* derivative filter (rad/s)     */
  float sample_time_s;           /* nominal dt (first sample)     */
  float minimum_setpoint_m;
  float maximum_setpoint_m;
  float minimum_measurement_m;
  float maximum_measurement_m;
  float measurement_filter_tau_s;  /* LPF when Kalman disabled */
  /* Output slew limit (permille per second), applied always. */
  float maximum_output_rate_per_s;
  /* |error| inside this band contributes no P (integral/D keep running). */
  float error_deadband_m;
  /* |raw - filtered| above this snaps the filter to the raw depth. */
  float measurement_jump_m;
  /* Constant feed-forward (permille). + = dive with heave_direction +1.
   * Floating hull: positive so it does not pop up when on target. */
  float hover_bias_permille;
  /* Max |I| contribution (permille). */
  float integral_limit_permille;
  /* Max |output| (permille), 1000 = full 300 us. */
  float output_limit_permille;
  /* Integrate only while |error| is below this (m). */
  float integral_zone_m;
  /* Deeper than setpoint + margin -> no push-down at all (m). */
  float overdepth_margin_m;
  /* Deeper than this -> forced rise (m). */
  float absolute_max_depth_m;
  /* Output when depth is missing/bad, before heave_direction
   * (negative = rise). Never pushes down. */
  float failsafe_permille;
  /* Good samples in a row needed to leave failsafe. */
  uint8_t resume_good_samples;
  int8_t heave_direction;
} DepthControllerConfig_t;

typedef struct
{
  DepthControllerConfig_t config;
  float filtered_depth_m;
  float previous_depth_m;
  float velocity_mps;            /* filtered d(depth)/dt */
  float integral_permille;
  float p_permille;
  float d_permille;
  float output_permille;         /* after slew, sign incl. heave_direction */
  bool active;
  bool filter_initialized;
  bool derivative_initialized;
  bool last_snapped;             /* last update snapped filter to raw */
  /* Failsafe (no/bad depth): output ramps to failsafe_permille. */
  bool failsafe_active;
  uint8_t good_sample_count;
  /* Over-depth cutoff currently limiting the output. */
  bool overdepth_active;
  /* Edge counters for dstat (control task reads and clears). */
  uint32_t overdepth_events;
  uint32_t failsafe_events;
  Kalman1D_t depth_kalman;
} DepthController_t;

bool DepthController_Init(DepthController_t *controller,
                          const DepthControllerConfig_t *config);
bool DepthController_SetPidGains(DepthController_t *controller,
                                 float kp,
                                 float ki,
                                 float kd);
void DepthController_GetPidGains(const DepthController_t *controller,
                                 float *kp,
                                 float *ki,
                                 float *kd);
/* Live tuning: hover bias permille (-1000..1000), deadband m (0..0.5),
 * slew permille/s (50..20000). */
bool DepthController_SetTuning(DepthController_t *controller,
                               float hover_bias_permille,
                               float deadband_m,
                               float slew_per_s);
/* Live tuning: over-depth margin m (0.05..2), integral clamp permille
 * (0..1000), integral zone m (0.02..2). */
bool DepthController_SetSafetyTuning(DepthController_t *controller,
                                     float overdepth_margin_m,
                                     float integral_limit_permille,
                                     float integral_zone_m);
void DepthController_Disable(DepthController_t *controller);
bool DepthController_Update(DepthController_t *controller,
                            float setpoint_m,
                            float measured_depth_m,
                            float dt_s,
                            int16_t *heave_permille);
/* No valid/fresh depth: enter failsafe. Output ramps (slew) to
 * failsafe_permille (a small RISE, never push-down) so the buoyant hull
 * surfaces. Hold stays latched; after resume_good_samples good samples in a
 * row the PID restarts with a cleared integral. */
void DepthController_Fallback(DepthController_t *controller,
                              float dt_s,
                              int16_t *heave_permille);

uint8_t DepthController_RunSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* DEPTH_CONTROLLER_H */
