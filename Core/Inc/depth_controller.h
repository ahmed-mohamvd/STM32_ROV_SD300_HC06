#ifndef DEPTH_CONTROLLER_H
#define DEPTH_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include "kalman_1d.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  /* Classic PID gains (same meaning as bare-metal PIDGainInit / PIDGainSet). */
  float kp;
  float ki;
  float kd;
  float ke;
  float ku;
  float sat;
  float kn;
  float sample_time_s;
  float minimum_setpoint_m;
  float maximum_setpoint_m;
  float minimum_measurement_m;
  float maximum_measurement_m;
  float measurement_filter_tau_s;
  float maximum_output_rate_per_s;
  /* |setpoint - filtered depth| below this is treated as zero error. */
  float error_deadband_m;
  /* |raw - filtered| above this snaps the filter to the raw depth. */
  float measurement_jump_m;
  /* Extra PWM us after PID when diving (strong for floating hull). */
  float pwm_boost_us;
  /* Extra PWM us when rising (can be milder if positively buoyant). */
  float rise_boost_us;
  /* Final PWM magnitude clamp around neutral (bare-metal used 300). */
  float pwm_limit_us;
  /* On-target heave bias only (permille). +dive / -rise with HEAVE_DIRECTION=+1. */
  float hover_bias_permille;
  /* Deeper than setpoint + margin: no push-down, at least the rise boost. */
  float overdepth_margin_m;
  /* Deeper than this: full rise, whatever the setpoint. */
  float absolute_max_depth_m;
  int8_t heave_direction;
} DepthControllerConfig_t;

typedef struct
{
  DepthControllerConfig_t config;
  PID_t pid;
  float err_depth;
  float out_depth;
  float filtered_depth_m;
  float output_permille;
  bool active;
  bool filter_initialized;
  Kalman1D_t depth_kalman;
  /* Logging / dstat only (Jetson RP lines). They never feed the output. */
  float prev_filtered_depth_m;
  float velocity_mps;            /* d(filtered depth)/dt, + = going deeper */
  float p_permille;              /* RP "P": PID part in us (out_depth * 2) */
  float integral_permille;       /* RP "I": dive/rise boost applied in us */
  float d_permille;              /* RP "D": always 0 in the old logic */
  bool last_snapped;             /* last update snapped filter to raw */
  bool failsafe_active;          /* set by freertos.c while depth is stale */
  bool overdepth_active;         /* over-depth rule acts on this update */
  uint32_t overdepth_events;     /* times the over-depth rule started */
  uint32_t failsafe_events;      /* stale-depth episodes (freertos.c) */
} DepthController_t;

bool DepthController_Init(DepthController_t *controller,
                          const DepthControllerConfig_t *config);
bool DepthController_SetPidGains(DepthController_t *controller,
                                 float kp,
                                 float ki,
                                 float kd);
/* Live dtune values. Returns false (nothing changed) if out of range. */
bool DepthController_SetTuning(DepthController_t *controller,
                               float hover_bias_permille,
                               float error_deadband_m,
                               float dive_boost_us,
                               float rise_boost_us);
void DepthController_GetPidGains(const DepthController_t *controller,
                                 float *kp,
                                 float *ki,
                                 float *kd);
void DepthController_Disable(DepthController_t *controller);
bool DepthController_Update(DepthController_t *controller,
                            float setpoint_m,
                            float measured_depth_m,
                            float dt_s,
                            int16_t *heave_permille);

uint8_t DepthController_RunSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* DEPTH_CONTROLLER_H */
