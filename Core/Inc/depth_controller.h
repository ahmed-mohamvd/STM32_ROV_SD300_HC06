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
  /* Extra PWM us added after PID when diving (same idea as bare-metal +/-80). */
  float pwm_boost_us;
  /* Stronger PWM boost when rising — heavy ROV needs more lift than dive. */
  float rise_boost_us;
  /* Final PWM magnitude clamp around neutral (bare-metal used 300). */
  float pwm_limit_us;
  /* Constant upward heave (permille) while hold is active; 0 disables. */
  float hover_bias_permille;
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
