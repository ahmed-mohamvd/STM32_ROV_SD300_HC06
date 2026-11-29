#ifndef PITCH_CONTROLLER_H
#define PITCH_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "PID.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float kp;
  float ki;
  float kd;
  float ke;
  float ku;
  float sat;
  float kn;
  float sample_time_s;
  float deadband_deg;
  float pwm_boost_us;
  float pwm_limit_us;
  int8_t pitch_direction;
} PitchControllerConfig_t;

typedef struct
{
  PitchControllerConfig_t config;
  PID_t pid;
  float err_pitch_deg;
  float out_pitch;
  float target_pitch_deg;
  float output_permille;
  bool active;
} PitchController_t;

bool PitchController_Init(PitchController_t *controller,
                          const PitchControllerConfig_t *config);
bool PitchController_SetPidGains(PitchController_t *controller,
                                 float kp,
                                 float ki,
                                 float kd);
void PitchController_GetPidGains(const PitchController_t *controller,
                                 float *kp,
                                 float *ki,
                                 float *kd);
void PitchController_Cancel(PitchController_t *controller);
bool PitchController_StartHold(PitchController_t *controller,
                               float target_pitch_deg);
bool PitchController_SetDirection(PitchController_t *controller,
                                  int8_t direction);
bool PitchController_Update(PitchController_t *controller,
                            float measured_pitch_deg,
                            float dt_s,
                            int16_t *pitch_permille);
float PitchController_GetTargetDeg(const PitchController_t *controller);
bool PitchController_IsActive(const PitchController_t *controller);

#ifdef __cplusplus
}
#endif

#endif /* PITCH_CONTROLLER_H */
