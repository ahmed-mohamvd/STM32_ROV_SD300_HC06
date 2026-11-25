#ifndef YAW_CONTROLLER_H
#define YAW_CONTROLLER_H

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
  float complete_deg;
  float pwm_boost_us;
  float pwm_limit_us;
  int8_t yaw_direction;
} YawControllerConfig_t;

typedef struct
{
  YawControllerConfig_t config;
  PID_t pid;
  float err_yaw_deg;
  float out_yaw;
  float target_yaw_deg;
  float output_permille;
  bool active;
  bool complete;
  /* true = hold a heading forever (forward/back); false = finite turn. */
  bool hold_mode;
} YawController_t;

bool YawController_Init(YawController_t *controller,
                        const YawControllerConfig_t *config);
bool YawController_SetPidGains(YawController_t *controller,
                               float kp,
                               float ki,
                               float kd);
void YawController_GetPidGains(const YawController_t *controller,
                               float *kp,
                               float *ki,
                               float *kd);
void YawController_Cancel(YawController_t *controller);
bool YawController_StartTurn180(YawController_t *controller,
                                float current_yaw_deg);
/* delta_right_deg > 0 turns right (clockwise), < 0 turns left. */
bool YawController_StartTurn(YawController_t *controller,
                             float current_yaw_deg,
                             float delta_right_deg);
/* Lock current heading (used while surging forward/backward). */
bool YawController_StartHold(YawController_t *controller,
                             float current_yaw_deg);
bool YawController_SetDirection(YawController_t *controller, int8_t direction);
bool YawController_Update(YawController_t *controller,
                          float measured_yaw_deg,
                          float dt_s,
                          int16_t *yaw_permille,
                          bool *complete);
float YawController_Wrap180(float angle_deg);
float YawController_GetTargetDeg(const YawController_t *controller);
float YawController_GetErrorDeg(const YawController_t *controller);
bool YawController_IsActive(const YawController_t *controller);
bool YawController_IsHoldMode(const YawController_t *controller);

#ifdef __cplusplus
}
#endif

#endif /* YAW_CONTROLLER_H */
