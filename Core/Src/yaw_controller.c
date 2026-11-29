#include "yaw_controller.h"

#include <math.h>
#include <stddef.h>

static float YawController_Clamp(float value, float lower, float upper)
{
  if (value < lower)
  {
    return lower;
  }
  if (value > upper)
  {
    return upper;
  }
  return value;
}

static int16_t YawController_RoundToInt16(float value)
{
  if (value >= 0.0f)
  {
    return (int16_t)(value + 0.5f);
  }
  return (int16_t)(value - 0.5f);
}

float YawController_Wrap180(float angle_deg)
{
  while (angle_deg > 180.0f)
  {
    angle_deg -= 360.0f;
  }
  while (angle_deg < -180.0f)
  {
    angle_deg += 360.0f;
  }
  return angle_deg;
}

float YawController_GetTargetDeg(const YawController_t *controller)
{
  if (controller == NULL)
  {
    return 0.0f;
  }
  return controller->target_yaw_deg;
}

float YawController_GetErrorDeg(const YawController_t *controller)
{
  if (controller == NULL)
  {
    return 0.0f;
  }
  return controller->err_yaw_deg;
}

bool YawController_IsActive(const YawController_t *controller)
{
  return (controller != NULL) && controller->active;
}

bool YawController_IsHoldMode(const YawController_t *controller)
{
  return (controller != NULL) && controller->hold_mode;
}

bool YawController_Init(YawController_t *controller,
                        const YawControllerConfig_t *config)
{
  if ((controller == NULL) || (config == NULL) ||
      (config->kp < 0.0f) || (config->ki < 0.0f) || (config->kd < 0.0f) ||
      (config->ke <= 0.0f) || (config->ku <= 0.0f) ||
      (config->sat <= 0.0f) || (config->kn < 0.0f) ||
      (config->sample_time_s < 0.001f) ||
      (config->deadband_deg < 0.0f) ||
      (config->complete_deg < config->deadband_deg) ||
      (config->pwm_boost_us < 0.0f) ||
      (config->pwm_limit_us <= 0.0f) ||
      ((config->yaw_direction != 1) && (config->yaw_direction != -1)))
  {
    return false;
  }

  controller->config = *config;
  controller->err_yaw_deg = 0.0f;
  controller->out_yaw = 0.0f;
  controller->target_yaw_deg = 0.0f;
  controller->output_permille = 0.0f;
  controller->active = false;
  controller->complete = false;
  controller->hold_mode = false;

  PIDSourceInit(&controller->err_yaw_deg, &controller->out_yaw,
                &controller->pid);
  PIDGainInit(config->sample_time_s, config->sat, config->ke, config->ku,
              config->kp, config->ki, config->kd, config->kn,
              &controller->pid);
  PIDDelayInit(&controller->pid);
  return true;
}

bool YawController_SetPidGains(YawController_t *controller,
                               float kp,
                               float ki,
                               float kd)
{
  if ((controller == NULL) ||
      (kp < 0.0f) || (ki < 0.0f) || (kd < 0.0f) ||
      (kp > 50.0f) || (ki > 50.0f) || (kd > 50.0f))
  {
    return false;
  }

  controller->config.kp = kp;
  controller->config.ki = ki;
  controller->config.kd = kd;
  PIDGainSet(KP, kp, &controller->pid);
  PIDGainSet(KI, ki, &controller->pid);
  PIDGainSet(KD, kd, &controller->pid);
  PIDDelayInit(&controller->pid);
  controller->out_yaw = 0.0f;
  controller->output_permille = 0.0f;
  return true;
}

void YawController_GetPidGains(const YawController_t *controller,
                               float *kp,
                               float *ki,
                               float *kd)
{
  if (controller == NULL)
  {
    return;
  }

  if (kp != NULL)
  {
    *kp = controller->pid.K[KP];
  }
  if (ki != NULL)
  {
    *ki = controller->pid.K[KI];
  }
  if (kd != NULL)
  {
    *kd = controller->pid.K[KD];
  }
}

void YawController_Cancel(YawController_t *controller)
{
  if (controller == NULL)
  {
    return;
  }

  controller->active = false;
  controller->complete = false;
  controller->hold_mode = false;
  controller->target_yaw_deg = 0.0f;
  controller->err_yaw_deg = 0.0f;
  controller->out_yaw = 0.0f;
  controller->output_permille = 0.0f;
  PIDDelayInit(&controller->pid);
}

bool YawController_SetDirection(YawController_t *controller, int8_t direction)
{
  if ((controller == NULL) || ((direction != 1) && (direction != -1)))
  {
    return false;
  }

  controller->config.yaw_direction = direction;
  return true;
}

bool YawController_StartTurn180(YawController_t *controller,
                                float current_yaw_deg)
{
  return YawController_StartTurn(controller, current_yaw_deg, 180.0f);
}

bool YawController_StartTurn(YawController_t *controller,
                             float current_yaw_deg,
                             float delta_right_deg)
{
  if ((controller == NULL) || (isfinite(current_yaw_deg) == 0) ||
      (isfinite(delta_right_deg) == 0))
  {
    return false;
  }

  /* delta_right_deg > 0 = turn right (clockwise seen from above).
   * yaw_direction = +1 when the measured heading grows while turning right,
   * -1 when it shrinks, so the target moves the same way. */
  controller->target_yaw_deg = YawController_Wrap180(
      current_yaw_deg +
      ((float)controller->config.yaw_direction * delta_right_deg));
  controller->active = true;
  controller->complete = false;
  controller->hold_mode = false;
  controller->output_permille = 0.0f;
  controller->out_yaw = 0.0f;
  PIDDelayInit(&controller->pid);
  return true;
}

bool YawController_StartHold(YawController_t *controller,
                             float current_yaw_deg)
{
  if ((controller == NULL) || (isfinite(current_yaw_deg) == 0))
  {
    return false;
  }

  controller->target_yaw_deg = YawController_Wrap180(current_yaw_deg);
  controller->active = true;
  controller->complete = false;
  controller->hold_mode = true;
  controller->output_permille = 0.0f;
  controller->out_yaw = 0.0f;
  PIDDelayInit(&controller->pid);
  return true;
}

bool YawController_Update(YawController_t *controller,
                          float measured_yaw_deg,
                          float dt_s,
                          int16_t *yaw_permille,
                          bool *complete)
{
  float errorDeg;
  float absError;
  int u_yaw;
  float requestedPermille;

  if ((controller == NULL) || (yaw_permille == NULL) || (complete == NULL) ||
      (isfinite(measured_yaw_deg) == 0) || (isfinite(dt_s) == 0) ||
      (dt_s < 0.001f) || (dt_s > 1.0f))
  {
    return false;
  }

  *complete = false;
  *yaw_permille = 0;

  if (!controller->active)
  {
    return true;
  }

  errorDeg = YawController_Wrap180(
      controller->target_yaw_deg - measured_yaw_deg);
  absError = fabsf(errorDeg);

  /* Finite turns finish inside complete_deg; heading-hold never finishes. */
  if ((!controller->hold_mode) &&
      (absError <= controller->config.complete_deg))
  {
    YawController_Cancel(controller);
    controller->complete = true;
    *complete = true;
    *yaw_permille = 0;
    return true;
  }

  {
    float deadband = controller->config.deadband_deg;
    /* Keep configured deadband (was hard-forced to 2° and caused chatter). */
    if (absError <= deadband)
    {
      errorDeg = 0.0f;
    }
  }

  PIDGainSet(TS, dt_s, &controller->pid);
  controller->err_yaw_deg = errorDeg;
  PID(&controller->pid);

  /* Same classic mapping idea as depth: out*2 +/- boost, clamp, → permille. */
  u_yaw = (int)(controller->out_yaw * 2.0f);
  if (u_yaw > 0)
  {
    u_yaw += (int)controller->config.pwm_boost_us;
  }
  else if (u_yaw < 0)
  {
    u_yaw -= (int)controller->config.pwm_boost_us;
  }

  if (u_yaw > (int)controller->config.pwm_limit_us)
  {
    u_yaw = (int)controller->config.pwm_limit_us;
  }
  else if (u_yaw < -(int)controller->config.pwm_limit_us)
  {
    u_yaw = -(int)controller->config.pwm_limit_us;
  }

  u_yaw *= (int)controller->config.yaw_direction;
  requestedPermille =
      ((float)u_yaw * 1000.0f) / controller->config.pwm_limit_us;
  controller->output_permille =
      YawController_Clamp(requestedPermille, -1000.0f, 1000.0f);
  *yaw_permille = YawController_RoundToInt16(controller->output_permille);
  return true;
}
