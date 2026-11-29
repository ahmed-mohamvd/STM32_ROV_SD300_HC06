#include "pitch_controller.h"

#include <math.h>
#include <stddef.h>

static float PitchController_Clamp(float value, float lower, float upper)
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

static int16_t PitchController_RoundToInt16(float value)
{
  if (value >= 0.0f)
  {
    return (int16_t)(value + 0.5f);
  }
  return (int16_t)(value - 0.5f);
}

float PitchController_GetTargetDeg(const PitchController_t *controller)
{
  if (controller == NULL)
  {
    return 0.0f;
  }
  return controller->target_pitch_deg;
}

bool PitchController_IsActive(const PitchController_t *controller)
{
  return (controller != NULL) && controller->active;
}

bool PitchController_Init(PitchController_t *controller,
                          const PitchControllerConfig_t *config)
{
  if ((controller == NULL) || (config == NULL) ||
      (config->kp < 0.0f) || (config->ki < 0.0f) || (config->kd < 0.0f) ||
      (config->ke <= 0.0f) || (config->ku <= 0.0f) ||
      (config->sat <= 0.0f) || (config->kn < 0.0f) ||
      (config->sample_time_s < 0.001f) ||
      (config->deadband_deg < 0.0f) ||
      (config->pwm_boost_us < 0.0f) ||
      (config->pwm_limit_us <= 0.0f) ||
      ((config->pitch_direction != 1) && (config->pitch_direction != -1)))
  {
    return false;
  }

  controller->config = *config;
  controller->err_pitch_deg = 0.0f;
  controller->out_pitch = 0.0f;
  controller->target_pitch_deg = 0.0f;
  controller->output_permille = 0.0f;
  controller->active = false;

  PIDSourceInit(&controller->err_pitch_deg, &controller->out_pitch,
                &controller->pid);
  PIDGainInit(config->sample_time_s, config->sat, config->ke, config->ku,
              config->kp, config->ki, config->kd, config->kn,
              &controller->pid);
  PIDDelayInit(&controller->pid);
  return true;
}

bool PitchController_SetPidGains(PitchController_t *controller,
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
  controller->out_pitch = 0.0f;
  controller->output_permille = 0.0f;
  return true;
}

void PitchController_GetPidGains(const PitchController_t *controller,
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

void PitchController_Cancel(PitchController_t *controller)
{
  if (controller == NULL)
  {
    return;
  }

  controller->active = false;
  controller->target_pitch_deg = 0.0f;
  controller->err_pitch_deg = 0.0f;
  controller->out_pitch = 0.0f;
  controller->output_permille = 0.0f;
  PIDDelayInit(&controller->pid);
}

bool PitchController_SetDirection(PitchController_t *controller,
                                  int8_t direction)
{
  if ((controller == NULL) || ((direction != 1) && (direction != -1)))
  {
    return false;
  }

  controller->config.pitch_direction = direction;
  return true;
}

bool PitchController_StartHold(PitchController_t *controller,
                               float target_pitch_deg)
{
  if ((controller == NULL) || (isfinite(target_pitch_deg) == 0))
  {
    return false;
  }

  controller->target_pitch_deg = target_pitch_deg;
  controller->active = true;
  controller->output_permille = 0.0f;
  controller->out_pitch = 0.0f;
  PIDDelayInit(&controller->pid);
  return true;
}

bool PitchController_Update(PitchController_t *controller,
                            float measured_pitch_deg,
                            float dt_s,
                            int16_t *pitch_permille)
{
  float errorDeg;
  float absError;
  int u_pitch;
  float requestedPermille;

  if ((controller == NULL) || (pitch_permille == NULL) ||
      (isfinite(measured_pitch_deg) == 0) || (isfinite(dt_s) == 0) ||
      (dt_s < 0.001f) || (dt_s > 1.0f))
  {
    return false;
  }

  *pitch_permille = 0;

  if (!controller->active)
  {
    return true;
  }

  errorDeg = controller->target_pitch_deg - measured_pitch_deg;
  absError = fabsf(errorDeg);
  if (absError <= controller->config.deadband_deg)
  {
    errorDeg = 0.0f;
  }

  PIDGainSet(TS, dt_s, &controller->pid);
  controller->err_pitch_deg = errorDeg;
  PID(&controller->pid);

  u_pitch = (int)(controller->out_pitch * 2.0f);
  if (u_pitch > 0)
  {
    u_pitch += (int)controller->config.pwm_boost_us;
  }
  else if (u_pitch < 0)
  {
    u_pitch -= (int)controller->config.pwm_boost_us;
  }

  if (u_pitch > (int)controller->config.pwm_limit_us)
  {
    u_pitch = (int)controller->config.pwm_limit_us;
  }
  else if (u_pitch < -(int)controller->config.pwm_limit_us)
  {
    u_pitch = -(int)controller->config.pwm_limit_us;
  }

  u_pitch *= (int)controller->config.pitch_direction;
  requestedPermille =
      ((float)u_pitch * 1000.0f) / controller->config.pwm_limit_us;
  controller->output_permille =
      PitchController_Clamp(requestedPermille, -1000.0f, 1000.0f);
  *pitch_permille = PitchController_RoundToInt16(controller->output_permille);
  return true;
}
