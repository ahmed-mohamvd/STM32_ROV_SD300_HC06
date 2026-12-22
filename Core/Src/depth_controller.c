#include "depth_controller.h"

#include "app_mode.h"
#include <math.h>
#include <stddef.h>

static float DepthController_Clamp(float value, float lower, float upper)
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

static int16_t DepthController_RoundToInt16(float value)
{
  if (value >= 0.0f)
  {
    return (int16_t)(value + 0.5f);
  }
  return (int16_t)(value - 0.5f);
}

bool DepthController_Init(DepthController_t *controller,
                          const DepthControllerConfig_t *config)
{
  if ((controller == NULL) || (config == NULL) ||
      (config->minimum_setpoint_m < 0.0f) ||
      (config->minimum_setpoint_m >= config->maximum_setpoint_m) ||
      (config->minimum_measurement_m >= config->maximum_measurement_m) ||
      (config->measurement_filter_tau_s < 0.0f) ||
      (config->maximum_output_rate_per_s <= 0.0f) ||
      (config->error_deadband_m < 0.0f) ||
      (config->measurement_jump_m < 0.0f) ||
      (config->pwm_boost_us < 0.0f) ||
      (config->rise_boost_us < 0.0f) ||
      (config->pwm_limit_us <= 0.0f) ||
      (config->hover_bias_permille < -1000.0f) ||
      (config->hover_bias_permille > 1000.0f) ||
      (config->overdepth_margin_m <= 0.0f) ||
      (config->absolute_max_depth_m <= 0.0f) ||
      (config->kp < 0.0f) || (config->ki < 0.0f) || (config->kd < 0.0f) ||
      (config->ke <= 0.0f) || (config->ku <= 0.0f) ||
      (config->sat <= 0.0f) || (config->kn < 0.0f) ||
      (config->sample_time_s < 0.001f) ||
      ((config->heave_direction != 1) && (config->heave_direction != -1)))
  {
    return false;
  }

  controller->config = *config;
  controller->err_depth = 0.0f;
  controller->out_depth = 0.0f;
  controller->filtered_depth_m = 0.0f;
  controller->output_permille = 0.0f;
  controller->active = false;
  controller->filter_initialized = false;
  controller->prev_filtered_depth_m = 0.0f;
  controller->velocity_mps = 0.0f;
  controller->p_permille = 0.0f;
  controller->integral_permille = 0.0f;
  controller->d_permille = 0.0f;
  controller->last_snapped = false;
  controller->failsafe_active = false;
  controller->overdepth_active = false;
  controller->overdepth_events = 0U;
  controller->failsafe_events = 0U;
#if APP_KALMAN_ENABLED
  Kalman1D_Init(&controller->depth_kalman, APP_KALMAN_DEPTH_Q,
                APP_KALMAN_DEPTH_R);
#endif

  PIDSourceInit(&controller->err_depth, &controller->out_depth,
                &controller->pid);
  PIDGainInit(config->sample_time_s, config->sat, config->ke, config->ku,
              config->kp, config->ki, config->kd, config->kn,
              &controller->pid);
  PIDDelayInit(&controller->pid);
  return true;
}

bool DepthController_SetPidGains(DepthController_t *controller,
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
  controller->out_depth = 0.0f;
  controller->output_permille = 0.0f;
  return true;
}

bool DepthController_SetTuning(DepthController_t *controller,
                               float hover_bias_permille,
                               float error_deadband_m,
                               float dive_boost_us,
                               float rise_boost_us)
{
  /* Written as !(in range) so a NaN is refused too. */
  if ((controller == NULL) ||
      !((hover_bias_permille >= -1000.0f) && (hover_bias_permille <= 1000.0f)) ||
      !((error_deadband_m >= 0.0f) && (error_deadband_m <= 0.5f)) ||
      !((dive_boost_us >= 0.0f) &&
        (dive_boost_us <= controller->config.pwm_limit_us)) ||
      !((rise_boost_us >= 0.0f) &&
        (rise_boost_us <= controller->config.pwm_limit_us)))
  {
    return false;
  }

  controller->config.hover_bias_permille = hover_bias_permille;
  controller->config.error_deadband_m = error_deadband_m;
  controller->config.pwm_boost_us = dive_boost_us;
  controller->config.rise_boost_us = rise_boost_us;
  return true;
}

void DepthController_GetPidGains(const DepthController_t *controller,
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

void DepthController_Disable(DepthController_t *controller)
{
  if (controller == NULL)
  {
    return;
  }

  controller->output_permille = 0.0f;
  controller->out_depth = 0.0f;
  controller->err_depth = 0.0f;
  controller->active = false;
  controller->overdepth_active = false;
  controller->filter_initialized = false;
#if APP_KALMAN_ENABLED
  Kalman1D_Reset(&controller->depth_kalman);
#endif
  PIDDelayInit(&controller->pid);
}

bool DepthController_Update(DepthController_t *controller,
                            float setpoint_m,
                            float measured_depth_m,
                            float dt_s,
                            int16_t *heave_permille)
{
#if !APP_KALMAN_ENABLED
  float filterAlpha;
#endif
  float depthErrorM;
  float requestedPermille;
  float maximumOutputStep;
  float outputStep;
  int u_depth;

  if ((controller == NULL) || (heave_permille == NULL) ||
      (isfinite(setpoint_m) == 0) || (isfinite(measured_depth_m) == 0) ||
      (isfinite(dt_s) == 0) || (dt_s < 0.001f) || (dt_s > 1.0f) ||
      (setpoint_m < controller->config.minimum_setpoint_m) ||
      (setpoint_m > controller->config.maximum_setpoint_m) ||
      (measured_depth_m < controller->config.minimum_measurement_m) ||
      (measured_depth_m > controller->config.maximum_measurement_m))
  {
    DepthController_Disable(controller);
    return false;
  }

  controller->last_snapped = false;
#if APP_KALMAN_ENABLED
  if (!controller->filter_initialized)
  {
    Kalman1D_Seed(&controller->depth_kalman, measured_depth_m);
    controller->filtered_depth_m = measured_depth_m;
    controller->filter_initialized = true;
    controller->prev_filtered_depth_m = measured_depth_m;
  }
  else if ((controller->config.measurement_jump_m > 0.0f) &&
           (fabsf(measured_depth_m - controller->filtered_depth_m) >=
            controller->config.measurement_jump_m))
  {
    /* Large jump (hand lift): resync Kalman instead of lagging. */
    Kalman1D_Seed(&controller->depth_kalman, measured_depth_m);
    controller->filtered_depth_m = measured_depth_m;
    controller->last_snapped = true;
  }
  else
  {
    controller->filtered_depth_m =
        Kalman1D_Update(&controller->depth_kalman, measured_depth_m);
  }
#else
  if (!controller->filter_initialized)
  {
    controller->filtered_depth_m = measured_depth_m;
    controller->filter_initialized = true;
  }
  else if ((controller->config.measurement_jump_m > 0.0f) &&
           (fabsf(measured_depth_m - controller->filtered_depth_m) >=
            controller->config.measurement_jump_m))
  {
    controller->filtered_depth_m = measured_depth_m;
  }
  else if (controller->config.measurement_filter_tau_s > 0.0f)
  {
    filterAlpha = dt_s /
        (controller->config.measurement_filter_tau_s + dt_s);
    controller->filtered_depth_m += filterAlpha *
        (measured_depth_m - controller->filtered_depth_m);
  }
  else
  {
    controller->filtered_depth_m = measured_depth_m;
  }
#endif

  /* Logging only: vertical speed of the filtered depth. */
  controller->velocity_mps =
      (controller->filtered_depth_m - controller->prev_filtered_depth_m) / dt_s;
  controller->prev_filtered_depth_m = controller->filtered_depth_m;

  depthErrorM = setpoint_m - controller->filtered_depth_m;
  if (fabsf(depthErrorM) <= controller->config.error_deadband_m)
  {
    depthErrorM = 0.0f;
  }

  if (!controller->active)
  {
    PIDDelayInit(&controller->pid);
    controller->output_permille = 0.0f;
    controller->out_depth = 0.0f;
    controller->active = true;
  }

  /* Keep classic discrete coeffs matched to the actual sample period. */
  PIDGainSet(TS, dt_s, &controller->pid);

  controller->err_depth = depthErrorM;
  PID(&controller->pid);

  /*
   * Mapping: u_depth = out * 2, then dive/rise boost, clamp to pwm_limit_us.
   * Hover bias is ON-TARGET only (inside the deadband).
   * Convert us → heave permille (1000‰ ≈ pwm_limit_us).
   */
  if (depthErrorM == 0.0f)
  {
    /* On target: hold with hover bias only (- = up for a heavy ROV). */
    controller->out_depth = 0.0f;
    requestedPermille = controller->config.hover_bias_permille;
    controller->p_permille = 0.0f;
    controller->integral_permille = 0.0f;
  }
  else
  {
    u_depth = (int)(controller->out_depth * 2.0f);
    controller->p_permille = (float)u_depth;
    controller->integral_permille = 0.0f;
    if (u_depth > 0)
    {
      u_depth += (int)controller->config.pwm_boost_us;
      controller->integral_permille = controller->config.pwm_boost_us;
    }
    else if (u_depth < 0)
    {
      u_depth -= (int)controller->config.rise_boost_us;
      controller->integral_permille = -controller->config.rise_boost_us;
    }

    if (u_depth > (int)controller->config.pwm_limit_us)
    {
      u_depth = (int)controller->config.pwm_limit_us;
    }
    else if (u_depth < -(int)controller->config.pwm_limit_us)
    {
      u_depth = -(int)controller->config.pwm_limit_us;
    }

    u_depth *= (int)controller->config.heave_direction;
    requestedPermille =
        ((float)u_depth * 1000.0f) / controller->config.pwm_limit_us;
    /* Do NOT add hover bias while chasing — that canceled dive on the float hull. */
  }

  /* Too-deep safety. "Up" is negative heave times heave_direction. */
  {
    const float direction = (float)controller->config.heave_direction;
    float downPermille = requestedPermille * direction;
    const bool tooDeep =
        controller->filtered_depth_m >
        (setpoint_m + controller->config.overdepth_margin_m);
    const bool belowAbsolute =
        controller->filtered_depth_m > controller->config.absolute_max_depth_m;

    if (belowAbsolute)
    {
      downPermille = -1000.0f;
    }
    else if (tooDeep)
    {
      const float minimumRise = (controller->config.rise_boost_us * 1000.0f) /
                                controller->config.pwm_limit_us;
      if (downPermille > -minimumRise)
      {
        downPermille = -minimumRise;
      }
    }
    requestedPermille = downPermille * direction;

    if ((tooDeep || belowAbsolute) && (!controller->overdepth_active))
    {
      ++controller->overdepth_events;
    }
    controller->overdepth_active = tooDeep || belowAbsolute;
  }

  if ((controller->output_permille * requestedPermille) < 0.0f)
  {
    controller->output_permille = requestedPermille;
    PIDDelayInit(&controller->pid);
  }
  else
  {
    maximumOutputStep = controller->config.maximum_output_rate_per_s * dt_s;
    outputStep = DepthController_Clamp(
        requestedPermille - controller->output_permille,
        -maximumOutputStep,
        maximumOutputStep);
    controller->output_permille += outputStep;
  }

  controller->output_permille = DepthController_Clamp(
      controller->output_permille, -1000.0f, 1000.0f);
  *heave_permille = DepthController_RoundToInt16(controller->output_permille);
  return true;
}

uint8_t DepthController_RunSelfTest(void)
{
  DepthController_t controller;
  DepthControllerConfig_t config = {
    .kp = 0.2f,
    .ki = 0.0f,
    .kd = 0.0f,
    .ke = 1.0f,
    .ku = 100.0f,
    .sat = 1.0f,
    .kn = 10.0f,
    .sample_time_s = 0.02f,
    .minimum_setpoint_m = 0.0f,
    .maximum_setpoint_m = 10.0f,
    .minimum_measurement_m = -0.5f,
    .maximum_measurement_m = 31.0f,
    .measurement_filter_tau_s = 0.1f,
    .maximum_output_rate_per_s = 20000.0f,
    .error_deadband_m = 0.0f,
    .measurement_jump_m = 0.0f,
    .pwm_boost_us = 80.0f,
    .rise_boost_us = 80.0f,
    .pwm_limit_us = 300.0f,
    .hover_bias_permille = 0.0f,
    .overdepth_margin_m = 0.3f,
    .absolute_max_depth_m = 2.0f,
    .heave_direction = 1
  };
  int16_t heave;

  if (!DepthController_Init(&controller, &config))
  {
    return 1U;
  }
  if ((!DepthController_Update(&controller, 1.0f, 0.0f, 0.02f, &heave)) ||
      (heave <= 0))
  {
    return 2U;
  }

  DepthController_Disable(&controller);
  config.heave_direction = -1;
  if ((!DepthController_Init(&controller, &config)) ||
      (!DepthController_Update(&controller, 1.0f, 0.0f, 0.02f, &heave)) ||
      (heave >= 0))
  {
    return 3U;
  }

  if (DepthController_Update(&controller, 40.0f, 0.0f, 0.02f, &heave))
  {
    return 4U;
  }

  /* Below the absolute limit it must rise even when the target is deeper. */
  DepthController_Disable(&controller);
  config.heave_direction = 1;
  if ((!DepthController_Init(&controller, &config)) ||
      (!DepthController_Update(&controller, 3.0f, 2.2f, 0.02f, &heave)) ||
      (heave >= 0))
  {
    return 5U;
  }

  return 0U;
}
