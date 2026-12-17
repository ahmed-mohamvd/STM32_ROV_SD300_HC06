#include "depth_controller.h"

#include "app_mode.h"
#include <math.h>
#include <stddef.h>

#define DEPTH_DT_MIN_S   0.01f
#define DEPTH_DT_MAX_S   0.30f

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

/* Move output_permille toward target, limited by the slew rate. */
static void DepthController_Slew(DepthController_t *controller,
                                 float target_permille,
                                 float dt_s)
{
  float maximumStep = controller->config.maximum_output_rate_per_s * dt_s;
  float step = DepthController_Clamp(
      target_permille - controller->output_permille,
      -maximumStep, maximumStep);

  controller->output_permille = DepthController_Clamp(
      controller->output_permille + step,
      -controller->config.output_limit_permille,
      controller->config.output_limit_permille);
}

static void DepthController_ResetDynamics(DepthController_t *controller)
{
  controller->integral_permille = 0.0f;
  controller->p_permille = 0.0f;
  controller->d_permille = 0.0f;
  controller->velocity_mps = 0.0f;
  controller->derivative_initialized = false;
  controller->last_snapped = false;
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
      (config->hover_bias_permille < -1000.0f) ||
      (config->hover_bias_permille > 1000.0f) ||
      (config->integral_limit_permille < 0.0f) ||
      (config->output_limit_permille <= 0.0f) ||
      (config->output_limit_permille > 1000.0f) ||
      (config->integral_zone_m <= 0.0f) ||
      (config->overdepth_margin_m <= 0.0f) ||
      (config->absolute_max_depth_m <= 0.0f) ||
      (config->failsafe_permille > 0.0f) ||
      (config->failsafe_permille < -1000.0f) ||
      (config->resume_good_samples == 0U) ||
      (config->kp < 0.0f) || (config->ki < 0.0f) || (config->kd < 0.0f) ||
      (config->kn < 0.0f) ||
      (config->sample_time_s < 0.001f) ||
      ((config->heave_direction != 1) && (config->heave_direction != -1)))
  {
    return false;
  }

  controller->config = *config;
  controller->filtered_depth_m = 0.0f;
  controller->previous_depth_m = 0.0f;
  controller->output_permille = 0.0f;
  controller->active = false;
  controller->filter_initialized = false;
  controller->failsafe_active = false;
  controller->good_sample_count = 0U;
  controller->overdepth_active = false;
  controller->overdepth_events = 0U;
  controller->failsafe_events = 0U;
  DepthController_ResetDynamics(controller);
#if APP_KALMAN_ENABLED
  Kalman1D_Init(&controller->depth_kalman, APP_KALMAN_DEPTH_Q,
                APP_KALMAN_DEPTH_R);
#endif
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
  /* Integral is stored in permille, so it stays bumpless across a Ki change.
   * Only drop it when integral action is switched off. */
  if (ki == 0.0f)
  {
    controller->integral_permille = 0.0f;
  }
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
    *kp = controller->config.kp;
  }
  if (ki != NULL)
  {
    *ki = controller->config.ki;
  }
  if (kd != NULL)
  {
    *kd = controller->config.kd;
  }
}

bool DepthController_SetTuning(DepthController_t *controller,
                               float hover_bias_permille,
                               float deadband_m,
                               float slew_per_s)
{
  if ((controller == NULL) ||
      (isfinite(hover_bias_permille) == 0) ||
      (isfinite(deadband_m) == 0) || (isfinite(slew_per_s) == 0) ||
      (hover_bias_permille < -1000.0f) || (hover_bias_permille > 1000.0f) ||
      (deadband_m < 0.0f) || (deadband_m > 0.5f) ||
      (slew_per_s < 50.0f) || (slew_per_s > 20000.0f))
  {
    return false;
  }

  controller->config.hover_bias_permille = hover_bias_permille;
  controller->config.error_deadband_m = deadband_m;
  controller->config.maximum_output_rate_per_s = slew_per_s;
  return true;
}

bool DepthController_SetSafetyTuning(DepthController_t *controller,
                                     float overdepth_margin_m,
                                     float integral_limit_permille,
                                     float integral_zone_m)
{
  if ((controller == NULL) ||
      (isfinite(overdepth_margin_m) == 0) ||
      (isfinite(integral_limit_permille) == 0) ||
      (isfinite(integral_zone_m) == 0) ||
      (overdepth_margin_m < 0.05f) || (overdepth_margin_m > 2.0f) ||
      (integral_limit_permille < 0.0f) ||
      (integral_limit_permille > 1000.0f) ||
      (integral_zone_m < 0.02f) || (integral_zone_m > 2.0f))
  {
    return false;
  }

  controller->config.overdepth_margin_m = overdepth_margin_m;
  controller->config.integral_limit_permille = integral_limit_permille;
  controller->config.integral_zone_m = integral_zone_m;
  controller->integral_permille = DepthController_Clamp(
      controller->integral_permille,
      -integral_limit_permille, integral_limit_permille);
  return true;
}

void DepthController_Disable(DepthController_t *controller)
{
  if (controller == NULL)
  {
    return;
  }

  controller->output_permille = 0.0f;
  controller->active = false;
  controller->filter_initialized = false;
  controller->failsafe_active = false;
  controller->good_sample_count = 0U;
  controller->overdepth_active = false;
  DepthController_ResetDynamics(controller);
#if APP_KALMAN_ENABLED
  Kalman1D_Reset(&controller->depth_kalman);
#endif
}

void DepthController_Fallback(DepthController_t *controller,
                              float dt_s,
                              int16_t *heave_permille)
{
  float target;

  if ((controller == NULL) || (heave_permille == NULL))
  {
    return;
  }
  if ((isfinite(dt_s) == 0) || (dt_s <= 0.0f))
  {
    dt_s = 0.02f;
  }
  if (dt_s > DEPTH_DT_MAX_S)
  {
    dt_s = DEPTH_DT_MAX_S;
  }

  if (!controller->failsafe_active)
  {
    controller->failsafe_active = true;
    ++controller->failsafe_events;
  }
  controller->good_sample_count = 0U;
  controller->overdepth_active = false;

  /* Never push down without a depth reading: small rise (buoyant hull
   * surfaces). */
  target = controller->config.failsafe_permille *
      (float)controller->config.heave_direction;
  DepthController_Slew(controller, target, dt_s);
  *heave_permille = DepthController_RoundToInt16(controller->output_permille);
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
  const DepthControllerConfig_t *cfg;
  float errorM;
  float pErrorM;
  float rawVelocity;
  float alpha;
  float iLimit;
  float candidateIntegral;
  float unsaturated;
  float limit;
  float target;
  bool snapped = false;

  if ((controller == NULL) || (heave_permille == NULL))
  {
    return false;
  }

  cfg = &controller->config;

  /* Bad input: do NOT zero the output (that let the hull pop up / fall).
   * Caller uses DepthController_Fallback; filter resyncs on the next sample. */
  if ((isfinite(setpoint_m) == 0) || (isfinite(measured_depth_m) == 0) ||
      (isfinite(dt_s) == 0) || (dt_s <= 0.0f) ||
      (setpoint_m < cfg->minimum_setpoint_m) ||
      (setpoint_m > cfg->maximum_setpoint_m) ||
      (measured_depth_m < cfg->minimum_measurement_m) ||
      (measured_depth_m > cfg->maximum_measurement_m))
  {
    controller->filter_initialized = false;
    controller->derivative_initialized = false;
    return false;
  }

  dt_s = DepthController_Clamp(dt_s, DEPTH_DT_MIN_S, DEPTH_DT_MAX_S);

  /* ---- Measurement filter ---- */
  if (!controller->filter_initialized)
  {
#if APP_KALMAN_ENABLED
    Kalman1D_Seed(&controller->depth_kalman, measured_depth_m);
#endif
    controller->filtered_depth_m = measured_depth_m;
    controller->filter_initialized = true;
    snapped = true;
  }
  else if ((cfg->measurement_jump_m > 0.0f) &&
           (fabsf(measured_depth_m - controller->filtered_depth_m) >=
            cfg->measurement_jump_m))
  {
#if APP_KALMAN_ENABLED
    Kalman1D_Seed(&controller->depth_kalman, measured_depth_m);
#endif
    controller->filtered_depth_m = measured_depth_m;
    snapped = true;
  }
  else
  {
#if APP_KALMAN_ENABLED
    controller->filtered_depth_m =
        Kalman1D_Update(&controller->depth_kalman, measured_depth_m);
#else
    if (cfg->measurement_filter_tau_s > 0.0f)
    {
      filterAlpha = dt_s / (cfg->measurement_filter_tau_s + dt_s);
      controller->filtered_depth_m += filterAlpha *
          (measured_depth_m - controller->filtered_depth_m);
    }
    else
    {
      controller->filtered_depth_m = measured_depth_m;
    }
#endif
  }

  if (!controller->active)
  {
    /* Fresh start: no integral, output ramps from its current value. */
    DepthController_ResetDynamics(controller);
    controller->active = true;
  }

  controller->last_snapped = snapped;

  /* ---- Derivative on measurement (filtered), no setpoint kick ---- */
  if (snapped || !controller->derivative_initialized)
  {
    controller->previous_depth_m = controller->filtered_depth_m;
    controller->velocity_mps = 0.0f;
    controller->derivative_initialized = true;
  }
  else
  {
    rawVelocity = (controller->filtered_depth_m -
                   controller->previous_depth_m) / dt_s;
    controller->previous_depth_m = controller->filtered_depth_m;
    if (cfg->kn > 0.0f)
    {
      alpha = (cfg->kn * dt_s) / (1.0f + (cfg->kn * dt_s));
      controller->velocity_mps += alpha *
          (rawVelocity - controller->velocity_mps);
    }
    else
    {
      controller->velocity_mps = rawVelocity;
    }
  }
  controller->d_permille = -1000.0f * cfg->kd * controller->velocity_mps;

  /* Leaving failsafe: need N good samples in a row, then restart the PID
   * with a clean integral. Until then keep the safe (rising) output. */
  if (controller->failsafe_active)
  {
    ++controller->good_sample_count;
    if (controller->good_sample_count < cfg->resume_good_samples)
    {
      DepthController_Slew(controller,
                           cfg->failsafe_permille *
                               (float)cfg->heave_direction,
                           dt_s);
      *heave_permille =
          DepthController_RoundToInt16(controller->output_permille);
      return true;
    }
    controller->failsafe_active = false;
    controller->good_sample_count = 0U;
    controller->integral_permille = 0.0f;
  }

  /* ---- Proportional with continuous deadband ---- */
  errorM = setpoint_m - controller->filtered_depth_m;
  if (errorM > cfg->error_deadband_m)
  {
    pErrorM = errorM - cfg->error_deadband_m;
  }
  else if (errorM < -cfg->error_deadband_m)
  {
    pErrorM = errorM + cfg->error_deadband_m;
  }
  else
  {
    pErrorM = 0.0f;
  }
  controller->p_permille = 1000.0f * cfg->kp * pErrorM;

  /* ---- Integral with clamp + conditional integration ---- */
  limit = cfg->output_limit_permille;
  iLimit = cfg->integral_limit_permille;
  if (cfg->ki <= 0.0f)
  {
    controller->integral_permille = 0.0f;
  }
  else if (fabsf(errorM) < cfg->integral_zone_m)
  {
    candidateIntegral = controller->integral_permille +
        (1000.0f * cfg->ki * errorM * dt_s);
    candidateIntegral = DepthController_Clamp(candidateIntegral,
                                              -iLimit, iLimit);
    unsaturated = cfg->hover_bias_permille + controller->p_permille +
        candidateIntegral + controller->d_permille;
    /* Freeze only if it would push further into saturation. */
    if (!(((unsaturated > limit) && (errorM > 0.0f)) ||
          ((unsaturated < -limit) && (errorM < 0.0f))))
    {
      controller->integral_permille = candidateIntegral;
    }
  }

  target = cfg->hover_bias_permille + controller->p_permille +
      controller->integral_permille + controller->d_permille;
  target = DepthController_Clamp(target, -limit, limit);

  /* Over-depth cutoff: too deep -> never push down; far too deep -> rise. */
  if ((controller->filtered_depth_m > cfg->absolute_max_depth_m) ||
      (controller->filtered_depth_m >
       (setpoint_m + cfg->overdepth_margin_m)))
  {
    if (!controller->overdepth_active)
    {
      controller->overdepth_active = true;
      ++controller->overdepth_events;
    }
    if (target > 0.0f)
    {
      target = 0.0f;
    }
    if ((controller->filtered_depth_m > cfg->absolute_max_depth_m) &&
        (target > cfg->failsafe_permille))
    {
      target = cfg->failsafe_permille;
    }
    /* Do not let the integral keep a push-down memory while too deep. */
    if (controller->integral_permille > 0.0f)
    {
      controller->integral_permille = 0.0f;
    }
  }
  else
  {
    controller->overdepth_active = false;
  }

  target *= (float)cfg->heave_direction;

  /* Slew always (also through zero), never reset on sign change. */
  DepthController_Slew(controller, target, dt_s);
  *heave_permille = DepthController_RoundToInt16(controller->output_permille);
  return true;
}

uint8_t DepthController_RunSelfTest(void)
{
  DepthController_t controller;
  DepthControllerConfig_t config = {
    .kp = 2.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .kn = 10.0f,
    .sample_time_s = 0.1f,
    .minimum_setpoint_m = 0.0f,
    .maximum_setpoint_m = 10.0f,
    .minimum_measurement_m = -0.5f,
    .maximum_measurement_m = 31.0f,
    .measurement_filter_tau_s = 0.1f,
    .maximum_output_rate_per_s = 20000.0f,
    .error_deadband_m = 0.0f,
    .measurement_jump_m = 0.0f,
    .hover_bias_permille = 0.0f,
    .integral_limit_permille = 700.0f,
    .output_limit_permille = 1000.0f,
    .integral_zone_m = 0.3f,
    .overdepth_margin_m = 0.3f,
    .absolute_max_depth_m = 2.0f,
    .failsafe_permille = -150.0f,
    .resume_good_samples = 5U,
    .heave_direction = 1
  };
  int16_t heave;

  if (!DepthController_Init(&controller, &config))
  {
    return 1U;
  }
  /* Target deeper than measured -> positive (dive) heave. */
  if ((!DepthController_Update(&controller, 1.0f, 0.0f, 0.1f, &heave)) ||
      (heave <= 0))
  {
    return 2U;
  }

  DepthController_Disable(&controller);
  config.heave_direction = -1;
  if ((!DepthController_Init(&controller, &config)) ||
      (!DepthController_Update(&controller, 1.0f, 0.0f, 0.1f, &heave)) ||
      (heave >= 0))
  {
    return 3U;
  }

  /* Out-of-range setpoint must be rejected. */
  if (DepthController_Update(&controller, 40.0f, 0.0f, 0.1f, &heave))
  {
    return 4U;
  }

  /* Slew: from 0, one 0.1 s step at 1500/s may move at most 150. */
  config.heave_direction = 1;
  config.maximum_output_rate_per_s = 1500.0f;
  if ((!DepthController_Init(&controller, &config)) ||
      (!DepthController_Update(&controller, 1.0f, 0.0f, 0.1f, &heave)) ||
      (heave > 151) || (heave <= 0))
  {
    return 5U;
  }

  /* Over-depth: 0.5 m below a 0.1 m target must never push down. */
  config.maximum_output_rate_per_s = 20000.0f;
  if ((!DepthController_Init(&controller, &config)) ||
      (!DepthController_Update(&controller, 0.1f, 0.6f, 0.1f, &heave)) ||
      (heave > 0))
  {
    return 6U;
  }

  /* Failsafe must never push down. */
  DepthController_Fallback(&controller, 0.1f, &heave);
  if (heave > 0)
  {
    return 7U;
  }

  return 0U;
}
