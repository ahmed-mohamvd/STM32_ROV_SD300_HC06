#include "pid_controller.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

static float PidController_Clamp(float value, float lower, float upper)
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

static bool PidController_IsFinite(float value)
{
  return isfinite(value) != 0;
}

bool PidController_Init(PidController_t *controller,
                        const PidControllerConfig_t *config)
{
  if ((controller == NULL) || (config == NULL) ||
      (!PidController_IsFinite(config->kp)) ||
      (!PidController_IsFinite(config->ki)) ||
      (!PidController_IsFinite(config->kd)) ||
      (config->kp < 0.0f) || (config->ki < 0.0f) ||
      (config->kd < 0.0f) ||
      (config->output_min >= config->output_max) ||
      (config->integrator_min > config->integrator_max) ||
      (config->derivative_filter_tau_s < 0.0f))
  {
    return false;
  }

  controller->config = *config;
  controller->integrator = 0.0f;
  controller->previous_measurement = 0.0f;
  controller->filtered_derivative = 0.0f;
  controller->last_output = 0.0f;
  controller->initialized = false;
  return true;
}

bool PidController_SetGains(PidController_t *controller,
                            float kp,
                            float ki,
                            float kd)
{
  if ((controller == NULL) ||
      (!PidController_IsFinite(kp)) ||
      (!PidController_IsFinite(ki)) ||
      (!PidController_IsFinite(kd)) ||
      (kp < 0.0f) || (ki < 0.0f) || (kd < 0.0f))
  {
    return false;
  }

  controller->config.kp = kp;
  controller->config.ki = ki;
  controller->config.kd = kd;
  /* Clear I/D state so a live tune does not keep old wind-up. */
  controller->integrator = 0.0f;
  controller->filtered_derivative = 0.0f;
  return true;
}

void PidController_Reset(PidController_t *controller,
                         float measurement,
                         float initial_output)
{
  if ((controller == NULL) || (!PidController_IsFinite(measurement)) ||
      (!PidController_IsFinite(initial_output)))
  {
    return;
  }

  controller->integrator = PidController_Clamp(
      initial_output,
      controller->config.integrator_min,
      controller->config.integrator_max);
  controller->previous_measurement = measurement;
  controller->filtered_derivative = 0.0f;
  controller->last_output = PidController_Clamp(
      initial_output,
      controller->config.output_min,
      controller->config.output_max);
  controller->initialized = true;
}

bool PidController_Update(PidController_t *controller,
                          float setpoint,
                          float measurement,
                          float dt_s,
                          float *output)
{
  float error;
  float proportional;
  float rawDerivative;
  float derivativeAlpha;
  float derivativeTerm;
  float candidateIntegrator;
  float unsaturatedOutput;
  bool saturatingHigh;
  bool saturatingLow;

  if ((controller == NULL) || (output == NULL) ||
      (!PidController_IsFinite(setpoint)) ||
      (!PidController_IsFinite(measurement)) ||
      (!PidController_IsFinite(dt_s)) ||
      (dt_s < 0.001f) || (dt_s > 1.0f))
  {
    return false;
  }

  if (!controller->initialized)
  {
    PidController_Reset(controller, measurement, 0.0f);
  }

  error = setpoint - measurement;
  proportional = controller->config.kp * error;

  /* Derivative on measurement avoids a kick when the depth setpoint changes. */
  rawDerivative = -(measurement - controller->previous_measurement) / dt_s;
  if (controller->config.derivative_filter_tau_s > 0.0f)
  {
    derivativeAlpha = dt_s /
        (controller->config.derivative_filter_tau_s + dt_s);
    controller->filtered_derivative += derivativeAlpha *
        (rawDerivative - controller->filtered_derivative);
  }
  else
  {
    controller->filtered_derivative = rawDerivative;
  }
  derivativeTerm = controller->config.kd * controller->filtered_derivative;

  candidateIntegrator = controller->integrator +
      (controller->config.ki * error * dt_s);
  candidateIntegrator = PidController_Clamp(
      candidateIntegrator,
      controller->config.integrator_min,
      controller->config.integrator_max);

  unsaturatedOutput = proportional + candidateIntegrator + derivativeTerm;
  saturatingHigh = (unsaturatedOutput > controller->config.output_max) &&
                   (error > 0.0f);
  saturatingLow = (unsaturatedOutput < controller->config.output_min) &&
                  (error < 0.0f);

  /* Conditional integration prevents wind-up while the actuator is pinned. */
  if ((!saturatingHigh) && (!saturatingLow))
  {
    controller->integrator = candidateIntegrator;
  }

  unsaturatedOutput = proportional + controller->integrator + derivativeTerm;
  controller->last_output = PidController_Clamp(
      unsaturatedOutput,
      controller->config.output_min,
      controller->config.output_max);
  controller->previous_measurement = measurement;
  *output = controller->last_output;
  return true;
}

uint8_t PidController_RunSelfTest(void)
{
  PidController_t controller;
  PidControllerConfig_t config = {
    .kp = 100.0f,
    .ki = 20.0f,
    .kd = 0.0f,
    .output_min = -200.0f,
    .output_max = 200.0f,
    .integrator_min = -50.0f,
    .integrator_max = 50.0f,
    .derivative_filter_tau_s = 0.1f
  };
  float output;

  if (!PidController_Init(&controller, &config))
  {
    return 1U;
  }
  PidController_Reset(&controller, 0.0f, 0.0f);

  if ((!PidController_Update(&controller, 1.0f, 0.0f, 0.02f, &output)) ||
      (output <= 0.0f))
  {
    return 2U;
  }

  if ((!PidController_Update(&controller, -1.0f, 0.0f, 0.02f, &output)) ||
      (output >= 0.0f))
  {
    return 3U;
  }

  config.kp = 1000.0f;
  if (!PidController_Init(&controller, &config))
  {
    return 4U;
  }
  PidController_Reset(&controller, 0.0f, 0.0f);
  if ((!PidController_Update(&controller, 10.0f, 0.0f, 0.02f, &output)) ||
      (output != config.output_max) ||
      (controller.integrator != 0.0f))
  {
    return 5U;
  }

  if (PidController_Update(&controller, 0.0f, 0.0f, 0.0f, &output))
  {
    return 6U;
  }

  return 0U;
}
