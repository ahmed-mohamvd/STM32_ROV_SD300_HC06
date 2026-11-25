#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float kp;
  float ki;
  float kd;
  float output_min;
  float output_max;
  float integrator_min;
  float integrator_max;
  float derivative_filter_tau_s;
} PidControllerConfig_t;

typedef struct
{
  PidControllerConfig_t config;
  float integrator;
  float previous_measurement;
  float filtered_derivative;
  float last_output;
  bool initialized;
} PidController_t;

bool PidController_Init(PidController_t *controller,
                        const PidControllerConfig_t *config);
bool PidController_SetGains(PidController_t *controller,
                            float kp,
                            float ki,
                            float kd);
void PidController_Reset(PidController_t *controller,
                         float measurement,
                         float initial_output);
bool PidController_Update(PidController_t *controller,
                          float setpoint,
                          float measurement,
                          float dt_s,
                          float *output);

uint8_t PidController_RunSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */
