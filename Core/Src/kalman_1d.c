#include "kalman_1d.h"

#include <math.h>
#include <stddef.h>

static float Kalman1D_Wrap180(float angle_deg)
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

void Kalman1D_Init(Kalman1D_t *filter, float process_noise_q, float measure_noise_r)
{
  if (filter == NULL)
  {
    return;
  }

  filter->x = 0.0f;
  filter->P = 1.0f;
  filter->Q = (process_noise_q > 0.0f) ? process_noise_q : 1.0e-4f;
  filter->R = (measure_noise_r > 0.0f) ? measure_noise_r : 1.0e-2f;
  filter->initialized = 0U;
}

void Kalman1D_Reset(Kalman1D_t *filter)
{
  if (filter == NULL)
  {
    return;
  }

  filter->initialized = 0U;
  filter->P = 1.0f;
}

void Kalman1D_Seed(Kalman1D_t *filter, float measurement)
{
  if (filter == NULL)
  {
    return;
  }

  filter->x = measurement;
  filter->P = filter->R;
  filter->initialized = 1U;
}

float Kalman1D_Update(Kalman1D_t *filter, float measurement)
{
  float innovation;
  float S;
  float K;

  if (filter == NULL)
  {
    return measurement;
  }

  if (filter->initialized == 0U)
  {
    Kalman1D_Seed(filter, measurement);
    return filter->x;
  }

  /* Predict as random walk (no control). */
  filter->P += filter->Q;

  innovation = measurement - filter->x;
  S = filter->P + filter->R;
  if (S < 1.0e-9f)
  {
    S = 1.0e-9f;
  }
  K = filter->P / S;
  filter->x += K * innovation;
  filter->P *= (1.0f - K);
  if (filter->P < 1.0e-9f)
  {
    filter->P = 1.0e-9f;
  }
  return filter->x;
}

float Kalman1D_PredictUpdate(Kalman1D_t *filter,
                             float rate_times_dt,
                             float measurement)
{
  float innovation;
  float S;
  float K;

  if (filter == NULL)
  {
    return measurement;
  }

  if (filter->initialized == 0U)
  {
    Kalman1D_Seed(filter, measurement);
    return filter->x;
  }

  filter->x += rate_times_dt;
  filter->P += filter->Q;

  innovation = measurement - filter->x;
  S = filter->P + filter->R;
  if (S < 1.0e-9f)
  {
    S = 1.0e-9f;
  }
  K = filter->P / S;
  filter->x += K * innovation;
  filter->P *= (1.0f - K);
  if (filter->P < 1.0e-9f)
  {
    filter->P = 1.0e-9f;
  }
  return filter->x;
}

float Kalman1D_PredictUpdateAngleDeg(Kalman1D_t *filter,
                                     float rate_deg_s,
                                     float dt_s,
                                     float measurement_deg)
{
  float innovation;
  float S;
  float K;

  if (filter == NULL)
  {
    return measurement_deg;
  }

  if ((isfinite(dt_s) == 0) || (dt_s < 0.0005f) || (dt_s > 0.5f))
  {
    dt_s = 0.02f;
  }

  if (filter->initialized == 0U)
  {
    Kalman1D_Seed(filter, Kalman1D_Wrap180(measurement_deg));
    return filter->x;
  }

  filter->x = Kalman1D_Wrap180(filter->x + (rate_deg_s * dt_s));
  filter->P += filter->Q;

  innovation = Kalman1D_Wrap180(measurement_deg - filter->x);
  S = filter->P + filter->R;
  if (S < 1.0e-9f)
  {
    S = 1.0e-9f;
  }
  K = filter->P / S;
  filter->x = Kalman1D_Wrap180(filter->x + (K * innovation));
  filter->P *= (1.0f - K);
  if (filter->P < 1.0e-9f)
  {
    filter->P = 1.0e-9f;
  }
  return filter->x;
}
