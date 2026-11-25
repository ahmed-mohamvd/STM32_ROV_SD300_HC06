#ifndef KALMAN_1D_H
#define KALMAN_1D_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Scalar (1-state) Kalman filter.
 * Predict: x += u  (u is already rate*dt for angles), P += Q
 * Update:  innovation = z - x, K = P/(P+R), x += K*innovation, P *= (1-K)
 */
typedef struct
{
  float x;
  float P;
  float Q;
  float R;
  uint8_t initialized;
} Kalman1D_t;

void Kalman1D_Init(Kalman1D_t *filter, float process_noise_q, float measure_noise_r);
void Kalman1D_Reset(Kalman1D_t *filter);
void Kalman1D_Seed(Kalman1D_t *filter, float measurement);

/* Random-walk / position: no control input. */
float Kalman1D_Update(Kalman1D_t *filter, float measurement);

/* Integrated rate then measurement (roll/pitch/yaw). */
float Kalman1D_PredictUpdate(Kalman1D_t *filter,
                             float rate_times_dt,
                             float measurement);

/* Same as PredictUpdate but wraps angles to [-180, +180] deg. */
float Kalman1D_PredictUpdateAngleDeg(Kalman1D_t *filter,
                                     float rate_deg_s,
                                     float dt_s,
                                     float measurement_deg);

#ifdef __cplusplus
}
#endif

#endif /* KALMAN_1D_H */
