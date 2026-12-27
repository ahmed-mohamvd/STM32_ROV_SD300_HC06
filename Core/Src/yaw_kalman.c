/* yaw_kalman.c
 * Predict: heading moves with (raw gyro - bias).
 * Correct: BNO08X heading = true heading + slow drift. */
#include "yaw_kalman.h"

/* ---- tuning ---- */
#define Q_YAW    0.01f     /* gyro noise                                     */
#define Q_BIAS   1e-6f     /* how fast the gyro bias may change              */
#define Q_DRIFT  0.004f    /* how fast the BNO08X heading may drift          */
#define R_BNO    0.09f     /* heading noise, bigger = smoother but slower    */

float wrap180(float a)
{
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void YawKalman_Init(YawKalman *k, float gyroBias)
{
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) k->P[i][j] = 0.0f;
  k->yaw = 0.0f;
  k->bias = gyroBias;
  k->drift = 0.0f;
  k->P[0][0] = 0.01f;
  k->P[1][1] = 1.0f;
}

void YawKalman_Predict(YawKalman *k, float rate, float dt)
{
  k->yaw = wrap180(k->yaw + (rate - k->bias) * dt);
  for (int j = 0; j < 3; j++) k->P[0][j] -= dt * k->P[1][j];
  for (int i = 0; i < 3; i++) k->P[i][0] -= dt * k->P[i][1];
  k->P[0][0] += Q_YAW * dt;
  k->P[1][1] += Q_BIAS * dt;
  k->P[2][2] += Q_DRIFT * dt;
}

/* measurement = yaw + h * drift + noise(R) */
static void correct(YawKalman *k, float measured, float h, float R)
{
  float c[3];
  for (int i = 0; i < 3; i++) c[i] = k->P[i][0] + h * k->P[i][2];
  float S = c[0] + h * c[2] + R;
  float error = wrap180(measured - k->yaw - h * k->drift);

  k->yaw   = wrap180(k->yaw + c[0] / S * error);
  k->bias  += c[1] / S * error;
  k->drift += c[2] / S * error;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) k->P[i][j] -= c[i] * c[j] / S;
}

void YawKalman_CorrectBno(YawKalman *k, float yaw)
{
  correct(k, yaw, 1.0f, R_BNO);
}

void YawKalman_FixAbsolute(YawKalman *k, float yaw, float sigma)
{
  correct(k, yaw, 0.0f, sigma * sigma);
}
