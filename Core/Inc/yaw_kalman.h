/* yaw_kalman.h - Kalman filter for the heading (yaw) */
#ifndef YAW_KALMAN_H
#define YAW_KALMAN_H

typedef struct {
  float yaw;      /* filtered heading                        [deg]   */
  float bias;     /* error of the raw gyro                   [deg/s] */
  float drift;    /* slow error of the BNO08X heading itself [deg]   */
  float P[3][3];  /* uncertainty of the three values above           */
} YawKalman;

float wrap180(float deg);

void YawKalman_Init(YawKalman *k, float gyroBias);
/* every gyro sample: heading rate [deg/s], time since the last one [s] */
void YawKalman_Predict(YawKalman *k, float rate, float dt);
/* every BNO08X heading sample [deg] */
void YawKalman_CorrectBno(YawKalman *k, float yaw);
/* a TRUE heading from a camera, pool line, etc. sigma = its error [deg].
 * Only this removes long-term drift. */
void YawKalman_FixAbsolute(YawKalman *k, float yaw, float sigma);

#endif
