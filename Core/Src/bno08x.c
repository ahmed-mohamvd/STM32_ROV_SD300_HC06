/* bno08x.c - small BNO08X driver for STM32 HAL over I2C.
 *
 * The BNO08X has no simple registers. It exchanges packets (SHTP):
 *   byte 0-1  packet length including this header (bit 15 = continuation)
 *   byte 2    channel: 1 = reset/on/sleep, 2 = control, 3 = sensor reports
 *   byte 3    sequence number, counted per channel
 *   byte 4..  data
 */
#include "bno08x.h"
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

#define CH_EXECUTABLE  1
#define CH_CONTROL     2
#define CH_REPORTS     3

#define REP_GYRO_UNCAL     0x07   /* raw gyro + estimated bias            */
#define REP_GAME_ROTATION  0x08   /* orientation without the magnetometer */
#define REP_TIME_BASE      0xFB
#define REP_TIME_REBASE    0xFA
#define CMD_SET_FEATURE    0xFD
#define CMD_PRODUCT_ID     0xF9
#define RSP_PRODUCT_ID     0xF8

#define RAD_TO_DEG   57.2957795f
#define I2C_TIMEOUT  100u          /* ms */
#define RX_SIZE      384u

static uint8_t rx[RX_SIZE];

/* ROV: sleep instead of HAL_Delay(), so other tasks run while we wait.
 * +1 because the first tick may already be nearly over. */
static void waitMs(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 1u); }

static int16_t rd16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

/* ---------- packets ---------------------------------------------------- */

static bool sendPacket(BNO08X *b, uint8_t channel, const uint8_t *data, uint8_t n)
{
  uint8_t tx[24];
  uint16_t len = (uint16_t)n + 4u;
  if (len > sizeof tx) return false;
  tx[0] = (uint8_t)len;
  tx[1] = 0;
  tx[2] = channel;
  tx[3] = b->seq[channel]++;
  memcpy(&tx[4], data, n);
  return HAL_I2C_Master_Transmit(b->hi2c, b->address << 1, tx, len, I2C_TIMEOUT) == HAL_OK;
}

/* Reads one packet into rx[]. Returns its length, or 0 if there is none. */
static uint16_t readPacket(BNO08X *b)
{
  uint8_t h[4];
  uint16_t dev = b->address << 1;

  /* 1) read only the header to learn the length */
  if (HAL_I2C_Master_Receive(b->hi2c, dev, h, 4, I2C_TIMEOUT) != HAL_OK) return 0;
  uint16_t len = (uint16_t)((h[0] | (h[1] << 8)) & 0x7FFF);
  if (len <= 4 || len == 0x7FFF) return 0;

  /* 2) read the whole packet, the chip sends the header again */
  uint16_t n = (len > RX_SIZE) ? RX_SIZE : len;
  if (HAL_I2C_Master_Receive(b->hi2c, dev, rx, n, I2C_TIMEOUT) != HAL_OK) return 0;
  if (len <= RX_SIZE) return len;

  /* Too big for us: read the rest and throw it away */
  uint16_t rest = len - n;
  while (rest > 0) {
    n = (rest + 4u > RX_SIZE) ? RX_SIZE : (uint16_t)(rest + 4u);
    if (HAL_I2C_Master_Receive(b->hi2c, dev, rx, n, I2C_TIMEOUT) != HAL_OK) return 0;
    rest -= (uint16_t)(n - 4u);
  }
  return 0;
}

/* Reads packets until one has this channel and first data byte. */
static bool waitFor(BNO08X *b, uint8_t channel, uint8_t firstByte, uint32_t timeout_ms)
{
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < timeout_ms) {
    uint16_t len = readPacket(b);
    if (len > 4 && rx[2] == channel && rx[4] == firstByte) return true;
    if (len == 0) waitMs(2);
  }
  return false;
}

/* ---------- start-up --------------------------------------------------- */

/* If the STM32 was reset in the middle of a transfer, the sensor can hold SDA
 * low forever. Nine clock pulses free it. This replaces the RST wire. */
static void freeBus(I2C_HandleTypeDef *hi2c)
{
  GPIO_InitTypeDef g = {0};
  /* ROV: the depth sensor task also changes GPIOB pin modes (PB4). Pin set-up
   * is read-modify-write, so it must not be interrupted by another task. */
  vTaskSuspendAll();
  HAL_I2C_DeInit(hi2c);

  HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BNO_SDA_PORT, BNO_SDA_PIN, GPIO_PIN_SET);
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin   = BNO_SCL_PIN;
  HAL_GPIO_Init(BNO_SCL_PORT, &g);
  g.Pin   = BNO_SDA_PIN;
  HAL_GPIO_Init(BNO_SDA_PORT, &g);
  (void)xTaskResumeAll();

  for (int i = 0; i < 9; i++) {
    HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_PIN, GPIO_PIN_RESET);
    waitMs(1);
    HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_PIN, GPIO_PIN_SET);
    waitMs(1);
  }
  /* STOP condition: SDA rises while SCL is high */
  HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BNO_SDA_PORT, BNO_SDA_PIN, GPIO_PIN_RESET);
  waitMs(1);
  HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_PIN, GPIO_PIN_SET);
  waitMs(1);
  HAL_GPIO_WritePin(BNO_SDA_PORT, BNO_SDA_PIN, GPIO_PIN_SET);
  waitMs(1);

  vTaskSuspendAll();
  HAL_I2C_Init(hi2c);              /* gives PB6/PB7 back to I2C1 */
  (void)xTaskResumeAll();
}

static bool enableReport(BNO08X *b, uint8_t report, uint32_t interval_us)
{
  uint8_t d[17] = {0};
  d[0] = CMD_SET_FEATURE;
  d[1] = report;
  d[5] = (uint8_t)(interval_us);
  d[6] = (uint8_t)(interval_us >> 8);
  d[7] = (uint8_t)(interval_us >> 16);
  d[8] = (uint8_t)(interval_us >> 24);
  return sendPacket(b, CH_CONTROL, d, sizeof d);
}

BNO08X_Status BNO08X_Init(BNO08X *b, I2C_HandleTypeDef *hi2c, uint32_t interval_us)
{
  memset(b, 0, sizeof *b);
  b->hi2c = hi2c;
  b->qw = 1.0f;

  freeBus(hi2c);
  waitMs(300);                                    /* chip boot time */

  if      (HAL_I2C_IsDeviceReady(hi2c, 0x4B << 1, 3, 50) == HAL_OK) b->address = 0x4B;
  else if (HAL_I2C_IsDeviceReady(hi2c, 0x4A << 1, 3, 50) == HAL_OK) b->address = 0x4A;
  else return BNO_NOT_FOUND;

  /* Software reset, so we always start from a clean state */
  const uint8_t reset = 1;
  bool sent = false;
  for (int i = 0; i < 5 && !sent; i++) {
    sent = sendPacket(b, CH_EXECUTABLE, &reset, 1);
    if (!sent) waitMs(30);
  }
  if (!sent) return BNO_NO_START;
  waitMs(300);
  memset(b->seq, 0, sizeof b->seq);
  if (!waitFor(b, CH_EXECUTABLE, 1, 1000)) return BNO_NO_START;   /* "reset complete" */

  const uint8_t ask[2] = {CMD_PRODUCT_ID, 0};
  if (!sendPacket(b, CH_CONTROL, ask, 2) ||
      !waitFor(b, CH_CONTROL, RSP_PRODUCT_ID, 500)) return BNO_NO_START;
  b->fwMajor = rx[6];
  b->fwMinor = rx[7];
  b->partNumber = rx[8] | (rx[9] << 8) | ((uint32_t)rx[10] << 16) | ((uint32_t)rx[11] << 24);

  if (!enableReport(b, REP_GYRO_UNCAL, interval_us) ||
      !enableReport(b, REP_GAME_ROTATION, interval_us)) return BNO_CONFIG_FAILED;
  return BNO_OK;
}

/* ---------- reading ---------------------------------------------------- */

static void updateAngles(BNO08X *b)
{
  float w = b->qw, x = b->qx, y = b->qy, z = b->qz;
  float s = 2.0f * (w * y - z * x);
  if (s > 1.0f) s = 1.0f;
  if (s < -1.0f) s = -1.0f;
  b->roll  = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD_TO_DEG;
  b->pitch = asinf(s) * RAD_TO_DEG;
  b->yaw   = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD_TO_DEG;
}

uint32_t BNO08X_Poll(BNO08X *b)
{
  uint32_t news = 0;
  uint16_t len = readPacket(b);
  if (len <= 4) return 0;

  if (rx[2] == CH_EXECUTABLE && rx[4] == 1) return BNO_WAS_RESET;
  if (rx[2] != CH_REPORTS) return 0;

  /* One packet can hold several reports, so walk through all of them. */
  float gx = 0, gy = 0, gz = 0;
  int   nGyro = 0;
  uint16_t i = 4;
  while (i < len) {
    const uint8_t *r = &rx[i];
    uint16_t size;
    switch (r[0]) {
      case REP_TIME_BASE:
      case REP_TIME_REBASE:   size = 5;  break;
      case REP_GYRO_UNCAL:    size = 16; break;
      case REP_GAME_ROTATION: size = 12; break;
      default:                size = 0;  break;     /* unknown: stop here */
    }
    if (size == 0 || i + size > len) break;

    if (r[0] == REP_GYRO_UNCAL) {                   /* rad/s, 9 fraction bits */
      const float k = RAD_TO_DEG / 512.0f;
      gx += rd16(&r[4]) * k;
      gy += rd16(&r[6]) * k;
      gz += rd16(&r[8]) * k;
      b->biasZ = rd16(&r[14]) * k;
      nGyro++;
    } else if (r[0] == REP_GAME_ROTATION) {         /* 14 fraction bits */
      const float k = 1.0f / 16384.0f;
      b->qx = rd16(&r[4]) * k;
      b->qy = rd16(&r[6]) * k;
      b->qz = rd16(&r[8]) * k;
      b->qw = rd16(&r[10]) * k;
      updateAngles(b);
      news |= BNO_NEW_HEADING;
    }
    i += size;
  }
  if (nGyro > 0) {
    b->gx = gx / nGyro;
    b->gy = gy / nGyro;
    b->gz = gz / nGyro;
    news |= BNO_NEW_GYRO;
  }
  return news;
}
