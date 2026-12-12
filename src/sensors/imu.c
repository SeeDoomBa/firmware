#include "imu.h"

#include "hardware/i2c.h"
#include "i2c_bus.h"
#include "pico/stdlib.h"
#include "queue.h"

// ---- LSM6DS3TR-C registers --------------------------------------------------
#define REG_FIFO_CTRL3 0x08 // decimation per data set
#define REG_FIFO_CTRL5 0x0A // FIFO ODR + mode
#define REG_WHO_AM_I 0x0F
#define REG_CTRL1_XL 0x10
#define REG_CTRL2_G 0x11
#define REG_CTRL3_C 0x12 // bit6 BDU, bit2 IF_INC, bit0 SW_RESET
#define REG_OUT_TEMP_L 0x20
#define REG_FIFO_STATUS1 0x3A  // 0x3A..0x3D: unread words, flags, pattern
#define REG_FIFO_DATA_OUT 0x3E // burst reads roll 0x3F back to 0x3E

#define WHO_AM_I_TRC 0x6A // LSM6DS3TR-C (plain LSM6DS3 would be 0x69)

#define FIFO_MODE_BYPASS 0x0
#define FIFO_MODE_CONTINUOUS 0x6
#define FIFO_STATUS2_OVER_RUN 0x40

#define WORDS_PER_SAMPLE 6      // Gx Gy Gz XLx XLy XLz (gyro first)
#define MAX_SAMPLES_PER_READ 16 // 192 bytes per I2C burst

#define G0 9.80665f
#define DEG2RAD 0.017453292519943295f

#define I2C_TIMEOUT_US 2000
#define MAX_CONSEC_ERRORS 10

// I2C0 is shared with the ADS1115 (motor current sense): every transaction
// holds the bus lock (i2c_bus.h). Wait at most this long for the other user.
#define I2C_LOCK_TIMEOUT_MS 10

// The shared-bus module only knows I2C0 on GP4/GP5.
#if IMU_SDA_PIN != I2C_BUS0_SDA_PIN || IMU_SCL_PIN != I2C_BUS0_SCL_PIN
#error "IMU pins must match the shared I2C0 bus pins in i2c_bus.h"
#endif

// ---- Full-scale / rate tables
// ------------------------------------------------
#if IMU_ACCEL_FS_G == 2
#define XL_FS_BITS 0x0
#define XL_MG_LSB 0.061f
#elif IMU_ACCEL_FS_G == 4
#define XL_FS_BITS 0x2
#define XL_MG_LSB 0.122f
#elif IMU_ACCEL_FS_G == 8
#define XL_FS_BITS 0x3
#define XL_MG_LSB 0.244f
#elif IMU_ACCEL_FS_G == 16
#define XL_FS_BITS 0x1
#define XL_MG_LSB 0.488f
#else
#error "IMU_ACCEL_FS_G must be 2, 4, 8 or 16"
#endif

#if IMU_GYRO_FS_DPS == 125
#define G_FS_BITS 0x1 // FS_125 bit (bit1), FS_G = 00
#define G_MDPS_LSB 4.375f
#elif IMU_GYRO_FS_DPS == 250
#define G_FS_BITS 0x0
#define G_MDPS_LSB 8.75f
#elif IMU_GYRO_FS_DPS == 500
#define G_FS_BITS 0x4
#define G_MDPS_LSB 17.5f
#elif IMU_GYRO_FS_DPS == 1000
#define G_FS_BITS 0x8
#define G_MDPS_LSB 35.0f
#elif IMU_GYRO_FS_DPS == 2000
#define G_FS_BITS 0xC
#define G_MDPS_LSB 70.0f
#else
#error "IMU_GYRO_FS_DPS must be 125, 250, 500, 1000 or 2000"
#endif

#if IMU_ODR_CODE == 4
#define ODR_NOMINAL_HZ 104.0f
#elif IMU_ODR_CODE == 5
#define ODR_NOMINAL_HZ 208.0f
#elif IMU_ODR_CODE == 6
#define ODR_NOMINAL_HZ 416.0f
#elif IMU_ODR_CODE == 7
#define ODR_NOMINAL_HZ 833.0f
#else
#error "IMU_ODR_CODE must be 4..7"
#endif

#define CTRL1_XL_VAL ((IMU_ODR_CODE << 4) | (XL_FS_BITS << 2))
#define CTRL2_G_VAL ((IMU_ODR_CODE << 4) | G_FS_BITS)
#define FIFO_CTRL3_VAL 0x09 // gyro and accel into FIFO, no decimation
#define FIFO_CTRL5_VAL(mode) ((IMU_ODR_CODE << 3) | (mode))

static const float k_accel_scale = XL_MG_LSB * 1e-3f * G0;      // LSB -> m/s^2
static const float k_gyro_scale = G_MDPS_LSB * 1e-3f * DEG2RAD; // LSB -> rad/s

// ---- State
// --------------------------------------------------------------------
static QueueHandle_t s_latest; // length 1, overwritten
static QueueHandle_t s_stream; // every sample, one consumer
static imu_status_t s_status;
static uint8_t s_addr;

// ---- I2C helpers (one locked transaction each)
// --------------------------------------------------------------
static bool bus_lock(void) {
  if (i2c_bus0_lock(pdMS_TO_TICKS(I2C_LOCK_TIMEOUT_MS)))
    return true;
  taskENTER_CRITICAL();
  s_status.lock_timeouts++;
  taskEXIT_CRITICAL();
  return false;
}

static bool reg_write(uint8_t reg, uint8_t val) {
  uint8_t buf[2] = {reg, val};
  if (!bus_lock())
    return false;
  bool ok =
      i2c_write_timeout_us(IMU_I2C, s_addr, buf, 2, false, I2C_TIMEOUT_US) == 2;
  i2c_bus0_unlock();
  return ok;
}

// Register pointer write + read as ONE locked transaction (repeated start),
// so the ADS1115 can never get in between.
static bool reg_read(uint8_t reg, uint8_t *dst, size_t len) {
  if (!bus_lock())
    return false;
  bool ok =
      i2c_write_timeout_us(IMU_I2C, s_addr, &reg, 1, true, I2C_TIMEOUT_US) ==
          1 &&
      i2c_read_timeout_us(IMU_I2C, s_addr, dst, len, false,
                          I2C_TIMEOUT_US + (uint32_t)len * 30) == (int)len;
  i2c_bus0_unlock();
  return ok;
}

// Empty the FIFO and restart it (bypass mode clears it).
static bool fifo_restart(void) {
  return reg_write(REG_FIFO_CTRL5, FIFO_MODE_BYPASS) &&
         reg_write(REG_FIFO_CTRL5, FIFO_CTRL5_VAL(FIFO_MODE_CONTINUOUS));
}

// ---- Bring-up
// -------------------------------------------------------------------
static bool imu_probe_and_config(void) {
  static const uint8_t addrs[2] = {0x6A, 0x6B};
  uint8_t who = 0;
  bool found = false;
  for (int i = 0; i < 2 && !found; i++) {
    s_addr = addrs[i];
    found = reg_read(REG_WHO_AM_I, &who, 1) && who == WHO_AM_I_TRC;
  }
  if (!found)
    return false;

  if (!reg_write(REG_CTRL3_C, 0x01))
    return false; // SW_RESET
  vTaskDelay(pdMS_TO_TICKS(20));

  bool ok = true;
  ok &= reg_write(REG_CTRL3_C, 0x44); // BDU + IF_INC
  ok &= reg_write(REG_FIFO_CTRL3, FIFO_CTRL3_VAL);
  ok &= reg_write(REG_CTRL1_XL, CTRL1_XL_VAL);
  ok &= reg_write(REG_CTRL2_G, CTRL2_G_VAL);
  if (!ok)
    return false;

  // Let the gyro start up and the filters settle, then start the FIFO
  // clean so the first stored samples are good ones.
  vTaskDelay(pdMS_TO_TICKS(100));
  if (!fifo_restart())
    return false;

  uint8_t chk = 0;
  if (!reg_read(REG_CTRL2_G, &chk, 1) || chk != CTRL2_G_VAL)
    return false;
  return true;
}

// ---- Sample-period estimate -------------------------------------------------
// The chip's ODR comes from its own oscillator and can be off by a percent or
// so. Count samples against the Pico clock over windows of >= 2 s and smooth.
typedef struct {
  float period_s;
  uint64_t win_start_us;
  uint32_t win_samples;
} rate_est_t;

static void rate_reset(rate_est_t *r, uint64_t now) {
  r->win_start_us = now;
  r->win_samples = 0;
}

static void rate_update(rate_est_t *r, uint64_t now, uint32_t new_samples) {
  r->win_samples += new_samples;
  uint64_t span = now - r->win_start_us;
  if (span < 2000000 || r->win_samples == 0)
    return;

  float meas = (float)span * 1e-6f / (float)r->win_samples;
  float nom = 1.0f / ODR_NOMINAL_HZ;
  if (meas > 0.90f * nom &&
      meas < 1.10f * nom) // ignore nonsense (measured ~431 Hz on one board)
    r->period_s += 0.2f * (meas - r->period_s);
  rate_reset(r, now);
}

// ---- Task
// -----------------------------------------------------------------------
static void imu_task(void *arg) {
  (void)arg;

  rate_est_t rate = {.period_s = 1.0f / ODR_NOMINAL_HZ};
  uint32_t seq = 0;
  bool have_prev = false;
  int consec_err = 0;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    // (Re)connect
    while (!s_status.present) {
      if (imu_probe_and_config()) {
        taskENTER_CRITICAL();
        s_status.present = true;
        s_status.i2c_addr = s_addr;
        taskEXIT_CRITICAL();
        have_prev = false;
        consec_err = 0;
        rate_reset(&rate, time_us_64());
        last_wake = xTaskGetTickCount();
      } else {
        vTaskDelay(pdMS_TO_TICKS(500));
      }
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_POLL_MS));

    // FIFO status: unread word count, overrun flag, next word's position.
    uint8_t st[4];
    uint64_t t_read = time_us_64();
    if (!reg_read(REG_FIFO_STATUS1, st, sizeof st))
      goto i2c_fail;

    uint32_t words = st[0] | ((uint32_t)(st[1] & 0x07) << 8);
    uint32_t pattern = st[2] | ((uint32_t)(st[3] & 0x03) << 8);

    if (st[1] & FIFO_STATUS2_OVER_RUN) {
      // Samples were overwritten: timing across the gap is unknown.
      taskENTER_CRITICAL();
      s_status.fifo_overruns++;
      taskEXIT_CRITICAL();
      if (!fifo_restart())
        goto i2c_fail;
      have_prev = false;
      rate_reset(&rate, time_us_64());
      continue;
    }

    // Re-align to the start of a sample (Gx) if we're mid-sample.
    if (pattern != 0 && words > 0) {
      uint32_t skip = WORDS_PER_SAMPLE - pattern;
      if (skip > words)
        skip = words;
      uint8_t junk[2 * WORDS_PER_SAMPLE];
      if (!reg_read(REG_FIFO_DATA_OUT, junk, 2 * skip))
        goto i2c_fail;
      words -= skip;
    }

    uint32_t n = words / WORDS_PER_SAMPLE;
    if (n == 0) {
      consec_err = 0;
      continue;
    }

    uint8_t tb[2];
    float temp_c = 0.0f;
    if (reg_read(REG_OUT_TEMP_L, tb, 2))
      temp_c = 25.0f + (int16_t)(tb[0] | (tb[1] << 8)) / 256.0f; // 256 LSB/°C

    rate_update(&rate, t_read, n);
    const float T = rate.period_s;
    const uint32_t T_us = (uint32_t)(T * 1e6f);

    // Newest sample was taken on average half a period before t_read.
    uint64_t t_newest = t_read - T_us / 2;

    uint32_t done = 0;
    while (done < n) {
      uint32_t chunk = n - done;
      if (chunk > MAX_SAMPLES_PER_READ)
        chunk = MAX_SAMPLES_PER_READ;

      uint8_t b[MAX_SAMPLES_PER_READ * WORDS_PER_SAMPLE * 2];
      if (!reg_read(REG_FIFO_DATA_OUT, b, chunk * WORDS_PER_SAMPLE * 2))
        goto i2c_fail;

      for (uint32_t k = 0; k < chunk; k++) {
        const uint8_t *p = &b[k * WORDS_PER_SAMPLE * 2];
        imu_sample_t s;
        for (int i = 0; i < 3; i++) {
          s.gyro_raw[i] = (int16_t)(p[2 * i] | (p[2 * i + 1] << 8));
          s.accel_raw[i] = (int16_t)(p[6 + 2 * i] | (p[7 + 2 * i] << 8));
          s.gyro_rads[i] = s.gyro_raw[i] * k_gyro_scale;
          s.accel_mps2[i] = s.accel_raw[i] * k_accel_scale;
        }
        uint32_t idx = done + k; // 0 = oldest in this batch
        s.temp_c = temp_c;
        s.timestamp_us = t_newest - (uint64_t)(n - 1 - idx) * T_us;
        s.dt_s = have_prev ? T : 0.0f;
        s.seq = seq++;
        have_prev = true;

        xQueueOverwrite(s_latest, &s);
        bool dropped = xQueueSend(s_stream, &s, 0) != pdTRUE;

        taskENTER_CRITICAL();
        s_status.samples++;
        if (dropped)
          s_status.queue_drops++;
        taskEXIT_CRITICAL();
      }
      done += chunk;
    }

    taskENTER_CRITICAL();
    s_status.odr_hz = 1.0f / T;
    taskEXIT_CRITICAL();
    consec_err = 0;
    continue;

  i2c_fail:
    taskENTER_CRITICAL();
    s_status.i2c_errors++;
    taskEXIT_CRITICAL();
    have_prev = false; // a failed burst may have consumed part of the FIFO
    if (++consec_err >= MAX_CONSEC_ERRORS) {
      taskENTER_CRITICAL();
      s_status.present = false;
      s_status.reinits++;
      taskEXIT_CRITICAL();
      consec_err = 0;
    }
  }
}

// ---- Public API
// -----------------------------------------------------------------
void imu_start(UBaseType_t priority) {
  // Shared I2C0 setup (pins, 400 kHz, pull-ups, lock). Idempotent, so the
  // motor module may call it too; must run before the scheduler starts.
  i2c_bus0_init();

  s_latest = xQueueCreate(1, sizeof(imu_sample_t));
  s_stream = xQueueCreate(IMU_QUEUE_LEN, sizeof(imu_sample_t));
  configASSERT(s_latest && s_stream);

  BaseType_t ok;
#if defined(configUSE_CORE_AFFINITY) && configUSE_CORE_AFFINITY &&             \
    (configNUMBER_OF_CORES > 1)
  ok = xTaskCreateAffinitySet(imu_task, "imu", IMU_STACK_WORDS, NULL, priority,
                              IMU_CORE_MASK, NULL);
#else
  ok = xTaskCreate(imu_task, "imu", IMU_STACK_WORDS, NULL, priority, NULL);
#endif
  configASSERT(ok == pdPASS);
  (void)ok;
}

bool imu_get_latest(imu_sample_t *out, TickType_t wait) {
  return xQueuePeek(s_latest, out, wait) == pdTRUE;
}

bool imu_read_sample(imu_sample_t *out, TickType_t wait) {
  return xQueueReceive(s_stream, out, wait) == pdTRUE;
}

void imu_get_status(imu_status_t *out) {
  taskENTER_CRITICAL();
  *out = s_status;
  taskEXIT_CRITICAL();
}