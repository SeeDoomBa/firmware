#pragma once
// LSM6DS3TR-C (Adafruit 4503) driver: raw accel/gyro samples, no fusion.
//
// No interrupt wire needed. The chip stores every sample in its on-chip FIFO
// at the exact ODR; the "imu" task empties the FIFO every IMU_POLL_MS over
// I2C and publishes each sample as an imu_sample_t.

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

// ---- Wiring (override from CMake with target_compile_definitions) ----------
#ifndef IMU_I2C
#define IMU_I2C i2c0
#endif
#ifndef IMU_SDA_PIN
#define IMU_SDA_PIN 4 // TODO: confirm against the schematic
#endif
#ifndef IMU_SCL_PIN
#define IMU_SCL_PIN 5 // TODO: confirm against the schematic
#endif
// Bus speed and pull-ups are set by the shared I2C0 module (i2c_bus.h,
// I2C_BUS0_BAUD_HZ, 400 kHz = LSM6DS3TR-C max). Pins must match it.

// ---- Sensor settings -------------------------------------------------------
// ODR code for CTRL1_XL / CTRL2_G / FIFO_CTRL5:
//   4 = 104 Hz, 5 = 208 Hz, 6 = 416 Hz, 7 = 833 Hz
#ifndef IMU_ODR_CODE
#define IMU_ODR_CODE 6 // 416 Hz
#endif
#ifndef IMU_ACCEL_FS_G
#define IMU_ACCEL_FS_G 4 // 2, 4, 8 or 16
#endif
#ifndef IMU_GYRO_FS_DPS
#define IMU_GYRO_FS_DPS 500 // 125, 250, 500, 1000 or 2000
#endif

// How often the task empties the FIFO. Shorter = lower latency, more I2C
// transactions. The FIFO holds ~800 ms at 416 Hz, so this is not critical.
#ifndef IMU_POLL_MS
#define IMU_POLL_MS 5
#endif

#ifndef IMU_QUEUE_LEN
#define IMU_QUEUE_LEN                                                          \
  32 // every-sample stream for the fusion task (~77 ms at 416 Hz)
#endif
#ifndef IMU_CORE_MASK
#define IMU_CORE_MASK (1u << 1) // core 1, used only if configUSE_CORE_AFFINITY
#endif
#ifndef IMU_STACK_WORDS
#define IMU_STACK_WORDS 1024
#endif

typedef struct {
  float accel_mps2[3]; // sensor frame, m/s^2
  float gyro_rads[3];  // sensor frame, rad/s
  int16_t accel_raw[3];
  int16_t gyro_raw[3];
  float temp_c;          // read once per poll, shared by that batch
  uint64_t timestamp_us; // estimated sampling time (time_us_64 clock),
                         // for lining up with GPS etc.; jitters by ~1 sample
  float dt_s;            // sample period measured against the Pico clock.
                         // Smooth, use this for integration.
                         // 0 on the first sample and after a FIFO overrun
                         // (skip integration then)
  uint32_t seq;          // +1 per sample delivered
} imu_sample_t;

typedef struct {
  bool present;         // WHO_AM_I matched and configured
  uint8_t i2c_addr;     // 0x6A or 0x6B (whichever answered)
  uint32_t samples;     // total samples read
  uint32_t queue_drops; // stream queue full (nobody reading fast enough)
  uint32_t i2c_errors;
  uint32_t fifo_overruns; // FIFO filled up before it was read: samples lost
  uint32_t reinits;
  uint32_t lock_timeouts; // shared I2C0 bus busy > I2C_LOCK_TIMEOUT_MS
  float odr_hz;           // measured sample rate
} imu_status_t;

// Sets up the shared I2C0 bus (i2c_bus0_init), creates the queues and the
// "imu" task. Call before vTaskStartScheduler().
void imu_start(UBaseType_t priority);

// Latest sample (non-destructive, any number of readers).
bool imu_get_latest(imu_sample_t *out, TickType_t wait);

// Next sample from the every-sample stream (destructive, ONE consumer:
// the future fusion task). If nobody calls this the queue just fills
// and queue_drops counts up, which is harmless.
bool imu_read_sample(imu_sample_t *out, TickType_t wait);

void imu_get_status(imu_status_t *out);