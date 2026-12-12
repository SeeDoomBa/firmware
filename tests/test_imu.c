// test_imu: checks the LSM6DS3TR-C driver over USB serial.
//
// "fusion_stub" is laid out exactly like the future fusion task: block on
// imu_read_sample(), use dt_s, do the work. Replace its body with Mahony/EKF.

#include "FreeRTOS.h"
#include "imu.h"
#include "pico/stdlib.h"
#include "task.h"
#include <math.h>
#include <stdio.h>

typedef struct {
  uint32_t n;
  uint32_t n_dt; // samples with dt_s > 0
  uint32_t seq_gaps;
  float dt_min, dt_max, dt_sum;
  float gyro_sum[3];
} stub_stats_t;

static volatile stub_stats_t
    s_stats; // written by fusion_stub only, read for printing

static void fusion_stub(void *arg) {
  (void)arg;
  imu_sample_t s;
  uint32_t last_seq = 0;
  bool first = true;

  for (;;) {
    if (!imu_read_sample(&s, portMAX_DELAY))
      continue;

    if (!first && s.seq != last_seq + 1)
      s_stats.seq_gaps += s.seq - last_seq - 1;
    first = false;
    last_seq = s.seq;

    if (s.dt_s > 0.0f) { // dt_s == 0: first sample / after re-init
      if (s.dt_s < s_stats.dt_min)
        s_stats.dt_min = s.dt_s;
      if (s.dt_s > s_stats.dt_max)
        s_stats.dt_max = s.dt_s;
      s_stats.dt_sum += s.dt_s;
      s_stats.n_dt++;
      // ---- fusion would go here, e.g. mahony_update(&s.gyro_rads,
      // &s.accel_mps2, s.dt_s)
    }
    for (int i = 0; i < 3; i++)
      s_stats.gyro_sum[i] += s.gyro_rads[i];
    s_stats.n++;
  }
}

static void reset_stats(void) {
  taskENTER_CRITICAL();
  s_stats.n = 0;
  s_stats.n_dt = 0;
  s_stats.seq_gaps = 0;
  s_stats.dt_min = 1e9f;
  s_stats.dt_max = 0.0f;
  s_stats.dt_sum = 0.0f;
  for (int i = 0; i < 3; i++)
    s_stats.gyro_sum[i] = 0.0f;
  taskEXIT_CRITICAL();
}

static void print_task(void *arg) {
  (void)arg;
  reset_stats();
  vTaskDelay(pdMS_TO_TICKS(2000)); // time to open the serial monitor
  printf("\ntest_imu: LSM6DS3TR-C (FIFO, poll %d ms), SDA GP%d SCL GP%d, ODR "
         "code %d, ±%d g, ±%d dps\n",
         IMU_POLL_MS, IMU_SDA_PIN, IMU_SCL_PIN, IMU_ODR_CODE, IMU_ACCEL_FS_G,
         IMU_GYRO_FS_DPS);

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));

    imu_status_t st;
    imu_get_status(&st);
    if (!st.present) {
      printf("IMU not found at 0x6A/0x6B (WHO_AM_I != 0x6A). reinits=%lu\n",
             (unsigned long)st.reinits);
      continue;
    }

    imu_sample_t s;
    if (!imu_get_latest(&s, 0)) {
      printf("no samples yet\n");
      continue;
    }

    taskENTER_CRITICAL();
    stub_stats_t c = *(stub_stats_t *)&s_stats;
    taskEXIT_CRITICAL();
    reset_stats();

    float amag = sqrtf(s.accel_mps2[0] * s.accel_mps2[0] +
                       s.accel_mps2[1] * s.accel_mps2[1] +
                       s.accel_mps2[2] * s.accel_mps2[2]);
    float rate = (float)c.n; // per 1 s window
    float dt_avg = c.n_dt ? c.dt_sum / c.n_dt : 0.0f;

    printf("acc % 6.2f % 6.2f % 6.2f |a|=%5.2f m/s2  gyr % 7.3f % 7.3f % 7.3f "
           "rad/s  T=%4.1fC\n",
           s.accel_mps2[0], s.accel_mps2[1], s.accel_mps2[2], amag,
           s.gyro_rads[0], s.gyro_rads[1], s.gyro_rads[2], s.temp_c);
    printf("  stream %.0f Hz  dt avg %.3f min %.3f max %.3f ms  gaps %lu  "
           "gyro mean % .4f % .4f % .4f\n",
           rate, dt_avg * 1e3f, (c.dt_min < 1e8f ? c.dt_min : 0.0f) * 1e3f,
           c.dt_max * 1e3f, (unsigned long)c.seq_gaps,
           c.n ? c.gyro_sum[0] / c.n : 0.0f, c.n ? c.gyro_sum[1] / c.n : 0.0f,
           c.n ? c.gyro_sum[2] / c.n : 0.0f);
    printf("  addr 0x%02X  odr %.2f Hz  samples %lu  drops %lu  i2c_err %lu  "
           "lock_to %lu  fifo_overruns %lu  reinits %lu\n",
           st.i2c_addr, st.odr_hz, (unsigned long)st.samples,
           (unsigned long)st.queue_drops, (unsigned long)st.i2c_errors,
           (unsigned long)st.lock_timeouts, (unsigned long)st.fifo_overruns,
           (unsigned long)st.reinits);
  }
}

int main(void) {
  stdio_init_all();

  imu_start(tskIDLE_PRIORITY + 5); // P5 per task plan
  xTaskCreate(fusion_stub, "fusion", 1024, NULL, tskIDLE_PRIORITY + 4,
              NULL); // P4
  xTaskCreate(print_task, "print", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);

  vTaskStartScheduler();
  for (;;) {
  }
}