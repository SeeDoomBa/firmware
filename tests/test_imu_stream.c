// imu_stream: every IMU sample as a CSV line over USB serial, for MATLAB.
//
// Commands (single characters, no Enter needed):
//   s = start streaming   x = stop streaming   ? = print info line
//
// Line format (raw counts, sensor frame):
//   seq,gx,gy,gz,ax,ay,az,temp_c,dt_us
// Lines starting with '#' are comments; MATLAB skips them.
//
// Uses imu_read_sample(), so it must NOT be linked with the fusion task.

#include "FreeRTOS.h"
#include "imu.h"
#include "pico/stdlib.h"
#include "task.h"
#include <stdio.h>

static volatile bool s_streaming;

static void print_info(void) {
  imu_status_t st;
  imu_get_status(&st);
  printf("# imu_stream accel_fs_g=%d gyro_fs_dps=%d odr_hz=%.2f present=%d "
         "samples=%lu drops=%lu i2c_err=%lu fifo_overruns=%lu\n",
         IMU_ACCEL_FS_G, IMU_GYRO_FS_DPS, st.odr_hz, st.present,
         (unsigned long)st.samples, (unsigned long)st.queue_drops,
         (unsigned long)st.i2c_errors, (unsigned long)st.fifo_overruns);
}

// The only consumer of the IMU stream. Drains it even when not streaming,
// so the queue is empty and the first line after 's' is current.
static void stream_task(void *arg) {
  (void)arg;
  imu_sample_t s;
  for (;;) {
    if (!imu_read_sample(&s, portMAX_DELAY))
      continue;
    if (!s_streaming)
      continue;
    printf("%lu,%d,%d,%d,%d,%d,%d,%.2f,%lu\n", (unsigned long)s.seq,
           s.gyro_raw[0], s.gyro_raw[1], s.gyro_raw[2], s.accel_raw[0],
           s.accel_raw[1], s.accel_raw[2], s.temp_c,
           (unsigned long)(s.dt_s * 1e6f + 0.5f));
  }
}

static void command_task(void *arg) {
  (void)arg;
  for (;;) {
    int c = getchar_timeout_us(0);
    if (c == 's') {
      print_info();
      s_streaming = true;
    } else if (c == 'x') {
      s_streaming = false;
      vTaskDelay(pdMS_TO_TICKS(20)); // let the last data line finish
      printf("# stopped\n");
    } else if (c == '?') {
      print_info();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

int main(void) {
  stdio_init_all();

  imu_start(tskIDLE_PRIORITY + 5);
  xTaskCreate(stream_task, "stream", 1024, NULL, tskIDLE_PRIORITY + 3, NULL);
  xTaskCreate(command_task, "cmd", 512, NULL, tskIDLE_PRIORITY + 2, NULL);

  vTaskStartScheduler();
  for (;;) {
  }
}