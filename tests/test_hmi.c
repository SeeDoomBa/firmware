// test_hmi: Wi-Fi HMI on the Pico with live IMU / GPS / fusion data. No motors.
//
// 1. Flash, open the USB serial monitor. Keep the board still for the first 2 s
//    (gyro calibration).
// 2. Join Wi-Fi "Seedoomba" (password "seedoomba1"), open http://192.168.4.1/
// 3. Go to the IMU / Nav tab, press Heading = N, move the board around.
// The serial monitor prints a checklist (PASS lines) and a status line every 2
// s.

#include "FreeRTOS.h"
#include "fusion.h"
#include "gps.h"
#include "hmi_server.h"
#include "hmi_ws.h"
#include "hmi_ws_checks.h"
#include "imu.h"
#include "pico/stdlib.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#define CORE0 ((UBaseType_t)1u << 0)
#define CORE1 ((UBaseType_t)1u << 1)

static volatile unsigned s_mission_cmds;

// Commands the HMI sends that hmi_server doesn't handle itself (go, mode, ...).
void hmi_mission_command(const char *cmd, const char *json, size_t len) {
  (void)json;
  (void)len;
  s_mission_cmds++;
  printf("  rx  command '%s' (would go to the mission)\n", cmd);
}

static int check_core(const char *task, UBaseType_t want) {
#if defined(configUSE_CORE_AFFINITY) && configUSE_CORE_AFFINITY &&             \
    (configNUMBER_OF_CORES > 1)
  // xTaskGetHandle() asserts (halts the Pico) on names >=
  // configMAX_TASK_NAME_LEN
  if (strlen(task) >= configMAX_TASK_NAME_LEN) {
    printf("  ??   task name '%s' too long to look up\n", task);
    return 0;
  }
  TaskHandle_t t = xTaskGetHandle(task);
  if (!t) {
    printf("  ??   task '%s' not found\n", task);
    return 0;
  }
  UBaseType_t m = vTaskCoreAffinityGet(t);
  printf("  %s task %-14s on %s (mask %lu)\n", m == want ? "ok  " : "FAIL",
         task, want == CORE0 ? "core 0" : "core 1", (unsigned long)m);
  return m == want ? 0 : 1;
#else
  (void)task;
  (void)want;
  printf("  ??   core affinity off in FreeRTOSConfig.h\n");
  return 1;
#endif
}

static void pass(bool *done, bool cond, const char *what) {
  if (!*done && cond) {
    *done = true;
    printf("PASS  %s\n", what);
  }
}

static void report_task(void *arg) {
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(2500)); // time to open the serial monitor
  printf("\n=== test_hmi ===\nProtocol checks on the MCU:\n");
  int f = hmi_ws_checks();
  printf("%s  protocol checks (%d failures)\n", f ? "FAIL" : "PASS", f);

  bool wifi = false, cores = false, page = false, ws = false, rate = false,
       cmd = false, fus = false;
  unsigned long last_frames = 0;
  imu_status_t i0;
  imu_get_status(&i0);
  uint32_t last_gaps = 0;
  uint32_t tick = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    tick++;
    hmi_status_t s;
    hmi_get_status(&s);
    fusion_state_t fs;
    bool have_f = fusion_get_latest(&fs, 0);

    pass(&wifi, s.wifi_up,
         "Wi-Fi AP up: join 'Seedoomba', open http://192.168.4.1/");
    if (s.wifi_up && !cores) { // tcpip_thread exists only after Wi-Fi init
      cores = true;
      printf("Task cores:\n");
      int cf = check_core("hmi", CORE0) + check_core("tcpip_thread", CORE0) +
               check_core("async_context_t",
                          CORE0) + // "async_context_task" cut to 15 chars
               check_core("fusion", CORE1) +
               check_core("imu", CORE1);
      printf("%s  task pinning\n", cf ? "FAIL" : "PASS");
    }
    pass(&fus, have_f && fs.status >= 1, "fusion running (gyro calibrated)");
    pass(&page, s.pages_served > 0, "HMI page served to a browser");
    static int last_sta = -1;
    if (s.wifi_stations != last_sta) {
      printf("      %d device(s) joined the Wi-Fi\n", s.wifi_stations);
      last_sta = s.wifi_stations;
    }
    pass(&ws, s.ws_clients > 0, "browser connected over WebSocket");
    unsigned long per_client = s.ws_clients ? (s.frames_sent - last_frames) /
                                                  (unsigned long)s.ws_clients
                                            : 0;
    last_frames = s.frames_sent;
    pass(&rate, s.ws_clients > 0 && per_client >= 17, "IMU frames at ~20 Hz");
    pass(&cmd, s.cmds_rx > 0,
         "command received from the browser (press any button)");

    if (tick % 2 == 0) {
      printf("wifi %d  joined %d  pages %lu  ws %d  frames %lu/s/client  "
             "dropped %lu  cmds %lu  | "
             "fusion %d  yaw %6.1f  roll %5.1f  pitch %5.1f  | heap free %u",
             s.wifi_up, s.wifi_stations, s.pages_served, s.ws_clients,
             per_client, s.frames_dropped, s.cmds_rx,
             have_f ? (int)fs.status : -1,
             have_f ? (double)(fs.yaw_rad * 57.29578f) : 0.0,
             have_f ? (double)(fs.roll_rad * 57.29578f) : 0.0,
             have_f ? (double)(fs.pitch_rad * 57.29578f) : 0.0,
             (unsigned)xPortGetFreeHeapSize());
#if INCLUDE_uxTaskGetStackHighWaterMark
      TaskHandle_t h = xTaskGetHandle("hmi");
      if (h)
        printf("  hmi stack left %lu words",
               (unsigned long)uxTaskGetStackHighWaterMark(h));
#endif
      printf("\n");
      // Where do IMU samples get lost? (counts since the previous line)
      imu_status_t i1;
      imu_get_status(&i1);
      uint32_t gaps = have_f ? fs.imu_seq_gaps : 0;
      printf("  imu: %.1f Hz  gaps +%lu | queue_drops +%lu (fusion too slow)  "
             "fifo_overruns +%lu "
             "(imu task too slow)  i2c_err +%lu  lock_to +%lu  reinits +%lu\n",
             (double)i1.odr_hz, (unsigned long)(gaps - last_gaps),
             (unsigned long)(i1.queue_drops - i0.queue_drops),
             (unsigned long)(i1.fifo_overruns - i0.fifo_overruns),
             (unsigned long)(i1.i2c_errors - i0.i2c_errors),
             (unsigned long)(i1.lock_timeouts - i0.lock_timeouts),
             (unsigned long)(i1.reinits - i0.reinits));
      i0 = i1;
      last_gaps = gaps;
    }
    if (wifi && cores && page && ws && rate && cmd && fus && tick % 30 == 0)
      printf("ALL PASS (still streaming)\n");
  }
}

int main(void) {
  stdio_init_all();
  imu_start(tskIDLE_PRIORITY + 5); // core 1
  gps_start();                     // core 1
  fusion_start(tskIDLE_PRIORITY +
               4); // core 1, no odometry here (as in test_fusion)
  hmi_start(tskIDLE_PRIORITY + 1); // core 0: Wi-Fi + web page + WebSocket
#if defined(configUSE_CORE_AFFINITY) && configUSE_CORE_AFFINITY &&             \
    (configNUMBER_OF_CORES > 1)
  xTaskCreateAffinitySet(report_task, "report", 2048, NULL,
                         tskIDLE_PRIORITY + 1, CORE0, NULL);
#else
  xTaskCreate(report_task, "report", 2048, NULL, tskIDLE_PRIORITY + 1, NULL);
#endif
  vTaskStartScheduler();
  for (;;) {
  }
}