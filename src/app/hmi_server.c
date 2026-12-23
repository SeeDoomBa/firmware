#include "hmi_server.h"

#include "lwip/tcpip.h"
#include "pico/cyw43_arch.h"
#include "pico/stdio_usb.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#include "dhcpserver.h"
#include "fusion.h"
#include "gps.h"
#include "hmi_log.h"
#include "hmi_ws.h"
#include "motor.h"

extern const unsigned char
    hmi_page[]; // generated from web/seedoomba_hmi.html (hmi_embed.cmake)
extern const unsigned int hmi_page_len;

#define RAD2DEG 57.29577951f

static hmi_srv_t s_srv;
static hmi_status_t s_status;
static TaskHandle_t s_task;

/* ----------------------------------------------------------------------
   fusion + GPS -> the 21 F-line fields. The ONLY place that touches
   fusion_state_t / gps_fix_t field names: if a name differs in your
   fusion.h / gps.h, fix it here.
   ---------------------------------------------------------------------- */
static bool read_imu(hmi_imu_t *m) {
  fusion_state_t f;
  if (!fusion_get_latest(&f, 0))
    return false;
  memset(m, 0, sizeof *m);
  m->t_ms = to_ms_since_boot(get_absolute_time());
  m->status = (int)f.status;
  m->cal = !f.calibrating ? 1
           : f.calibrated ? 2
                          : 0; // 0 first cal, 1 ok, 2 recal
  m->x = f.x_m;
  m->y = f.y_m;
  m->yaw = f.yaw_rad * RAD2DEG;
  m->roll = f.roll_rad * RAD2DEG;
  m->pitch = f.pitch_rad * RAD2DEG;
  m->gx = f.gyro_rads[0];
  m->gy = f.gyro_rads[1];
  m->gz = f.gyro_rads[2];
  m->ax = f.accel_mps2[0];
  m->ay = f.accel_mps2[1];
  m->az = f.accel_mps2[2];
  m->odom = f.odom_m;
  m->gaps = f.imu_seq_gaps;

  gps_fix_t g;
  if (gps_get_latest(&g)) {
    m->sats = g.num_sats;
    m->hdop = g.hdop;
    float e, n;
    if (g.valid && fusion_latlon_to_xy(&f, g.lat_deg, g.lon_deg, &e, &n)) {
      m->gps = 1;
      m->gps_e = e;
      m->gps_n = n;
    }
  }
  return true;
}

/* ----------------------------------------------------------------------
   commands from the HMI (run in this task, core 0)
   ---------------------------------------------------------------------- */
__attribute__((weak)) void hmi_mission_command(const char *cmd,
                                               const char *json, size_t len) {
  (void)json;
  (void)len;
  printf("hmi: command '%s' not handled yet\n", cmd);
}

/* Mission status frames; test_hmi has no mission, so nothing by default. */
__attribute__((weak)) size_t hmi_mission_status(int part, char *buf,
                                                size_t cap) {
  (void)part;
  (void)buf;
  (void)cap;
  return 0;
}

static void on_cmd(const char *json, size_t len, void *ctx) {
  (void)ctx;
  char cmd[24], key[4];
  if (!hmi_json_str(json, len, "cmd", cmd, sizeof cmd))
    return;
  if (strcmp(cmd, "imu") == 0 &&
      hmi_json_str(json, len, "key", key, sizeof key)) {
    switch (key[0]) { // same keys as test_fusion
    case 'r':
      fusion_request_calibration();
      printf("hmi: recalibrate gyro\n");
      break;
    case 'n':
      fusion_reset_nav();
      printf("hmi: navigation restarted\n");
      break;
    case 'N':
      fusion_set_heading(1.5707963f);
      printf("hmi: heading set to north\n");
      break;
    case 'E':
      fusion_set_heading(0.0f);
      printf("hmi: heading set to east\n");
      break;
    default:
      break;
    }
  } else if (strcmp(cmd, "abort") == 0) {
#if HMI_ABORT_STOPS_MOTORS
    motor_stop_all(); // soft stop; G_SAFE still needs the event
    printf("hmi: ABORT -> motor_stop_all()\n");
#endif
    hmi_mission_command(cmd, json, len);
  } else {
    hmi_mission_command(cmd, json, len);
  }
}

/* ---------------------------------------------------------------------- */
static void pin_to_hmi_core(const char *name) {
#if defined(configUSE_CORE_AFFINITY) && configUSE_CORE_AFFINITY &&             \
    (configNUMBER_OF_CORES > 1)
  if (strlen(name) >= configMAX_TASK_NAME_LEN)
    return; // xTaskGetHandle would assert
  TaskHandle_t t = xTaskGetHandle(name);
  if (t)
    vTaskCoreAffinitySet(t, HMI_CORE_MASK);
  else
    printf("hmi: task '%s' not found, not pinned\n", name);
#else
  (void)name;
#endif
}

// HMI_DEBUG: print a step, then give USB time to send it before the next one,
// so after a freeze the last line shows which call never returned.
#if HMI_DEBUG
#define STEP(...)                                                              \
  do {                                                                         \
    printf("hmi step: " __VA_ARGS__);                                          \
    printf("\n");                                                              \
    vTaskDelay(pdMS_TO_TICKS(50));                                             \
  } while (0)
#else
#define STEP(...)                                                              \
  do {                                                                         \
  } while (0)
#endif

static void hmi_task(void *arg) {
  (void)arg;
#if HMI_WAIT_USB_MS > 0
  for (uint32_t t = 0; t < HMI_WAIT_USB_MS && !stdio_usb_connected(); t += 100)
    vTaskDelay(pdMS_TO_TICKS(100));
  vTaskDelay(pdMS_TO_TICKS(3000)); // let the test print its banner first
#endif
  STEP("1 cyw43_arch_init");
  if (cyw43_arch_init() != 0) { // also starts lwIP's tcpip_thread
    printf("hmi: cyw43_arch_init failed, no Wi-Fi\n");
    for (;;)
      vTaskDelay(pdMS_TO_TICKS(1000)); // a task must never return
  }
  // The SDK pins its CYW43 worker ("async_context_task") to the core that
  // called cyw43_arch_init(), i.e. this one. lwIP's thread starts unpinned: pin
  // it too.
  STEP("2 pin tcpip_thread");
  pin_to_hmi_core(TCPIP_THREAD_NAME);

  STEP("3 enable AP (channel %d)", HMI_AP_CHANNEL);
  cyw43_wifi_ap_set_channel(&cyw43_state,
                            HMI_AP_CHANNEL); // must be before enable
  cyw43_arch_enable_ap_mode(HMI_AP_SSID, HMI_AP_PASSWORD,
                            CYW43_AUTH_WPA2_AES_PSK);
  // Driver default is PM2 power save (radio sleeps between beacons): slow page
  // loads and devices dropping off. The robot isn't battery-limited by the
  // radio.
#if HMI_WIFI_POWERSAVE_OFF
  STEP("4 power save off");
  cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
#endif
  static dhcp_server_t dhcp;
  ip_addr_t gw, mask;
  IP4_ADDR(ip_2_ip4(&gw), 192, 168, 4, 1); // = CYW43_DEFAULT_IP_AP_ADDRESS
  IP4_ADDR(ip_2_ip4(&mask), 255, 255, 255, 0);
  STEP("5 DHCP server");
  cyw43_arch_lwip_begin(); // raw lwIP API: hold the lwIP lock
  dhcp_server_init(&dhcp, &cyw43_state.netif[CYW43_ITF_AP], &gw, &mask);
  cyw43_arch_lwip_end();

  STEP("6 open port %d", HMI_PORT);
  while (
      !hmi_srv_open(&s_srv, HMI_PORT, hmi_page, hmi_page_len, on_cmd, NULL)) {
    printf("hmi: can't open port %d, retrying\n", HMI_PORT);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  taskENTER_CRITICAL();
  s_status.wifi_up = true;
  taskEXIT_CRITICAL();
  STEP("7 serving");
  printf("hmi: Wi-Fi '%s' up on channel %d, open http://192.168.4.1/\n",
         HMI_AP_SSID, HMI_AP_CHANNEL);

  const uint32_t period_ms = 1000u / HMI_IMU_HZ;
  uint32_t next = hmi_now_ms() + period_ms;
  static char json[512]; // = the largest frame hmi_srv_broadcast() sends
  int stas = 0, sta_div = 0, status_div = 0;
  for (;;) {
    uint32_t now = hmi_now_ms();
    int32_t wait = (int32_t)(next - now);
    hmi_srv_poll(&s_srv, wait > 0 ? (uint32_t)wait : 0);
    now = hmi_now_ms();
    if ((int32_t)(now - next) >= 0) {
      next += period_ms;
      if ((int32_t)(now - next) > (int32_t)period_ms)
        next = now + period_ms; // fell behind
      hmi_imu_t m;
      if (hmi_srv_ws_count(&s_srv) > 0 && read_imu(&m)) {
        size_t l = hmi_fmt_imu(json, sizeof json, &m);
        if (l)
          hmi_srv_broadcast(&s_srv, json, l);
      }
      // Mission status (charts, values, flags, errors, warnings). Only while
      // a browser is connected: the mission treats the calls as "HMI link
      // alive" and stops manual driving when they stop.
      if (++status_div >= HMI_IMU_HZ / HMI_STATUS_HZ) {
        status_div = 0;
        if (hmi_srv_ws_count(&s_srv) > 0) {
          for (int part = 0; part < 8; part++) {
            size_t l = hmi_mission_status(part, json, sizeof json);
            if (!l)
              break;
            hmi_srv_broadcast(&s_srv, json, l);
          }
        }
      }
      // printf output for the page's Serial tab. Text leaves the buffer only
      // once a frame went out; a full browser buffer keeps it for next time.
      if (hmi_srv_ws_count(&s_srv) > 0) {
        for (int k = 0; k < HMI_LOG_FRAMES_PER_TICK; k++) {
          size_t taken, l = hmi_log_frame(json, sizeof json, &taken);
          if (!l || hmi_srv_broadcast(&s_srv, json, l) == 0)
            break;
          hmi_log_commit(taken);
        }
      }
      // Joined devices, once a second. NEVER inside taskENTER_CRITICAL: this
      // takes a mutex and talks to the Wi-Fi chip (interrupts must be on).
      if (++sta_div >= HMI_IMU_HZ) {
        sta_div = 0;
        static uint8_t macs[6 * 8];
        int n = (int)(sizeof macs / 6); // in: buffer room, out: joined
        cyw43_wifi_ap_get_stas(&cyw43_state, &n, macs);
        stas = n;
      }
      taskENTER_CRITICAL(); // copy counters only
      s_status.wifi_stations = stas;
      s_status.ws_clients = hmi_srv_ws_count(&s_srv);
      s_status.frames_sent = s_srv.frames_sent;
      s_status.frames_dropped = s_srv.frames_dropped;
      s_status.cmds_rx = s_srv.cmds_rx;
      s_status.pages_served = s_srv.pages_served;
      taskEXIT_CRITICAL();
    }
  }
}

void hmi_start(UBaseType_t priority) {
  hmi_log_init(); // printf copies for the page start now (boot messages too)
  BaseType_t ok;
#if defined(configUSE_CORE_AFFINITY) && configUSE_CORE_AFFINITY &&             \
    (configNUMBER_OF_CORES > 1)
  ok = xTaskCreateAffinitySet(hmi_task, "hmi", HMI_STACK_WORDS, NULL, priority,
                              HMI_CORE_MASK, &s_task);
#else
  ok = xTaskCreate(hmi_task, "hmi", HMI_STACK_WORDS, NULL, priority, &s_task);
#endif
  configASSERT(ok == pdPASS);
  (void)ok;
}

void hmi_get_status(hmi_status_t *out) {
  taskENTER_CRITICAL();
  *out = s_status;
  taskEXIT_CRITICAL();
}
