// test_fusion: IMU + GPS fusion over USB serial, 2 lines per second.
// No motors here, so no odometry: position follows GPS. Set the heading with
// N or E (point the robot that way first), otherwise status stays NO_HEADING.
//
// Also sends a machine-readable "F," line 20 times a second for the browser
// viewer (imu_viewer.html). Serial monitors can ignore those lines.
//
// Keys: r = measure gyro bias again (keep still 2 s)
//       n = restart navigation (new origin, heading unknown)
//       N / E = "the robot points north / east now" (sets the heading)
//
// Checks
//   still on the desk:  yaw changes < ~0.5 deg per minute
//   turn 90 deg left:   yaw goes UP by ~90 (counter-clockwise is +)
//   lift the nose:      pitch goes NEGATIVE (right-hand rule about the left
//   axis) lift the left side: roll goes POSITIVE

#include "FreeRTOS.h"
#include "fusion.h"
#include "gps.h"
#include "imu.h"
#include "pico/stdlib.h"
#include "task.h"
#include <math.h>
#include <stdio.h>

#define RAD2DEG 57.29577951f

static const char *status_str(nav_status_t s) {
  switch (s) {
  case NAV_NO_IMU:
    return "NO_IMU  ";
  case NAV_ATTITUDE:
    return "ATTITUDE";
  case NAV_NO_HEADING:
    return "NO_HEAD ";
  case NAV_RUNNING:
    return "RUNNING ";
  }
  return "?";
}

// One line for the viewer:
// F,t_ms,status,cal,x,y,yaw,roll,pitch,gx,gy,gz,ax,ay,az,gps,gps_e,gps_n,sats,hdop,odom,gaps
//   cal: 0 first calibration, 1 ok, 2 recalibrating. Angles in degrees.
static void print_viewer_line(const fusion_state_t *f, bool have_gps,
                              const gps_fix_t *g) {
  float ge = 0.0f, gn = 0.0f;
  bool gps_pos = have_gps && g->valid &&
                 fusion_latlon_to_xy(f, g->lat_deg, g->lon_deg, &ge, &gn);
  int cal = f->calibrating ? (f->calibrated ? 2 : 0) : 1;
  printf("F,%lu,%d,%d,%.3f,%.3f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%"
         "d,%.2f,%.2f,%u,%.1f,%.2f,%lu\n",
         (unsigned long)(f->timestamp_us / 1000), (int)f->status, cal,
         (double)f->x_m, (double)f->y_m, (double)(f->yaw_rad * RAD2DEG),
         (double)(f->roll_rad * RAD2DEG), (double)(f->pitch_rad * RAD2DEG),
         (double)f->gyro_rads[0], (double)f->gyro_rads[1],
         (double)f->gyro_rads[2], (double)f->accel_mps2[0],
         (double)f->accel_mps2[1], (double)f->accel_mps2[2], gps_pos ? 1 : 0,
         (double)ge, (double)gn, have_gps ? g->num_sats : 0,
         have_gps && !isnan(g->hdop) ? (double)g->hdop : 0.0, (double)f->odom_m,
         (unsigned long)f->imu_seq_gaps);
}

static void print_task(void *arg) {
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(2000)); // time to open the serial monitor
  printf(
      "\ntest_fusion: keep the board still for the first %.0f s.\n"
      "Keys: r recalibrate, n restart nav, N heading north, E heading east\n",
      (double)FUSION_CAL_TIME_S);

  TickType_t last = xTaskGetTickCount();
  uint32_t tick = 0;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(50)); // 20 Hz viewer lines

    int c = getchar_timeout_us(0);
    if (c == 'r') {
      fusion_request_calibration();
      printf("-> recalibrating, keep still\n");
    }
    if (c == 'n') {
      fusion_reset_nav();
      printf("-> navigation restarted\n");
    }
    if (c == 'N') {
      fusion_set_heading(1.5707963f);
      printf("-> heading set to north\n");
    }
    if (c == 'E') {
      fusion_set_heading(0.0f);
      printf("-> heading set to east\n");
    }

    fusion_state_t f;
    if (!fusion_get_latest(&f, 0)) {
      printf("waiting for IMU...\n");
      continue;
    }

    gps_fix_t g;
    bool have_gps = gps_get_latest(&g);

    print_viewer_line(&f, have_gps, &g);
    if (++tick % 10 != 0)
      continue; // human-readable lines at 2 Hz

    printf("%s %s  x(E) %7.2f  y(N) %7.2f m  v %5.2f m/s  yaw %7.1f  roll "
           "%6.1f  pitch %6.1f deg\n",
           f.calibrating ? (f.calibrated ? "[RECAL]" : "[CAL]  ") : "[OK]   ",
           status_str(f.status), (double)f.x_m, (double)f.y_m, (double)f.v_mps,
           (double)(f.yaw_rad * RAD2DEG), (double)(f.roll_rad * RAD2DEG),
           (double)(f.pitch_rad * RAD2DEG));
    printf("    gps %s sats %u hdop %.1f used %lu | gyro z % .4f rad/s | "
           "bias % .4f % .4f % .4f @%.1fC rej %lu gaps %lu\n",
           have_gps && g.valid ? "fix  " : "nofix", have_gps ? g.num_sats : 0,
           have_gps ? (double)g.hdop : 0.0, (unsigned long)f.gps_fixes_used,
           (double)f.gyro_rads[2], (double)f.gyro_bias[0],
           (double)f.gyro_bias[1], (double)f.gyro_bias[2],
           (double)f.bias_temp_c, (unsigned long)f.cal_rejects,
           (unsigned long)f.imu_seq_gaps);
  }
}

int main(void) {
  stdio_init_all();

  imu_start(tskIDLE_PRIORITY + 5);    // P5
  gps_start();                        // P3 (its own setting)
  fusion_start(tskIDLE_PRIORITY + 4); // P4
  xTaskCreate(print_task, "print", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);

  vTaskStartScheduler();
  for (;;) {
  }
}