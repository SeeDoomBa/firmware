/*
 * main.c - start every module, then the scheduler.
 *
 * Order matters:
 *   imu, gps        before fusion (fusion reads both)
 *   motor           before fusion_set_odometry / fusion_start
 *   all drivers     before seedoomba_start(), which finds them by task name
 *                   and pins them to core 1
 *   hmi             last; it brings up Wi-Fi on core 0 once the scheduler runs
 *
 * Priorities (higher = more urgent):
 *   core 1: motor 6, imu 5, fusion 4, safe 4 (seedoomba_start),
 *           ultrasonic 3, opto 3, spike 3, loadcell 3, gps 2, battery 2,
 *           mission 2
 *   core 0: hmi 1 (+ lwIP tcpip_thread and the CYW43 worker)
 *
 * The hmi task is the only one allowed to use the CYW43 (Wi-Fi) chip, so
 * there is no LED blink task any more.
 *
 * ADS1115 users: motor (AIN1/2), loadcell (AIN0), spike (AIN3 NTC).
 * ads1115_init() creates the device lock they share; it must run before the
 * scheduler (spike_start / loadcell_start also call it).
 */
#include "FreeRTOS.h"
#include "pico/stdlib.h"
#include "task.h"
#include <stdbool.h>
#include <stdio.h>

#include "ads1115.h"
#include "battery.h"
#include "fusion.h"
#include "gps.h"
#include "hmi_server.h"
#include "imu.h"
#include "loadcell.h"
#include "motor.h"
#include "opto.h"
#include "seedoomba_mission.h"
#include "spike.h"
#include "ultrasonic.h"

#define PRIO_MOTOR (tskIDLE_PRIORITY + 6)
#define PRIO_IMU (tskIDLE_PRIORITY + 5)
#define PRIO_FUSION (tskIDLE_PRIORITY + 4)
#define PRIO_ULTRASONIC (tskIDLE_PRIORITY + 3)
#define PRIO_OPTO (tskIDLE_PRIORITY + 3)
#define PRIO_SPIKE (tskIDLE_PRIORITY + 3)
#define PRIO_LOADCELL (tskIDLE_PRIORITY + 3)
#define PRIO_BATTERY (tskIDLE_PRIORITY + 2)
#define PRIO_HMI (tskIDLE_PRIORITY + 1)
/* gps uses GPS_TASK_PRIORITY from gps.h (tskIDLE_PRIORITY + 2) */

/* Track odometry for the fusion task (from fusion.h). */
static bool odom_from_motors(float *port_m, float *stbd_m) {
  motor_status_t m;
  if (!motor_get_latest(&m))
    return false;
  *port_m = m.m[MOTOR_PORT].distance_m;
  *stbd_m = m.m[MOTOR_STBD].distance_m;
  return true;
}

/* A module failed to start: don't run half a robot. Keeps printing so the
 * message is seen once the USB serial port is open. */
static void start_failed(const char *what) {
  for (;;) {
    printf("main: %s failed to start, stopped\n", what);
    sleep_ms(1000);
  }
}

int main(void) {
  stdio_init_all();
  if (!ads1115_init()) /* device lock: motor, loadcell, spike share the ADS */
    start_failed("ads1115");

  imu_start(PRIO_IMU);
  if (!gps_start())
    start_failed("gps");
  if (!motor_start(PRIO_MOTOR))
    start_failed("motor");

  fusion_set_odometry(odom_from_motors);
  fusion_start(PRIO_FUSION); /* keep the robot still for the first 2 s */

  ultrasonic_start(PRIO_ULTRASONIC);
  if (!opto_start(PRIO_OPTO)) /* seed counter under the gate */
    start_failed("opto");
  if (!spike_start(PRIO_SPIKE)) /* spike motor, INA219, limit switches, NTC */
    start_failed("spike");
  if (!loadcell_start(PRIO_LOADCELL)) /* load cell + seed servo (GP10) */
    start_failed("loadcell");
  if (!battery_start(PRIO_BATTERY))
    start_failed("battery");

  seedoomba_start(); /* safe + mission tasks, pins the drivers to core 1 */
  hmi_start(PRIO_HMI); /* core 0: Wi-Fi AP "Seedoomba", http://192.168.4.1/ */

  vTaskStartScheduler(); /* never returns */
  for (;;) {
  }
}
