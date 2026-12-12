#pragma once
// Fusion task: where the robot is and which way it points.
//
//   heading   = integrated yaw rate from all three gyro axes (correct on
//               slopes and upside down; bias removed at startup / each stop).
//               The starting heading is set BY HAND: fusion_set_heading().
//               After that, 8 m straight stretches of GPS track slowly
//               correct it (gyro drift, a slightly wrong start heading).
//   position  = track odometry along that heading, pulled slowly towards GPS
//   velocity  = from the track odometry (smoothed)
//   roll/pitch = gyro + accelerometer (complementary filter)
//
// For pure pursuit: convert waypoints with fusion_latlon_to_xy() and start
// AUTO only when status == NAV_RUNNING and have_origin. Each GPS fix moves
// the pose by FUSION_GPS_GAIN of the error (~4 cm), so steering stays smooth.
// Keep the fusion task running during obstacle WAIT/DETOUR: dead reckoning is
// what lets the robot find its leg line again.
//
// Frames
//   robot: x forward, y left, z up (see IMU_CAL_MOUNT in imu_cal.h)
//   world: x east, y north, metres. The first good GPS fix is mapped to
//          (0, 0), or to the pose at that moment if the heading was already
//          set and the robot had driven (see origin_x_m/origin_y_m).
//   yaw:   radians, 0 = east, counter-clockwise (pi/2 = north).
//          Compass heading in degrees = 90 - yaw_deg.

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

// ---- Gyro bias calibration
// ---------------------------------------------------
#ifndef FUSION_CAL_TIME_S
#define FUSION_CAL_TIME_S 2.0f // still time needed for gyro bias
#endif
#ifndef FUSION_STILL_GYRO_RANGE
#define FUSION_STILL_GYRO_RANGE 0.03f // rad/s, max-min per axis over the window
#endif
#ifndef FUSION_STILL_ACCEL_RANGE
#define FUSION_STILL_ACCEL_RANGE 0.5f // m/s^2, max-min of |a| over the window
#endif

// ---- Filter settings
// -------------------------------------------------------------
#ifndef FUSION_TILT_TAU_S
#define FUSION_TILT_TAU_S                                                      \
  1.0f // roll/pitch: trust the gyro this long, then the accel
#endif
#ifndef FUSION_GPS_GAIN
#define FUSION_GPS_GAIN                                                        \
  0.02f // per fix: move 2 % of the way to GPS (5 Hz -> ~10 s)
#endif
#ifndef FUSION_GPS_MAX_HDOP
#define FUSION_GPS_MAX_HDOP 4.0f // ignore fixes worse than this
#endif
// ---- Heading correction from the GPS track
// -----------------------------------------
// While the heading is known, every straight stretch of FUSION_TRACK_DIST_M
// (gyro turned < FUSION_TRACK_MAX_TURN, odometry says driven forward) compares
// the GPS direction with the gyro heading and corrects part of the error.
// Corrects gyro drift and a slightly wrong starting heading. Set the gain to
// 0 to switch it off.
#ifndef FUSION_TRACK_DIST_M
#define FUSION_TRACK_DIST_M 8.0f // GPS straight-line distance per measurement
#endif
#ifndef FUSION_TRACK_MAX_TURN
#define FUSION_TRACK_MAX_TURN 0.2f // rad (~11 deg): turned more -> restart
#endif
#ifndef FUSION_HEADING_GAIN
#define FUSION_HEADING_GAIN 0.3f // correct 30 % of the measured error
#endif

#ifndef FUSION_MIN_COS_PITCH
#define FUSION_MIN_COS_PITCH 0.1f // clamp near pitch +-90 deg (~84 deg)
#endif
#ifndef FUSION_VEL_TAU_S
#define FUSION_VEL_TAU_S 0.2f // velocity smoothing (odometry steps at 50 Hz)
#endif

#ifndef FUSION_CORE_MASK
#define FUSION_CORE_MASK (1u << 1)
#endif
#ifndef FUSION_STACK_WORDS
#define FUSION_STACK_WORDS 1024
#endif

typedef enum {
  NAV_NO_IMU = 0,     // waiting for the first gyro bias calibration
  NAV_ATTITUDE = 1,   // roll/pitch valid; heading not set, no GPS fix yet
  NAV_NO_HEADING = 2, // position = raw GPS; waiting for fusion_set_heading()
  NAV_RUNNING = 3,    // heading set: odometry + gyro, pulled towards GPS
} nav_status_t;

typedef struct {
  nav_status_t status;

  // Pose (world frame)
  float x_m;      // east
  float y_m;      // north
  float yaw_rad;  // valid at NAV_RUNNING
  float roll_rad; // valid from NAV_ATTITUDE
  float pitch_rad;
  float v_mps;           // forward speed from odometry (smoothed), + forward
  float odom_m;          // total distance driven (odometry), for information
  bool have_origin;      // a good GPS fix has set the origin
  double origin_lat_deg; // the first good GPS fix ...
  double origin_lon_deg;
  float origin_x_m; // ... is at this point in the world frame
  float origin_y_m;
  uint32_t gps_fixes_used;
  uint32_t heading_corrections; // GPS-track heading corrections applied
  float last_heading_corr_rad;  // size of the last one (+ = yaw increased)

  // Corrected IMU data, ROBOT frame
  float gyro_rads[3];
  float accel_mps2[3];

  // Calibration
  float gyro_bias[3]; // rad/s, sensor frame, subtracted from every sample
  float bias_temp_c;
  bool calibrated;
  bool calibrating;
  uint32_t cal_rejects;

  // Bookkeeping
  uint64_t timestamp_us; // of the IMU sample this state is from
  uint32_t imu_seq;
  uint32_t imu_seq_gaps;
} fusion_state_t;

// Odometry source: total distance of each track in metres, + = forward.
// Return false if not available. Called from the fusion task (~431 Hz).
// Example for main.c, using the motor module:
//
//   static bool odom_from_motors(float *port_m, float *stbd_m) {
//       motor_status_t m;
//       if (!motor_get_latest(&m)) return false;
//       *port_m = m.m[MOTOR_PORT].distance_m;
//       *stbd_m = m.m[MOTOR_STBD].distance_m;
//       return true;
//   }
//   ...  fusion_set_odometry(odom_from_motors);
//
// Without a source, position simply follows GPS.
typedef bool (*fusion_odom_fn)(float *port_m, float *stbd_m);
void fusion_set_odometry(fusion_odom_fn fn); // call before fusion_start()

// Creates the mailbox and the "fusion" task. Call before vTaskStartScheduler(),
// after imu_start() and gps_start(). Keep the robot still for the first 2 s.
void fusion_start(UBaseType_t priority);

// Latest state (non-destructive, any number of readers).
bool fusion_get_latest(fusion_state_t *out, TickType_t wait);

// Measure the gyro bias again (e.g. at each seeding stop, robot still 2 s).
// The heading and position are kept. Wait until st.calibrating is false
// before driving on (a window with movement is rejected and retried).
void fusion_request_calibration(void);

// The starting heading (yaw convention above), e.g. robot placed facing north
// or along a known row. REQUIRED: nothing moves the pose until it is set.
// Can be called again at any time to correct the heading.
void fusion_set_heading(float yaw_rad);

// Start navigation over: new origin at the next GPS fix, heading unknown.
void fusion_reset_nav(void);

// GPS coordinates (e.g. a seeding waypoint) -> world x/y, in the same frame as
// st->x_m / y_m. Pure function on a state snapshot, safe from any task.
// Returns false until st->have_origin.
bool fusion_latlon_to_xy(const fusion_state_t *st, double lat_deg,
                         double lon_deg, float *x_m, float *y_m);