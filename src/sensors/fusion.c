#include "fusion.h"

#include "gps.h"
#include "imu.h"
#include "imu_cal.h"
#include "pico/stdlib.h"
#include "queue.h"
#include <math.h>

#define PI_F 3.14159265f

static QueueHandle_t s_mailbox;
static fusion_odom_fn s_odom;
static volatile bool s_cal_request;
static volatile bool s_reset_request;
static volatile bool s_heading_pending;
static volatile float s_heading_value;

static const float k_acc_off[3] = {
    IMU_CAL_ACCEL_OFFSET_X, IMU_CAL_ACCEL_OFFSET_Y, IMU_CAL_ACCEL_OFFSET_Z};
static const float k_acc_scl[3] = {IMU_CAL_ACCEL_SCALE_X, IMU_CAL_ACCEL_SCALE_Y,
                                   IMU_CAL_ACCEL_SCALE_Z};
static const float k_mount[9] = IMU_CAL_MOUNT;

static float wrap_pi(float a) {
  while (a > PI_F)
    a -= 2.0f * PI_F;
  while (a < -PI_F)
    a += 2.0f * PI_F;
  return a;
}

static void rotate(const float m[9], const float in[3], float out[3]) {
  for (int r = 0; r < 3; r++)
    out[r] = m[3 * r] * in[0] + m[3 * r + 1] * in[1] + m[3 * r + 2] * in[2];
}

// =============================================================================
// Gyro bias calibration: average a window, accept only if the robot was still
// =============================================================================
typedef struct {
  double gsum[3];
  float gmin[3], gmax[3];
  float amin, amax;
  float tsum;
  float elapsed_s;
  uint32_t n;
} cal_window_t;

static void cal_reset(cal_window_t *w) {
  for (int i = 0; i < 3; i++) {
    w->gsum[i] = 0.0;
    w->gmin[i] = 1e9f;
    w->gmax[i] = -1e9f;
  }
  w->amin = 1e9f;
  w->amax = -1e9f;
  w->tsum = 0.0f;
  w->elapsed_s = 0.0f;
  w->n = 0;
}

static bool cal_add(cal_window_t *w, const imu_sample_t *s, float amag) {
  for (int i = 0; i < 3; i++) {
    float g = s->gyro_rads[i]; // raw, bias NOT removed
    w->gsum[i] += (double)g;
    if (g < w->gmin[i])
      w->gmin[i] = g;
    if (g > w->gmax[i])
      w->gmax[i] = g;
  }
  if (amag < w->amin)
    w->amin = amag;
  if (amag > w->amax)
    w->amax = amag;
  w->tsum += s->temp_c;
  w->elapsed_s += s->dt_s;
  w->n++;
  return w->elapsed_s >= FUSION_CAL_TIME_S;
}

static bool cal_is_still(const cal_window_t *w) {
  for (int i = 0; i < 3; i++)
    if (w->gmax[i] - w->gmin[i] > FUSION_STILL_GYRO_RANGE)
      return false;
  return (w->amax - w->amin) <= FUSION_STILL_ACCEL_RANGE;
}

// =============================================================================
// GPS -> local metres (flat earth around the origin, fine for a few km)
// =============================================================================
bool fusion_latlon_to_xy(const fusion_state_t *st, double lat_deg,
                         double lon_deg, float *x_m, float *y_m) {
  if (!st->have_origin)
    return false;
  const double R = 6371000.0;
  const double d2r = 3.14159265358979 / 180.0;
  double lat0 = st->origin_lat_deg, lon0 = st->origin_lon_deg;
  *y_m = st->origin_y_m + (float)((lat_deg - lat0) * d2r * R);
  *x_m = st->origin_x_m + (float)((lon_deg - lon0) * d2r * R * cos(lat0 * d2r));
  return true;
}

// =============================================================================
// Navigation state (only touched by the fusion task)
// =============================================================================
typedef struct {
  bool heading_known;
  float yaw_offset; // yaw = gyro_yaw + yaw_offset
  float gyro_yaw;   // integrated gyro z since start
  bool have_odom;
  float odom_last; // last mean track distance
  uint32_t last_gps_seq;
  // heading correction from the GPS track: start of the current straight
  bool trk_started;
  float trk_e, trk_n; // GPS position there
  float trk_gyro_yaw; // gyro yaw there
  float trk_odom;     // mean track distance there
} nav_t;

static void nav_reset(nav_t *n, fusion_state_t *st) {
  uint32_t keep_seq = n->last_gps_seq;
  *n = (nav_t){0};
  n->last_gps_seq = keep_seq;
  st->x_m = st->y_m = 0.0f;
  st->yaw_rad = 0.0f;
  st->v_mps = 0.0f;
  st->gps_fixes_used = 0;
  st->heading_corrections = 0;
  st->last_heading_corr_rad = 0.0f;
  st->have_origin = false;
  st->origin_lat_deg = st->origin_lon_deg = 0.0;
  st->origin_x_m = st->origin_y_m = 0.0f;
}

// Heading from the GPS track. Called for every good fix while the heading is
// known. A straight stretch restarts whenever the robot turns; once the GPS
// shows FUSION_TRACK_DIST_M of straight travel, the GPS direction is compared
// with the mean gyro heading along it and FUSION_HEADING_GAIN of the error is
// corrected. The odometry must agree that the robot drove forward that far
// (so reversing or GPS wander while standing still can't fake a heading).
static void heading_from_track(nav_t *n, fusion_state_t *st, float e,
                               float no) {
  bool turned = fabsf(n->gyro_yaw - n->trk_gyro_yaw) > FUSION_TRACK_MAX_TURN;
  if (n->trk_started && !turned) {
    float de = e - n->trk_e, dn = no - n->trk_n;
    float dist = sqrtf(de * de + dn * dn);
    if (dist < FUSION_TRACK_DIST_M)
      return; // keep collecting
    bool forward = !n->have_odom || (n->odom_last - n->trk_odom) > 0.7f * dist;
    if (forward) {
      float mid = 0.5f * (n->gyro_yaw + n->trk_gyro_yaw);
      float err = wrap_pi(atan2f(dn, de) - (mid + n->yaw_offset));
      float corr = FUSION_HEADING_GAIN * err;
      n->yaw_offset += corr;
      st->heading_corrections++;
      st->last_heading_corr_rad = corr;
    }
  }
  // (re)start a straight stretch here
  n->trk_started = true;
  n->trk_e = e;
  n->trk_n = no;
  n->trk_gyro_yaw = n->gyro_yaw;
  n->trk_odom = n->odom_last;
}

static void nav_gps(nav_t *n, fusion_state_t *st) {
  gps_fix_t f;
  if (!gps_get_latest(&f) || f.seq == n->last_gps_seq)
    return;
  n->last_gps_seq = f.seq;
  if (!f.valid)
    return;
  if (!isnan(f.hdop) && f.hdop > FUSION_GPS_MAX_HDOP)
    return;

  if (!st->have_origin) {
    // The first good fix is the origin. If the robot has already been dead
    // reckoning (heading set before the first fix), the fix is placed at the
    // current pose so nothing jumps; otherwise at (0, 0).
    st->origin_lat_deg = f.lat_deg;
    st->origin_lon_deg = f.lon_deg;
    st->origin_x_m = n->heading_known ? st->x_m : 0.0f;
    st->origin_y_m = n->heading_known ? st->y_m : 0.0f;
    st->have_origin = true;
  }
  float e, no;
  fusion_latlon_to_xy(st, f.lat_deg, f.lon_deg, &e, &no);
  st->gps_fixes_used++;

  if (!n->heading_known) { // heading unknown: position is just GPS
    st->x_m = e;
    st->y_m = no;
    return;
  }

  // Heading known: correct it slowly from the GPS track ...
  heading_from_track(n, st, e, no);

  // ... odometry carries the position, GPS pulls it slowly.
  float k = n->have_odom ? FUSION_GPS_GAIN : 1.0f; // no odometry -> follow GPS
  st->x_m += k * (e - st->x_m);
  st->y_m += k * (no - st->y_m);
}

// =============================================================================
// Task
// =============================================================================
static void fusion_task(void *arg) {
  (void)arg;

  fusion_state_t st = {0};
  nav_t nav = {0};
  cal_window_t cal;
  imu_sample_t s;
  bool have_seq = false, have_tilt = false;
  uint32_t last_seq = 0;

  cal_reset(&cal);
  st.calibrating = true; // always measure the bias at startup

  for (;;) {
    if (!imu_read_sample(&s, portMAX_DELAY))
      continue;

    // ---- Bookkeeping ------------------------------------------------------
    if (have_seq && s.seq != last_seq + 1)
      st.imu_seq_gaps += s.seq - last_seq - 1;
    have_seq = true;
    last_seq = s.seq;

    if (s_cal_request) {
      s_cal_request = false;
      cal_reset(&cal);
      st.calibrating = true;
    }
    if (s_reset_request) {
      s_reset_request = false;
      nav_reset(&nav, &st);
    }

    // ---- Corrections (sensor frame), then rotate into the robot frame ------
    float g_s[3], a_s[3];
    for (int i = 0; i < 3; i++) {
      g_s[i] = s.gyro_rads[i] - st.gyro_bias[i];
      a_s[i] = (s.accel_mps2[i] - k_acc_off[i]) / k_acc_scl[i];
    }
    rotate(k_mount, g_s, st.gyro_rads);
    rotate(k_mount, a_s, st.accel_mps2);
    const float *g = st.gyro_rads, *a = st.accel_mps2;
    float amag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

    // ---- Gyro bias measurement ---------------------------------------------
    if (st.calibrating && cal_add(&cal, &s, amag)) {
      if (cal_is_still(&cal)) {
        for (int i = 0; i < 3; i++)
          st.gyro_bias[i] = (float)(cal.gsum[i] / cal.n);
        st.bias_temp_c = cal.tsum / (float)cal.n;
        st.calibrated = true;
        st.calibrating = false;
      } else {
        st.cal_rejects++; // moved: try again with a fresh window
      }
      cal_reset(&cal);
    }

    // Nothing is integrated until the first bias is known.
    if (st.calibrated && s.dt_s > 0.0f) {
      float dt = s.dt_s;

      // ---- Body rates -> roll / pitch / yaw rates (ZYX Euler angles) -------
      // Correct in any orientation (slopes, upside down), not only when
      // level. Singular at pitch +-90 deg (board on its end): cos(pitch) is
      // clamped there, which a ground robot never reaches.
      float yaw_rate = g[2]; // level case, used on the very first sample
      float roll_rate = g[0], pitch_rate = g[1];
      if (have_tilt) {
        float sr = sinf(st.roll_rad), cr = cosf(st.roll_rad);
        float sp = sinf(st.pitch_rad), cp = cosf(st.pitch_rad);
        if (fabsf(cp) < FUSION_MIN_COS_PITCH)
          cp = cp < 0.0f ? -FUSION_MIN_COS_PITCH : FUSION_MIN_COS_PITCH;
        float q_sr_r_cr = g[1] * sr + g[2] * cr;
        roll_rate = g[0] + q_sr_r_cr * sp / cp;
        pitch_rate = g[1] * cr - g[2] * sr;
        yaw_rate = q_sr_r_cr / cp;
      }

      // ---- Roll / pitch: complementary filter
      // --------------------------------
      float roll_acc = atan2f(a[1], a[2]);
      float pitch_acc = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
      if (!have_tilt) {
        st.roll_rad = roll_acc;
        st.pitch_rad = pitch_acc;
        have_tilt = true;
      } else {
        float alpha = dt / (FUSION_TILT_TAU_S + dt);
        st.roll_rad += roll_rate * dt;
        st.pitch_rad += pitch_rate * dt;
        // wrap the roll error: upside down the accel roll flips between
        // +180 and -180 deg, and an unwrapped error pulls the filter to 0
        st.roll_rad =
            wrap_pi(st.roll_rad + alpha * wrap_pi(roll_acc - st.roll_rad));
        st.pitch_rad += alpha * (pitch_acc - st.pitch_rad);
      }

      // ---- Heading: integrate the yaw rate
      // ------------------------------------------
      nav.gyro_yaw += yaw_rate * dt;

      if (s_heading_pending) {
        s_heading_pending = false;
        nav.yaw_offset = s_heading_value - nav.gyro_yaw;
        nav.heading_known = true;
        nav.trk_started = false; // new heading: start a fresh straight
      }
      st.yaw_rad = wrap_pi(nav.gyro_yaw + nav.yaw_offset);

      // ---- Odometry: distance along the heading
      // --------------------------------
      float port, stbd;
      if (s_odom && s_odom(&port, &stbd)) {
        float d_tot = 0.5f * (port + stbd);
        if (nav.have_odom) {
          float d = d_tot - nav.odom_last;
          st.odom_m += fabsf(d);
          // speed: low-pass of d/dt (odometry only changes every 20 ms)
          st.v_mps += dt / (FUSION_VEL_TAU_S + dt) * (d / dt - st.v_mps);
          if (nav.heading_known) {
            st.x_m += d * cosf(st.yaw_rad);
            st.y_m += d * sinf(st.yaw_rad);
          }
        }
        nav.odom_last = d_tot;
        nav.have_odom = true;
      }

      // ---- GPS
      // ---------------------------------------------------------------------
      nav_gps(&nav, &st);

      st.status = nav.heading_known ? NAV_RUNNING
                  : st.have_origin  ? NAV_NO_HEADING
                                    : NAV_ATTITUDE;
    }

    // ---- Publish
    // ----------------------------------------------------------------
    st.timestamp_us = s.timestamp_us;
    st.imu_seq = s.seq;
    xQueueOverwrite(s_mailbox, &st);
  }
}

// =============================================================================
// Public API
// =============================================================================
void fusion_set_odometry(fusion_odom_fn fn) { s_odom = fn; }

void fusion_start(UBaseType_t priority) {
  s_mailbox = xQueueCreate(1, sizeof(fusion_state_t));
  configASSERT(s_mailbox);

  BaseType_t ok;
#if defined(configUSE_CORE_AFFINITY) && configUSE_CORE_AFFINITY &&             \
    (configNUMBER_OF_CORES > 1)
  ok = xTaskCreateAffinitySet(fusion_task, "fusion", FUSION_STACK_WORDS, NULL,
                              priority, FUSION_CORE_MASK, NULL);
#else
  ok = xTaskCreate(fusion_task, "fusion", FUSION_STACK_WORDS, NULL, priority,
                   NULL);
#endif
  configASSERT(ok == pdPASS);
  (void)ok;
}

bool fusion_get_latest(fusion_state_t *out, TickType_t wait) {
  return xQueuePeek(s_mailbox, out, wait) == pdTRUE;
}

void fusion_request_calibration(void) { s_cal_request = true; }
void fusion_reset_nav(void) { s_reset_request = true; }

void fusion_set_heading(float yaw_rad) {
  s_heading_value = yaw_rad;
  s_heading_pending = true;
}