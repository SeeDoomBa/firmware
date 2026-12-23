/*
 * seedoomba_mission.c - GRAFCET charts as switch state machines
 *
 * Every chart is a chart_t (its active step) and a *_tick() function with
 * one `case` per step. mission_task calls main_tick() every 20 ms; a
 * macro-step calls its sub-chart's tick until it returns DONE.
 *
 * Inside each case:
 *     if (entered(&c)) { ... }   action that runs ONCE when the step starts
 *     ...                        action that runs EVERY tick (20 ms)
 *     if (condition) go(&c, N);  transition to step N
 *
 *   G_SAFE                          -> safe_task (own task, every 20 ms)
 *   G_MAIN, G_INIT, G_NAV,
 *   G_SPIKE, G_SEED, G_TILT         -> mission_task (every 20 ms)
 */
#include "seedoomba_mission.h"
#include "FreeRTOS.h"
#include "battery.h"
#include "event_groups.h"
#include "fusion.h"
#include "gps.h"
#include "hardware/gpio.h"
#include "loadcell.h"
#include "motor.h"
#include "opto.h"
#include "spike.h"
#include "task.h"
#include "ultrasonic.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TICK_MS 20
#define GATE_MAX_MS                                                            \
  8000 /* T51/T53 gate_t: one servo stroke + weighing takes                    \
          ~2-5 s; give up waiting after this */

/* ---- navigation settings (pose from the fusion task) ----------------- */
#define START_YAW_RAD                                                          \
  1.5707963f                   /* robot is placed facing NORTH at start        \
                                  (0 = east, CCW +). Change if placed          \
                                  differently, e.g. along a row. Placing       \
                                  it within ~10-20 deg is enough: fusion       \
                                  corrects the heading from the GPS track      \
                                  on every straight >= 8 m (seeding rows),     \
                                  not on short zigzag legs.            */
#define NAV_TURN_OK_RAD 0.087f /* T30: heading error < 5 deg            */
#define NAV_NEAR_M 0.5f        /* T31: start ramping down this close    */
#define NAV_AT_POINT_M 0.10f   /* T32: arrived (waypoints, home)        */
#define NAV_AT_SHORT_M 0.02f   /* T32: arrived (short relative moves)   */
#define CAL_SETTLE_MS 100      /* E30: let fusion see a bias request    */
#define SPIKE_MOVE_M 0.20f     /* G_SPIKE 45: "move a bit" TODO: value  */
#define SEED_OFFSET_M 0.15f    /* G_SEED 50: spike->outlet TODO: value  */
#define TILT_RATE_MAX 0.35f    /* T70: tilt rate alarm, rad/s (20 deg/s)*/
#define TILT_RATE_OK 0.09f     /* T71: calm below this, rad/s (5 deg/s) */
#define TILT_SETTLE_MS 1000    /* T71: calm this long                   */

/* ---- spike (spike module: DRV8871 + INA219, limit switches, NTC) ---- */
#define SPIKE_DOWN_DUTY 0.6f /* E40 spike down (+ = down)        TODO: tune */
#define SPIKE_UP_DUTY 0.8f   /* 4 / 42 / 44 spike up              TODO: tune */
#define SPIKE_IS_HIGH_A                                                        \
  0.9f /* TE40h "IS high" = ground too hard. Below the                         \
          module's 1.1 A stall guard     TODO: tune */
#define SPIKE_IS_ERR_A                                                         \
  1.6f /* G_SAFE: spike's IS > 1.6 A for time. Above the                       \
          motor's 1.2 A stall current and the module's                         \
          1.1 A stall guard: only a short gets here */
#define SPIKE_INA_MISSING_MS 3000 /* G_SAFE: INA219 not found this long */
#define T_SETTLE_MS 5000  /* T41 t_read: NTC settles in the soil  TODO */
#define SOIL_T_MIN_C 5.0f /* T42a: T in range                     TODO */
#define SOIL_T_MAX_C 35.0f

/* ---- seeds (loadcell module: load cell + dispenser servo, and the opto) */
#define POUCH_MIN_G                                                            \
  100.0f /* T2 "weight > 0.5 kg": the TAL221 is a 500 g                        \
            cell and carries the hopper too, so 0.5 kg                         \
            of seeds can't be weighed. Minimum seed load                       \
            to start a run.               TODO: set */
#define HOPPER_EMPTY_G                                                         \
  0.0f /* weight above LOADCELL_CAL_ZERO_V with the                            \
          hopper empty. 0 when that zero was taken with                        \
          the empty hopper on (HMI Manual tab: Tare,                           \
          known weight, Set known).     TODO: measure */
#define SEEDS_LOW_FRAC                                                         \
  0.10f /* warning seedsLow: < 10 % of the G_INIT 2 weight */
#define POUCH_EMPTY_FRAC 0.02f /* warning pouchEmpty: < 2 % */

/* ---- battery (INA226) ------------------------------------------------ */
#define BATT_MIN_V 12.8f      /* T0: U > 12.8 V                          */
#define BATT_WH_PER_M 0.03f   /* battLow: energy per m home  TODO: measure */
#define BATT_RESERVE_WH 2.56f /* battLow: keep 10 % of 25.6 Wh           */
#define MAIN_I_MAX_A                                                           \
  7.0f                     /* error "main I alert": below the 7.5 A main       \
                              fuse                         TODO: value */
#define MAIN_I_TIME_MS 500 /* ... for this long                       */

/* ---- G_SAFE error limits (monitor list) ------------------------------ */
#define TILT_MAX_RAD 0.349f /* tilt > 20 deg                              */
#define GPS_LOST_MS 10000   /* GPS unfixed this long (after G_INIT)       */
#define DRIVE_I_MAX_A 5.0f  /* drives' IS > 5 A for time                  */
#define I_TIME_MS 1000      /* "for time"                  TODO: value    */

/* ---- e-stop sense (Power sheet): +12V_mot after the e-stop relay K101
 * -> R103 33k / R104 10k + C102 100 nF -> GP11. High (~2.8-3.1 V) = motor
 * power on; low = e-stop pressed or relay not reset. The relay cuts the
 * motors in hardware; this only stops the mission. GP11 must stay a plain
 * input: it is PWM slice 5 B, next to the servo on GP10 (5 A). */
#define ESTOP_SENSE_PIN 11

/* ---- buzzer on GP26 (10k pull-down: silent while the pin is not driven).
 * Plain on/off output: GP26 is PWM slice 5 A, the same PWM output as the
 * servo on GP10, so it can't make a PWM tone - needs an active buzzer. */
#define BUZZER_PIN 26

/* ---- driving (motor velocity mode, m/s per track) ------------------- */
#define TRACK_WIDTH_M                                                          \
  0.375f /* track centre to centre: 450 mm outside,                            \
            300 mm inside, 75 mm links (measured)     */
#define CRUISE_MPS                                                             \
  0.12f                     /* 31: forward speed (top speed ~0.16 m/s,         \
                               leaves headroom for the outer track)      */
#define MIN_MPS 0.03f       /* 32: slowest speed while ramping down      */
#define TURN_MPS 0.06f      /* 30: track speed when turning in place     */
#define TURN_SLOW_RAD 0.5f  /* 30: slow the turn below this error        */
#define TRACK_MAX_MPS 0.15f /* per-track clamp (no-load max 0.161)       */
#define PP_LOOKAHEAD_M 1.0f /* pure pursuit look-ahead along the leg     */
#define PP_MAX_CURV 3.0f    /* 1/m: tightest arc (radius 0.33 m)         */
/* Side-steering rule (waypoint / home legs only): pure pursuit never steers
 * towards a side sensor that sees something closer than PP_SIDE_KEEPOUT_MM,
 * and keeps that up until the robot is PP_SIDE_HOLD_M past the last close
 * reading; while it is that close, it steers away at least PP_SIDE_PUSH_CURV.
 * Stops the robot cutting back into a post or fence it is passing (the front
 * corners are blind). Same values as the simulator (pp_sim.py). */
#define PP_SIDE_KEEPOUT_MM 350
#define PP_SIDE_HOLD_M 0.30f
#define PP_SIDE_PUSH_CURV 1.0f /* 1/m */

/* ---- obstacle reaction (ultrasonic, distances from the sensors) ------ */
#define OBST_FRONT_MM 500        /* front blocked below this                  */
#define OBST_FRONT_CLEAR_MM 700  /* ... and clear again above this          */
#define OBST_SIDE_MM 300         /* side (P / S) blocked below this           */
#define AVOID_WAIT_MS 2000       /* stop first: people / animals move away    */
#define AVOID_EXTRA_RAD 0.35f    /* keep turning ~20 deg past "front clear"   */
#define AVOID_MAX_TURN_RAD 3.14f /* turned 180 deg and still blocked: back */
#define AVOID_CLEAR_M 0.50f      /* then drive straight this far, then rejoin */
#define AVOID_BACK_M 0.30f       /* 1 1 1: reverse this far (no rear sensor!) */
#define AVOID_MAX_TRIES 6        /* detours per leg, then skip the point      */
#define AVOID_MAX_OFFLINE_M 2.0f /* detour this far off the leg line: skip */
#define LEG_TIMEOUT_BASE_MS                                                    \
  60000 /* leg timeout = this + 3x the cruise time                             \
         */

/* ---- events from interrupts and other tasks ------------------------- */
/* (bits 0-2 were the spike limit switch / IS events: the charts now read
 * the spike module's debounced levels and current instead) */
#define EV_GO (1u << 3)          /* HMI "go"                         */
#define EV_FOUND (1u << 4)       /* HMI "found" (T101)               */
#define EV_CLEARED (1u << 5)     /* HMI "cleared" (T102)             */
#define EV_HMI_ABORT (1u << 6)   /* HMI ABORT button -> G_SAFE error */
#define EV_BATT_LOW (1u << 8)    /* set by G_SAFE                    */
#define EV_POUCH_EMPTY (1u << 9) /* set by G_SAFE                    */
#define EV_SEMI_ACK (1u << 10)   /* HMI semi-auto "acknowledge"      */
#define EV_SERVO (1u << 11)      /* HMI manual servo open / close    */
#define EV_ABORT (1u << 20)      /* set by G_SAFE while an error is active */

static EventGroupHandle_t ev;
static TaskHandle_t safe_handle;

/* True once if `bit` was set since it was last read. */
static bool event(EventBits_t bit) {
  return xEventGroupClearBits(ev, bit) & bit;
}
static bool state(EventBits_t bit) { return xEventGroupGetBits(ev) & bit; }

/* ---- chart helpers --------------------------------------------------- */
typedef enum { RUNNING, DONE } run_t;

typedef struct {
  const char *name;
  int step;
  bool entry;       /* true until the step's first tick has run */
  TickType_t since; /* when the step became active              */
  bool held;        /* semi-auto holds it (all but G_SAFE)      */
} chart_t;

/* ---- operating mode (HMI tabs; the page sends "mode" on a tab change) --
 * AUTO   Control tab: the charts run by themselves.
 * SEMI   Semi-auto tab: after every transition the charts hold, motors
 *        stopped, until the operator acknowledges (semiAck); then the new
 *        step runs. At G_MAIN 20 the acknowledge is GO. G_SAFE never holds.
 * MANUAL Manual tab: the charts stop and the mission goes back to G_MAIN 20
 *        (an unfinished G_INIT starts again from 0); the drive, spike and
 *        servo buttons move the actuators directly. G_SAFE still runs, and
 *        everything stops if the HMI link is lost. */
typedef enum { MODE_AUTO, MODE_SEMI, MODE_MANUAL } op_mode_t;
static const char *const mode_name[] = {"auto", "semi", "manual"};
static volatile op_mode_t mode_req; /* set by the HMI (core 0) */
static op_mode_t mode;              /* applied by the mission task */
static bool semi_wait;              /* SEMI: holding after a transition */
static const chart_t *semi_chart;   /* SEMI: chart of the last transition */

static void go(chart_t *c, int step) {
  c->step = step;
  c->entry = true;
  c->since = xTaskGetTickCount();
  printf("%s:%d\n", c->name, step);
  if (c->held && mode == MODE_SEMI) {
    semi_wait = true;
    semi_chart = c;
  }
}

static bool entered(chart_t *c) {
  bool e = c->entry;
  c->entry = false;
  return e;
}

static uint32_t time_in_step_ms(const chart_t *c) {
  return (xTaskGetTickCount() - c->since) * portTICK_PERIOD_MS;
}

static chart_t g_main = {"G_MAIN", 20, true, 0, true};
static chart_t g_init = {"G_INIT", 0, true, 0, true};
static chart_t g_nav = {"G_NAV", 30, true, 0, true};
static chart_t g_tilt = {"G_TILT", 70, true, 0, true};
static chart_t g_spike = {"G_SPIKE", 40, true, 0, true};
static chart_t g_seed = {"G_SEED", 50, true, 0, true};
static chart_t g_safe = {"G_SAFE", 100, true, 0, false};

/* SEMI: acknowledged. Steps that haven't started yet start their timers now,
 * so the time spent waiting doesn't count (T41 t_read, gate_t, ...). */
static void semi_resume(void) {
  chart_t *const held[] = {&g_main, &g_init,  &g_nav,
                           &g_tilt, &g_spike, &g_seed};
  TickType_t now = xTaskGetTickCount();
  for (unsigned i = 0; i < sizeof held / sizeof held[0]; i++)
    if (held[i]->entry)
      held[i]->since = now;
  semi_wait = false;
}

/* values passed between charts */
static bool init_done, plantable, seed_fault, last_point;
static uint32_t seed_count; /* opto: seeds seen during the last gate opening */
static int n;
static float soil_t;       /* G_SPIKE 41: T read in the soil (NAN = none) */
static float pouch_full_g; /* G_INIT 2: pouch weight = 100 % (0 = not yet) */
static volatile bool spike_stuck; /* stalled on the way up: G_SAFE error */

/* ---- spike module status, refreshed every mission tick ---------------- */
static spike_status_t sp;

/* Seeds in the pouch: the load cell's still, in-range reading, measured from
 * the calibration zero (not from the start-up tare, which would hide the
 * seeds already in the hopper), minus the empty hopper.
 * false while the robot moves / the reading isn't still. */
static bool pouch_weight(float *g) {
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  if (!lc.stable || !lc.in_range || lc.sensor_fault)
    return false;
  *g = lc.mean_g + lc.tare_g - HOPPER_EMPTY_G;
  return true;
}
static volatile bool home_set; /* G_INIT 6 recorded home_x / home_y */

static void drive_stop(void); /* G_NAV helpers, used by G_TILT too */

/* ---- pose from the fusion task, refreshed every mission tick -------- */
static fusion_state_t fs;
static bool have_fs;

static float wrap_pi(float a) {
  while (a > 3.14159265f)
    a -= 6.28318531f;
  while (a < -3.14159265f)
    a += 6.28318531f;
  return a;
}

/* ---- seeding points (lat/lon, degrees) ------------------------------ */
typedef struct {
  double lat_deg, lon_deg;
} waypoint_t;

/* TODO: fill in the real points (or load them from the grid).
 * {0, 0} = "no point" placeholder: the mission then goes straight home. */
static const waypoint_t points[] = {
    {0.0, 0.0},
};
#define N_POINTS ((int)(sizeof points / sizeof points[0]))
static int point_idx;        /* next point to visit */
static float home_x, home_y; /* where the robot was when G_INIT finished */

/* Next seeding point in the fusion x/y frame. false = none left. */
static bool next_point(float *x, float *y) {
  while (point_idx < N_POINTS) {
    const waypoint_t *w = &points[point_idx++];
    if (w->lat_deg == 0.0 && w->lon_deg == 0.0)
      continue; /* placeholder */
    if (fusion_latlon_to_xy(&fs, w->lat_deg, w->lon_deg, x, y))
      return true;
  }
  return false;
}

/* ======================================================================= */
/* G_TILT - parallel to G_NAV. Returns true while G_NAV is frozen.         */
/* ======================================================================= */
static bool tilt_tick(void) {
  switch (g_tilt.step) {
  case 70:
    if (entered(&g_tilt)) {
      /* 70: monitor tilt rate (small slope change ok) */
    }
    /* T70: |dtheta/dt| > dtheta_max (roll/pitch rate = gyro x/y, robot frame)
     */
    bool tilt_rate_high =
        have_fs && hypotf(fs.gyro_rads[0], fs.gyro_rads[1]) > TILT_RATE_MAX;
    if (tilt_rate_high)
      go(&g_tilt, 71);
    return false;

  case 71: {
    static TickType_t calm_since;
    if (entered(&g_tilt)) {
      /* 71: tiltAlarm:=1; drives stop; F/G_NAV:{} */
      calm_since = xTaskGetTickCount();
      drive_stop();
    }
    /* T71: |dtheta/dt| < dtheta_ok for t_settle */
    if (!have_fs || hypotf(fs.gyro_rads[0], fs.gyro_rads[1]) > TILT_RATE_OK)
      calm_since = xTaskGetTickCount();
    bool settled = (xTaskGetTickCount() - calm_since) * portTICK_PERIOD_MS >=
                   TILT_SETTLE_MS;
    if (settled)
      go(&g_tilt, 72);
    return true;
  }

  case 72:
    if (entered(&g_tilt)) {
      /* 72: tiltAlarm:=0; F/G_NAV:{E30} (re-aim at point) */
      go(&g_nav, 30);
    }
    go(&g_tilt, 70); /* T72: 1 */
    return true;
  }
  return false;
}

/* ======================================================================= */
/* G_NAV                                                                   */
/* ======================================================================= */
/* Obstacle-reaction state (see avoid_tick below). */
typedef enum { AV_NONE, AV_WAIT, AV_BACK, AV_TURN, AV_CLEAR } avoid_t;
static avoid_t av;
static int av_tries;     /* detours on this leg */
static bool nav_blocked; /* leg given up: G_MAIN skips the point */
static bool
    nav_waypoint; /* this leg goes to a seeding point (S33: lastPoint) */

/* Target of the current G_NAV run, fusion x/y frame (m), and where the leg
 * started (pure pursuit follows the straight line start -> target). */
static float tgt_x, tgt_y, tgt_at_m, tgt_near_m;
static float leg_x, leg_y;
static TickType_t leg_t0;
/* side rule: where a side sensor last saw something close (per leg) */
static bool side_hold_p, side_hold_s;
static float side_hold_px, side_hold_py, side_hold_sx, side_hold_sy;
static uint32_t leg_timeout_ms;

static void drive(float port_mps, float stbd_mps) {
  motor_set_velocities(port_mps, stbd_mps);
}
static void drive_stop(void) { motor_set_velocities(0.0f, 0.0f); }

static void nav_start(float x, float y, float at_m, float near_m) {
  leg_x = fs.x_m;
  leg_y = fs.y_m;
  tgt_x = x;
  tgt_y = y;
  leg_t0 = xTaskGetTickCount();
  leg_timeout_ms =
      LEG_TIMEOUT_BASE_MS +
      (uint32_t)(3000.0f * hypotf(x - leg_x, y - leg_y) / CRUISE_MPS);
  tgt_at_m = at_m;
  tgt_near_m = near_m;
  av = AV_NONE;
  av_tries = 0;
  nav_blocked = false;
  side_hold_p = side_hold_s = false;
  nav_waypoint = false; /* G_MAIN 21 sets it after nav_start() */
  go(&g_nav, 30);
  go(&g_tilt, 70);
}

/* Drive dist_m straight ahead of the current pose (short moves). */
static void nav_start_ahead(float dist_m) {
  nav_start(fs.x_m + dist_m * cosf(fs.yaw_rad),
            fs.y_m + dist_m * sinf(fs.yaw_rad), NAV_AT_SHORT_M, 0.5f * dist_m);
}

/* Distance and heading error to the target. */
static float nav_dist(void) { return hypotf(tgt_x - fs.x_m, tgt_y - fs.y_m); }
static float nav_heading_err(void) {
  return wrap_pi(atan2f(tgt_y - fs.y_m, tgt_x - fs.x_m) - fs.yaw_rad);
}

static uint32_t dist_p, dist_s; /* side ultrasonics, mm (read_obstacles) */

/* Side-steering rule on the curvature k (+ = left). One side: */
static bool side_close(uint32_t d_mm, bool *hold, float *hx, float *hy) {
  bool close = d_mm < PP_SIDE_KEEPOUT_MM;
  if (close) {
    *hold = true; /* remember where: hold the rule this far past it */
    *hx = fs.x_m;
    *hy = fs.y_m;
  } else if (*hold && hypotf(fs.x_m - *hx, fs.y_m - *hy) > PP_SIDE_HOLD_M) {
    *hold = false;
  }
  return close;
}

static float side_rule(float k) {
  bool s_close = side_close(dist_s, &side_hold_s, &side_hold_sx, &side_hold_sy);
  bool p_close = side_close(dist_p, &side_hold_p, &side_hold_px, &side_hold_py);
  if (s_close && p_close)
    return 0.0f; /* both sides close: straight on */
  if (s_close)
    k = fmaxf(k, PP_SIDE_PUSH_CURV); /* starboard close: veer left */
  else if (side_hold_s && k < 0.0f)
    k = 0.0f; /* just passed it: no right turn yet */
  if (p_close)
    k = fminf(k, -PP_SIDE_PUSH_CURV); /* port close: veer right */
  else if (side_hold_p && k > 0.0f)
    k = 0.0f;
  return k;
}

/* Pure pursuit along the leg at forward speed v (m/s).
 * Look-ahead point = the robot's projection on the leg line + PP_LOOKAHEAD_M,
 * but never past the target. Arc curvature k = 2 y / L^2, with y the point's
 * sideways offset in the robot frame (+ = left) and L its distance.
 * Tracks: port (left) = v (1 - k W/2), stbd (right) = v (1 + k W/2). */
static void pure_pursuit(float v) {
  float lx = tgt_x - leg_x, ly = tgt_y - leg_y;
  float len = hypotf(lx, ly);
  float px = tgt_x, py = tgt_y; /* look-ahead point */
  if (len > 1e-3f) {
    float ux = lx / len, uy = ly / len;
    float along = (fs.x_m - leg_x) * ux + (fs.y_m - leg_y) * uy;
    float s = along + PP_LOOKAHEAD_M;
    if (s < len) {
      px = leg_x + s * ux;
      py = leg_y + s * uy;
    }
  }
  float dx = px - fs.x_m, dy = py - fs.y_m;
  float c = cosf(fs.yaw_rad), sn = sinf(fs.yaw_rad);
  float y_r = -sn * dx + c * dy; /* sideways offset, + = left */
  float L2 = dx * dx + dy * dy;
  float k = (L2 > 1e-4f) ? 2.0f * y_r / L2 : 0.0f;
  if (k > PP_MAX_CURV)
    k = PP_MAX_CURV;
  if (k < -PP_MAX_CURV)
    k = -PP_MAX_CURV;
  if (tgt_at_m >= NAV_AT_POINT_M) /* not on the short spike / seed moves */
    k = side_rule(k);
  float port = v * (1.0f - k * TRACK_WIDTH_M * 0.5f);
  float stbd = v * (1.0f + k * TRACK_WIDTH_M * 0.5f);
  float m = fmaxf(fabsf(port), fabsf(stbd)); /* keep the ratio if clamped */
  if (m > TRACK_MAX_MPS) {
    port *= TRACK_MAX_MPS / m;
    stbd *= TRACK_MAX_MPS / m;
  }
  drive(port, stbd);
}

/* ---- obstacle reaction ------------------------------------------------
 * Table (ultrasonic P / F / S, 1 = obstacle):
 *   P F S                P F S
 *   0 0 0  FWD           1 0 0  FWD
 *   0 0 1  FWD           1 0 1  FWD
 *   0 1 0  turn P or S   1 1 0  turn S
 *   0 1 1  turn P        1 1 1  back up, then turn
 * Sequence when F is set: stop and WAIT (it may move away) -> TURN in place
 * until the front is clear (+ a margin) -> drive CLEAR straight ahead ->
 * back to pure pursuit, which steers back onto the leg line by itself.
 * Only for real legs (waypoints, home), not the short spike/seed moves.
 * A missing ultrasonic reading counts as clear (G_SAFE watches sensors). */
static int av_dir; /* +1 turn left (towards P), -1 right (S) */
static float av_yaw0, av_x0, av_y0, av_clear_yaw;
static float av_turned; /* rad turned in av_dir since the turn started */
static bool av_front_clear_seen;
static TickType_t av_t0;
static bool obst_p, obst_f, obst_s;
/* dist_p, dist_s (mm, UINT32_MAX = nothing seen): declared above pure_pursuit
 */

static void read_obstacles(void) {
  ultrasonic_reading_t u;
  if (!ultrasonic_get_latest(&u, 0)) {
    obst_p = obst_f = obst_s = false;
    dist_p = dist_s = UINT32_MAX;
    return;
  }
  const ultrasonic_channel_t *f = &u.ch[ULTRASONIC_FRONT];
  const ultrasonic_channel_t *pp = &u.ch[ULTRASONIC_P];
  const ultrasonic_channel_t *ss = &u.ch[ULTRASONIC_S];
  /* front with hysteresis: blocked below 500 mm, clear again above 700 mm */
  uint32_t lim = obst_f ? OBST_FRONT_CLEAR_MM : OBST_FRONT_MM;
  obst_f = f->filtered_valid && f->filtered_mm < lim;
  dist_p = pp->filtered_valid ? pp->filtered_mm : UINT32_MAX;
  dist_s = ss->filtered_valid ? ss->filtered_mm : UINT32_MAX;
  obst_p = dist_p < OBST_SIDE_MM;
  obst_s = dist_s < OBST_SIDE_MM;
}

/* Which way to turn away from a front obstacle (table above). */
static int avoid_direction(void) {
  if (obst_p && !obst_s)
    return -1; /* 1 1 0: turn S */
  if (obst_s && !obst_p)
    return +1; /* 0 1 1: turn P */
  /* 0 1 0 (or 1 1 1 after backing up): the side with more room; if equal,
   * the side the target is on */
  if (dist_p != dist_s)
    return dist_p > dist_s ? +1 : -1;
  return nav_heading_err() >= 0.0f ? +1 : -1;
}

/* Start turning away from the front obstacle. */
static void av_start_turn(void) {
  av = AV_TURN;
  av_dir = avoid_direction();
  av_yaw0 = fs.yaw_rad;
  av_turned = 0.0f;
  av_front_clear_seen = false;
}

/* Angle turned so far, added up tick by tick. The heading difference to the
 * start can't be used: it wraps at 180 deg and never exceeds pi, so a
 * "turned 180 deg" test on it almost never fired. */
static float yaw_turned(void) {
  av_turned += av_dir * wrap_pi(fs.yaw_rad - av_yaw0);
  av_yaw0 = fs.yaw_rad;
  return av_turned;
}

/* Distance of the robot from the leg line (start -> target). */
static float leg_offline(void) {
  float lx = tgt_x - leg_x, ly = tgt_y - leg_y, len = hypotf(lx, ly);
  if (len < 1e-3f)
    return 0.0f;
  return fabsf(((fs.x_m - leg_x) * ly - (fs.y_m - leg_y) * lx) / len);
}

/* Returns true while the obstacle reaction is driving the motors. */
static bool avoid_tick(void) {
  read_obstacles();
  if (tgt_at_m < NAV_AT_POINT_M)
    return false; /* short spike / seed move: no reaction */

  /* Give up on this leg: detour too wide, or taking far too long. */
  if (leg_offline() > AVOID_MAX_OFFLINE_M ||
      (xTaskGetTickCount() - leg_t0) * portTICK_PERIOD_MS > leg_timeout_ms) {
    nav_blocked = true;
    drive_stop();
    return true;
  }

  switch (av) {
  case AV_NONE:
    if (!obst_f)
      return false; /* 0 0 0, 0 0 1, 1 0 0, 1 0 1: FWD */
    if (++av_tries > AVOID_MAX_TRIES) {
      nav_blocked = true; /* G_NAV stops (33), G_MAIN skips the point */
      drive_stop();
      return true;
    }
    printf("obstacle P%d F%d S%d, detour %d\n", obst_p, obst_f, obst_s,
           av_tries);
    av = AV_WAIT;
    av_t0 = xTaskGetTickCount();
    drive_stop();
    return true;

  case AV_WAIT:
    drive_stop();
    if (!obst_f) { /* it moved away: carry on, no detour */
      av = AV_NONE;
      av_tries--;
      return false;
    }
    if ((xTaskGetTickCount() - av_t0) * portTICK_PERIOD_MS < AVOID_WAIT_MS)
      return true;
    av_x0 = fs.x_m;
    av_y0 = fs.y_m;
    if (obst_p && obst_s)
      av = AV_BACK; /* 1 1 1: back up */
    else
      av_start_turn();
    return true;

  case AV_BACK:
    drive(-MIN_MPS * 2.0f, -MIN_MPS * 2.0f);
    if (hypotf(fs.x_m - av_x0, fs.y_m - av_y0) >= AVOID_BACK_M)
      av_start_turn();
    return true;

  case AV_TURN: {
    drive(-av_dir * TURN_MPS, av_dir * TURN_MPS);
    float turned = yaw_turned(); /* every tick, so it adds up */
    if (!obst_f && !av_front_clear_seen) {
      av_front_clear_seen = true;
      av_clear_yaw = fs.yaw_rad;
    }
    if (av_front_clear_seen &&
        fabsf(wrap_pi(fs.yaw_rad - av_clear_yaw)) >= AVOID_EXTRA_RAD) {
      av = AV_CLEAR;
      av_x0 = fs.x_m;
      av_y0 = fs.y_m;
    } else if (!av_front_clear_seen && turned >= AVOID_MAX_TURN_RAD) {
      av = AV_BACK; /* boxed in on this side: back up, try again */
      av_x0 = fs.x_m;
      av_y0 = fs.y_m;
    }
    return true;
  }

  case AV_CLEAR:
    if (obst_f) { /* blocked again: start over (counts as a new detour) */
      av = AV_NONE;
      return avoid_tick();
    }
    drive(CRUISE_MPS, CRUISE_MPS); /* straight, along the new heading */
    if (hypotf(fs.x_m - av_x0, fs.y_m - av_y0) >= AVOID_CLEAR_M) {
      av = AV_NONE; /* pure pursuit takes over and rejoins the leg line */
      return false;
    }
    return true;
  }
  return false;
}

static run_t nav_tick(void) {
  if (semi_wait)
    return RUNNING; /* SEMI: held, this step starts after the ack */
  if (tilt_tick())
    return RUNNING; /* G_TILT has frozen G_NAV */

  switch (g_nav.step) {
  case 30:
    if (entered(&g_nav)) {
      /* E30: n:=0; seedFault:=0; plantable:=0; point # in grid? */
      av = AV_NONE;
    }
    /* Don't turn while fusion is re-measuring the gyro bias (G_MAIN 21). */
    if (!have_fs || time_in_step_ms(&g_nav) < CAL_SETTLE_MS || fs.calibrating) {
      drive_stop();
      break;
    }
    /* E30: turn towards next point, in place. + error = turn left (CCW):
     * port back, stbd forward. Slower near the end so it doesn't overshoot. */
    float e = nav_heading_err();
    bool turn_ok = fabsf(e) < NAV_TURN_OK_RAD; /* T30 */
    if (turn_ok) {
      go(&g_nav, 31);
      break;
    }
    float w = TURN_MPS * fminf(1.0f, fmaxf(0.3f, fabsf(e) / TURN_SLOW_RAD));
    if (e > 0.0f)
      drive(-w, w);
    else
      drive(w, -w);
    break;

  case 31:
    if (entered(&g_nav)) {
    }
    /* 31: Drive: ramp drives up till max (the motor velocity ramp does the
     * ramping), steering by pure pursuit along the leg */
    if (avoid_tick()) {
      if (nav_blocked)
        go(&g_nav, 33);
      break;
    }
    pure_pursuit(CRUISE_MPS);
    bool near_point = nav_dist() < tgt_near_m; /* T31: d < x m from point */
    if (near_point)
      go(&g_nav, 32);
    break;

  case 32:
    if (entered(&g_nav)) {
    }
    /* 32: Drive: ramp down, in proportion to the distance left */
    if (avoid_tick()) {
      if (nav_blocked)
        go(&g_nav, 33);
      break;
    }
    pure_pursuit(fmaxf(MIN_MPS, CRUISE_MPS * nav_dist() / tgt_near_m));
    /* T32: at point (fused position) - or past it: the target is behind */
    bool at_point =
        nav_dist() < tgt_at_m || fabsf(nav_heading_err()) > 1.5707963f;
    if (at_point)
      go(&g_nav, 33);
    break;

  case 33:
    if (entered(&g_nav) && nav_waypoint)
      last_point = (point_idx >= N_POINTS); /* S33: at last point? */
    drive_stop();
    /* S33: atPoint:=1 (or nav_blocked: gave up on this leg) (lastPoint is set
     * here, on waypoint legs only; G_NAV is also used for home and the short
     * moves in G_SPIKE / G_SEED) */
    return DONE;
  }

  /* Obstacle reaction: avoid_tick() in steps 31 / 32 (table above it). */
  return RUNNING;
}

/* ======================================================================= */
/* G_SPIKE -> plantable                                                    */
/* ======================================================================= */
static void spike_chart_start(void) {
  plantable = false;
  n = 0;
  go(&g_spike, 40);
}

/* A command reaches the spike task on its next 20 ms tick, so for a short
 * while after one, sp still shows the faults from before it. */
#define SPIKE_CMD_SETTLE_MS 100
static TickType_t spike_cmd_t;

static bool spike_fresh(void) {
  return (xTaskGetTickCount() - spike_cmd_t) * portTICK_PERIOD_MS >=
         SPIKE_CMD_SETTLE_MS;
}

/* Spike up: clear a latched stall first (the module ignores commands while
 * faulted). A stall on the way up is a G_SAFE error (spike_stuck). */
static void spike_up(void) {
  spike_clear_faults();
  spike_set_duty(-SPIKE_UP_DUTY);
  spike_cmd_t = xTaskGetTickCount();
}
static bool spike_up_done(void) {
  if (spike_fresh() && (sp.faults & SPIKE_FAULT_STALL))
    spike_stuck = true;
  if (!sp.limit_up)
    return false;
  spike_stop();
  return true;
}

static run_t spike_chart_tick(void) {
  if (semi_wait)
    return RUNNING; /* SEMI: held, this step starts after the ack */
  switch (g_spike.step) {
  case 40:
    if (entered(&g_spike)) {
      /* E40: enable IS monitor; spike down (+ duty = down) */
      spike_clear_faults();
      spike_set_duty(SPIKE_DOWN_DUTY);
      spike_cmd_t = xTaskGetTickCount();
    }
    if (sp.limit_down) { /* TE40a: LS_down */
      spike_stop();
      go(&g_spike, 41);
    } else if (spike_fresh() &&
               ((sp.i_valid && sp.i_motor_filt_a > SPIKE_IS_HIGH_A) ||
                (sp.faults & SPIKE_FAULT_STALL))) { /* TE40h: IS high */
      spike_stop();
      printf("spike: IS high %.2f A\n", sp.i_motor_filt_a);
      go(&g_spike, 44);
    }
    break;

  case 41:
    if (entered(&g_spike)) {
      /* 41: temp check, log T */
    }
    if (time_in_step_ms(&g_spike) >= T_SETTLE_MS) { /* T41: t_read T */
      soil_t = sp.temp_c; /* 2 s average; NAN = NTC open/shorted */
      printf("spike: soil T %.1f C\n", soil_t);
      go(&g_spike, 42);
    }
    break;

  case 42:
    if (entered(&g_spike)) {
      /* 42: spike up */
      spike_up();
    }
    if (spike_up_done()) { /* up_LS */
      bool t_in_range = soil_t >= SOIL_T_MIN_C &&
                        soil_t <= SOIL_T_MAX_C; /* T42a / T42b (NAN: no) */
      go(&g_spike, t_in_range ? 43 : 49);
    }
    break;

  case 43:
    if (entered(&g_spike)) {
      /* 43: plantable := 1 */
      plantable = true;
    }
    go(&g_spike, 49); /* 1 */
    break;

  case 44:
    if (entered(&g_spike)) {
      /* 44: spike up; n:=n+1 */
      n++;
      spike_up();
    }
    if (spike_up_done())
      go(&g_spike, 45); /* up_LS */
    break;

  case 45:
    if (entered(&g_spike)) {
      /* 45: move a bit */
      nav_start_ahead(SPIKE_MOVE_M);
    }
    if (nav_tick() == DONE)
      go(&g_spike, n >= 2 ? 49 : 40); /* T45a n>=2 / T45b n<2 */
    break;

  case 49:
    /* S49: return (plantable) */
    return DONE;
  }
  return RUNNING;
}

/* ======================================================================= */
/* G_SEED -> seed_fault                                                    */
/* ======================================================================= */
static void seed_start(void) {
  seed_fault = false;
  go(&g_seed, 50);
}

/* 51 / 53 "open gate; opto": one dispenser stroke (servo DROP -> LOAD, the
 * load cell weighs before and after it) with the opto counting meanwhile.
 * gate_t = the stroke is over (jobs_done moved on), or GATE_MAX_MS. */
static uint32_t gate_jobs0;
static bool gate_started;

static void gate_open(void) {
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  gate_jobs0 = lc.jobs_done;
  opto_window_open();
  gate_started = loadcell_run_strokes(1);
}

static bool gate_done(const chart_t *c) {
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  if (!gate_started) /* loadcell busy: try again */
    gate_started = loadcell_run_strokes(1);
  if (gate_started && lc.jobs_done != gate_jobs0)
    return true;
  if (time_in_step_ms(c) >= GATE_MAX_MS) {
    loadcell_abort();
    return true;
  }
  return false;
}

/* 52 / 54 "check weight" -> seeds: the opto saw a seed, or the load cell
 * counted at least one leaving. Either is enough: the opto can miss a small
 * seed, the weighing can fail (robot shaking, UNSTABLE). */
static bool gate_seeds(void) {
  seed_count = opto_window_close();
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  bool weighed = lc.jobs_done != gate_jobs0 &&
                 lc.result == LC_RES_STROKES_DONE && lc.counted > 0;
  printf("seed: opto %lu, weight %u (%s, %.2f g)\n", (unsigned long)seed_count,
         lc.counted, lc_result_name(lc.result), lc.last_delta_g);
  return seed_count > 0 || weighed;
}

static run_t seed_tick(void) {
  if (semi_wait)
    return RUNNING; /* SEMI: held, this step starts after the ack */
  switch (g_seed.step) {
  case 50:
    if (entered(&g_seed)) {
      /* E50: check weight; FWD offset dist */
      float g;
      if (pouch_weight(&g))
        printf("seed: pouch %.1f g\n", g);
      nav_start_ahead(SEED_OFFSET_M);
    }
    if (nav_tick() == DONE)
      go(&g_seed, 51); /* offset_dist_reached */
    break;

  case 51:
    if (entered(&g_seed)) {
      /* 51: open gate; opto */
      gate_open();
    }
    if (gate_done(&g_seed))
      go(&g_seed, 52); /* gate_t */
    break;

  case 52:
    if (entered(&g_seed)) {
      /* 52: check weight */
    }
    bool seeds = gate_seeds(); /* T52a / T52f: seeds */
    go(&g_seed, seeds ? 59 : 53);
    break;

  case 53:
    if (entered(&g_seed)) {
      /* 53: open gate; opto (no seeds dispensed) */
      gate_open();
    }
    if (gate_done(&g_seed))
      go(&g_seed, 54); /* gate_t */
    break;

  case 54:
    if (entered(&g_seed)) {
      /* 54: check weight */
    }
    bool seeds2 = gate_seeds(); /* T54b / T54f: seeds */
    go(&g_seed, seeds2 ? 59 : 55);
    break;

  case 55:
    if (entered(&g_seed)) {
      /* 55: seedFault:=1 (dispenser jammed) */
      seed_fault = true;
    }
    go(&g_seed, 59); /* 1 */
    break;

  case 59:
    /* S59: return (seedFault) */
    return DONE;
  }
  return RUNNING;
}

/* ======================================================================= */
/* G_INIT                                                                  */
/* ======================================================================= */
static run_t init_tick(void) {
  if (semi_wait)
    return RUNNING; /* SEMI: held, this step starts after the ack */
  switch (g_init.step) {
  case 0: {
    if (entered(&g_init)) {
      /* 0: battery voltage check */
    }
    battery_status_t b;
    battery_get_latest(&b);
    bool batt_ok = b.sensor_ok && b.bus_v > BATT_MIN_V; /* T0: U > 12.8 V */
    if (batt_ok)
      go(&g_init, 1);
    break;
  }
  case 1: {
    if (entered(&g_init)) {
      /* 1: coulombCount: the battery task loaded it from flash at start-up.
       * Not reset here (that would lose the stored value); the HMI's
       * "rechargedReset" calls battery_set_full() after charging. */
    }
    battery_status_t b;
    battery_get_latest(&b);
    bool batt_reset = b.sensor_ok; /* T1: coulomb count running */
    if (batt_reset)
      go(&g_init, 2);
    break;
  }
  case 2: {
    if (entered(&g_init)) {
      /* 2: read pouch weight */
    }
    float g;
    bool pouch_ok = pouch_weight(&g) && g > POUCH_MIN_G; /* T2: > 0.5 kg */
    if (pouch_ok) {
      pouch_full_g = g; /* 100 % for seedsLow / pouchEmpty */
      printf("init: pouch %.1f g\n", g);
      go(&g_init, 3);
    }
    break;
  }
  case 3: {
    if (entered(&g_init)) {
      /* 3: init + cal IMU (fusion measures the gyro bias, keep still 2 s) */
    }
    bool imu_ok = have_fs && fs.calibrated && !fs.calibrating; /* T3 */
    if (imu_ok)
      go(&g_init, 4);
    break;
  }
  case 4:
    if (entered(&g_init)) {
      /* 4: spike up */
      spike_up();
    }
    if (spike_up_done())
      go(&g_init, 6); /* T4: LS_up (step 5 "move x dist" removed: the
                         heading is no longer found by driving) */
    break;

  case 6: {
    if (entered(&g_init)) {
      /* 6: set heading: robot was placed facing START_YAW_RAD (roughly is
       * fine; 8 m straights of GPS track correct it while driving) */
      fusion_set_heading(START_YAW_RAD);
    }
    /* T6: heading set and GPS origin known (waypoints need it) */
    bool heading_found = have_fs && fs.status == NAV_RUNNING && fs.have_origin;
    if (heading_found) {
      home_x = fs.x_m;
      home_y = fs.y_m;
      home_set = true;
      go(&g_init, 9);
    }
    break;
  }
  case 9:
    /* 9: init_done */
    return DONE;
  }
  return RUNNING;
}

/* ======================================================================= */
/* Manual mode (HMI Manual tab)                                            */
/* ======================================================================= */
#define MANUAL_MPS 0.10f         /* drive buttons: track speed, m/s        */
#define MANUAL_SPIKE_DUTY 0.5f   /* spike buttons                          */
#define HMI_LINK_TIMEOUT_MS 1000 /* no status request this long = link lost */

/* Set by the HMI (core 0), read here. -1 / 0 / +1. Spike: + = down. */
static volatile int8_t man_l, man_r, man_spike;
static volatile uint16_t man_servo_us; /* 0 = relax */
static int8_t man_spike_now;           /* last direction sent to the module */
static volatile TickType_t hmi_seen;   /* last hmi_mission_status() call */

static bool hmi_link_ok(void) {
  TickType_t t = hmi_seen;
  return t &&
         (xTaskGetTickCount() - t) * portTICK_PERIOD_MS < HMI_LINK_TIMEOUT_MS;
}

static void manual_clear(void) {
  man_l = man_r = man_spike = 0;
  man_spike_now = 0;
}

/* The buttons are momentary: the page sends dir 0 on release. If the
 * browser goes away mid-press that never comes, so a lost link stops all. */
static void manual_tick(void) {
  event(EV_GO); /* no GO in manual: don't keep one for later */
  if (!hmi_link_ok())
    man_l = man_r = man_spike = 0;
  drive(man_l * MANUAL_MPS, man_r * MANUAL_MPS);
  int8_t s = man_spike;
  if (s != man_spike_now) { /* only on a change: clearing faults every tick
                               would defeat the stall guard */
    man_spike_now = s;
    if (s == 0) {
      spike_stop();
    } else {
      spike_clear_faults(); /* a new press may retry after a stall */
      spike_set_duty(s * MANUAL_SPIKE_DUTY);
    }
  }
  if (event(EV_SERVO))
    loadcell_servo_manual(man_servo_us); /* ignored while a job runs */
}

/* Mission back to G_MAIN 20 (entering manual). */
static void mission_reset(void) {
  loadcell_abort();
  opto_window_close();
  spike_stop();
  drive_stop();
  semi_wait = false;
  if (g_main.step != 20)
    go(&g_main, 20);
  if (!init_done)
    go(&g_init, 0); /* its step may have been cut short (spike up) */
}

static void apply_mode(void) {
  op_mode_t m = mode_req;
  if (m == mode)
    return;
  printf("mode: %s -> %s\n", mode_name[mode], mode_name[m]);
  op_mode_t old = mode;
  mode = m;
  if (old == MODE_MANUAL) { /* leaving manual: everything off */
    manual_clear();
    drive_stop();
    spike_stop();
    loadcell_servo_manual(0);
  }
  if (old == MODE_SEMI && semi_wait)
    semi_resume(); /* to auto: carry on */
  if (m == MODE_MANUAL)
    mission_reset();
}

/* ======================================================================= */
/* G_MAIN                                                                  */
/* ======================================================================= */
static void main_tick(void) {
  have_fs = fusion_get_latest(&fs, 0);
  spike_get_latest(&sp);
  apply_mode();

  /* F/G_MAIN:{20} and F/G_INIT:{9} while G_SAFE is in 101 or 102 */
  static bool aborted;
  if (state(EV_ABORT)) {
    if (!aborted) { /* once: stop the dispenser job and the opto window */
      aborted = true;
      loadcell_abort();
      opto_window_close();
    }
    manual_clear(); /* a held button must not drive again after CLEARED */
    spike_stop();
    motor_stop_all();
    if (g_main.step != 20)
      go(&g_main, 20);
    if (g_init.step != 9)
      go(&g_init, 9);
    init_done = true;
    semi_wait = false;
    return;
  }
  aborted = false;

  if (mode == MODE_MANUAL) {
    manual_tick();
    return;
  }

  if (mode == MODE_SEMI) {
    /* at G_MAIN 20 (init done) the acknowledge button is GO */
    if (!semi_wait && g_main.step == 20 && init_done && event(EV_SEMI_ACK))
      xEventGroupSetBits(ev, EV_GO);
    if (semi_wait) {
      drive_stop();
      spike_stop();
      if (!event(EV_SEMI_ACK))
        return;
      semi_resume();
    }
  }
  event(EV_SEMI_ACK); /* an ack while a step runs doesn't count for later */

  switch (g_main.step) {
  case 20:
    if (entered(&g_main)) {
      event(EV_GO);
      /* 20: initialise (G_INIT) */
      battery_save_now(); /* keep the charge count if switched off here */
    }
    if (!init_done) {
      if (init_tick() == DONE)
        init_done = true;
    } else if (event(EV_GO)) {
      go(&g_main, 21); /* go */
    }
    break;

  case 21:
    if (entered(&g_main)) {
      /* 21: navigate to point (G_NAV) */
      /* Robot is stopped here: re-measure the gyro bias (keeps heading and
       * position); G_NAV 30 waits until it is done (~2 s). */
      fusion_request_calibration();
      float x, y;
      if (!next_point(&x, &y)) { /* T21b: no point left -> 24, which goes
                                on to 25 because lastPoint is set */
        last_point = true;
        go(&g_main, 24);
        break;
      }
      /* lastPoint is set by G_NAV S33, as in the chart */
      nav_start(x, y, NAV_AT_POINT_M, NAV_NEAR_M);
      nav_waypoint = true;
    }
    if (nav_tick() == DONE) {
      if (nav_blocked) { /* obstacle on the way / on the point: skip it */
        printf("point %d skipped: blocked\n", point_idx);
        go(&g_main, 24);
      } else {
        go(&g_main, 22); /* atPoint */
      }
    }
    break;

  case 22:
    if (entered(&g_main)) {
      /* 22: ground test (G_SPIKE) */
      spike_chart_start();
    }
    if (spike_chart_tick() == DONE)
      go(&g_main, plantable ? 23 : 24); /* T22a / T22b */
    break;

  case 23:
    if (entered(&g_main)) {
      /* 23: plant & verify (G_SEED) */
      seed_start();
    }
    if (seed_tick() == DONE)
      go(&g_main, 24); /* seedMacroDone */
    break;

  case 24:
    if (entered(&g_main)) {
      /* 24: point done */
    }
    if (seed_fault || last_point || state(EV_POUCH_EMPTY | EV_BATT_LOW))
      go(&g_main, 25); /* T24a */
    else
      go(&g_main, 21); /* T24b */
    break;

  case 25:
    if (entered(&g_main)) {
      /* 25: go home (G_NAV) */
      nav_start(home_x, home_y, NAV_AT_POINT_M, NAV_NEAR_M);
    }
    nav_tick();
    break;
  }
}

static void mission_task(void *arg) {
  (void)arg;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    main_tick();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_MS));
  }
}

/* ======================================================================= */
/* G_SAFE                                                                  */
/* ======================================================================= */
/* ---- G_SAFE monitor list (the parts the existing modules can measure) */
#define W_BATT_LOW 1u
#define W_OPTO 2u /* "opto not in correct steps": stray seeds or beam stuck */
#define W_SEEDS_LOW 4u
#define W_POUCH_EMPTY 8u
static uint32_t warn_now, warn_sent; /* active / already sent in 103 */
static uint32_t warn_hmi;            /* sent in 103, not yet to the HMI
                                        (taskENTER_CRITICAL: both cores) */
static uint32_t opto_stray_seen;     /* stray count already handled */
static bool opto_stray_pending;      /* new stray seeds, not sent yet */

static bool over_for(uint32_t *ms, bool over, uint32_t limit_ms) {
  *ms = over ? *ms + TICK_MS : 0;
  return *ms >= limit_ms;
}

/* Errors (bit = index into err_text). TODO: servo current (no sensor for it
 * on the board). */
enum {
  E_ESTOP,
  E_HMI_ABORT,
  E_MAIN_I,
  E_TILT,
  E_GPS,
  E_DRIVE_I,
  E_SPIKE_I,
  E_SPIKE_SENSE,
  E_SPIKE_LS,
  E_SPIKE_STUCK,
  E_COUNT
};
static const char *const err_text[E_COUNT] = {
    "E-stop: motor power off",
    "HMI abort (operator)",
    "main I alert (INA226)",
    "tilt > 20 deg",
    "GPS unfixed",
    "drives' IS > 5 A for time",
    "spike's IS > 1.6 A for time",
    "spike current sense (INA219)",
    "both spike limit switches",
    "spike stalled on the way up",
};
static volatile uint32_t err_shown; /* errors that sent G_SAFE to 101 (HMI) */

/* Spike IS for G_SAFE. The INA219 measures the DRV8871's supply current;
 * spike.c divides it by |duty| for the winding current, which is only valid
 * at a steady duty >= 10 %. The supply current is read at any duty and is
 * never above the winding current, so a short shows in it at once. */
static float spike_is(const spike_status_t *s) {
  if (!s->sensor_ok)
    return 0.0f;
  float w = s->i_valid ? s->i_motor_filt_a : 0.0f;
  return fmaxf(w, fabsf(s->i_sup_a));
}

static uint32_t check_errors(void) {
  static uint32_t main_ms, drive_ms, gps_ms, spike_ms, ina_ms;
  uint32_t err = 0;
  if (!gpio_get(ESTOP_SENSE_PIN))
    err |= 1u << E_ESTOP;
  if (event(EV_HMI_ABORT))
    err |= 1u << E_HMI_ABORT;
  battery_status_t b;
  battery_get_latest(&b);
  if (over_for(&main_ms, b.sensor_ok && b.current_a > MAIN_I_MAX_A,
               MAIN_I_TIME_MS))
    err |= 1u << E_MAIN_I;
  fusion_state_t f;
  if (fusion_get_latest(&f, 0) && f.status >= NAV_ATTITUDE &&
      (fabsf(f.roll_rad) > TILT_MAX_RAD || fabsf(f.pitch_rad) > TILT_MAX_RAD))
    err |= 1u << E_TILT;
  gps_fix_t g;
  bool fix = gps_get_latest(&g) && g.valid;
  if (over_for(&gps_ms, home_set && !fix, GPS_LOST_MS))
    err |= 1u << E_GPS;
  motor_status_t m;
  bool drive_hi =
      motor_get_latest(&m) && (m.m[MOTOR_PORT].i_motor_filt_a > DRIVE_I_MAX_A ||
                               m.m[MOTOR_STBD].i_motor_filt_a > DRIVE_I_MAX_A);
  if (over_for(&drive_ms, drive_hi, I_TIME_MS))
    err |= 1u << E_DRIVE_I;
  spike_status_t s;
  spike_get_latest(&s);
  if (over_for(&spike_ms, spike_is(&s) > SPIKE_IS_ERR_A, I_TIME_MS))
    err |= 1u << E_SPIKE_I;
  /* INA219 not answering (address strap 0x41?): the spike won't move */
  bool ina_missing = SPIKE_CURRENT_SENSE &&
                     over_for(&ina_ms, !s.sensor_ok, SPIKE_INA_MISSING_MS);
  if (ina_missing || (s.faults & (SPIKE_FAULT_SENSE | SPIKE_FAULT_SATURATED)))
    err |= 1u << E_SPIKE_SENSE;
  if (s.faults & SPIKE_FAULT_LIMITS) /* both LS at once: wiring */
    err |= 1u << E_SPIKE_LS;
  if (spike_stuck)
    err |= 1u << E_SPIKE_STUCK;
  for (int i = 0; i < E_COUNT; i++)
    if (err & (1u << i))
      printf("ERROR %s\n", err_text[i]);
  return err;
}

/* Warnings: battLow = energy left < energy to drive home + reserve.
 * opto = stray seeds or stuck beam. seedsLow / pouchEmpty = pouch weight
 * below 10 % / 2 % of the G_INIT 2 weight (last still reading). TODO: servo
 * current (no sensor). Returns the event bits G_MAIN 24 reads. */
static EventBits_t read_warnings(void) {
  uint32_t w = 0;
  battery_status_t b;
  battery_get_latest(&b);
  fusion_state_t f;
  if (b.sensor_ok && home_set && fusion_get_latest(&f, 0)) {
    float home_m = hypotf(f.x_m - home_x, f.y_m - home_y);
    if (b.energy_wh < (double)(BATT_RESERVE_WH + BATT_WH_PER_M * home_m))
      w |= W_BATT_LOW;
  }
  /* opto: seeds outside a gate opening, or the beam blocked > OPTO_STUCK_MS */
  opto_status_t o;
  opto_get_latest(&o);
  if (o.stray != opto_stray_seen) {
    opto_stray_seen = o.stray;
    opto_stray_pending = true;
  }
  if (opto_stray_pending || o.stuck)
    w |= W_OPTO;
  static float pouch_g = -1.0f; /* last still reading, -1 = none yet */
  float g;
  if (pouch_weight(&g))
    pouch_g = g;
  if (pouch_full_g > 0.0f && pouch_g >= 0.0f) {
    if (pouch_g < POUCH_EMPTY_FRAC * pouch_full_g)
      w |= W_POUCH_EMPTY;
    else if (pouch_g < SEEDS_LOW_FRAC * pouch_full_g)
      w |= W_SEEDS_LOW;
  }
  warn_now = w;
  warn_sent &= w; /* a warning that cleared can be sent again later */
  return ((w & W_BATT_LOW) ? EV_BATT_LOW : 0) |
         ((w & W_POUCH_EMPTY) ? EV_POUCH_EMPTY : 0);
}

static void safe_tick(void) {
  /* warnings for G_MAIN step 24, updated every tick */
  EventBits_t warnings = read_warnings();
  xEventGroupClearBits(ev, EV_BATT_LOW | EV_POUCH_EMPTY);
  xEventGroupSetBits(ev, warnings);

  switch (g_safe.step) {
  case 100: {
    if (entered(&g_safe)) {
      /* 100: monitor errors and warnings
       *   errors:   estop sense, main I alert, tilt > 20 deg, GPS unfixed,
       *             drives' IS > 5 A for time, spike's IS > 1.6 A for time,
       *             00 on both LS
       *   warnings: coulombCount * homeDist < limit = battLow,
       *             pouch weight < 10 % = seedsLow, < 2 % = pouchEmpty,
       *             ina226 servo I > norm, opto not in correct steps */
    }
    uint32_t error = check_errors(); /* T100a: error (monitor list) */
    bool new_warning = (warn_now & ~warn_sent) != 0; /* T100f: warning */
    if (error) {
      err_shown = error; /* listed in the HMI's error pop-up */
      go(&g_safe, 101);
    } else if (new_warning) {
      go(&g_safe, 103);
    }
    break;
  }
  case 101: {
    if (entered(&g_safe)) {
      /* 101: F/G_INIT:{9}; buzz on; F/G_MAIN:{20} */
      gpio_put(BUZZER_PIN, 1);
      event(EV_FOUND); /* forget an old press */
      xEventGroupSetBits(ev, EV_ABORT);
    }
    bool found = event(EV_FOUND); /* T101: HMI "found" */
    if (found)
      go(&g_safe, 102);
    break;
  }
  case 102: {
    if (entered(&g_safe)) {
      /* 102: F/G_INIT:{9}; buzz off; F/G_MAIN:{20} */
      gpio_put(BUZZER_PIN, 0);
      event(EV_CLEARED); /* forget an old press */
    }
    bool cleared = event(EV_CLEARED); /* T102: HMI "cleared" */
    if (cleared) {
      spike_stuck = false; /* operator cleared it */
      spike_clear_faults();
      xEventGroupClearBits(ev, EV_ABORT);
      err_shown = 0;
      go(&g_safe, 100);
    }
    break;
  }
  case 103:
    if (entered(&g_safe)) {
      /* 103: send warning text at log time */
      uint32_t w = warn_now & ~warn_sent;
      if (w & W_BATT_LOW)
        printf("WARNING battLow\n");
      if (w & W_SEEDS_LOW)
        printf("WARNING seedsLow\n");
      if (w & W_POUCH_EMPTY)
        printf("WARNING pouchEmpty\n");
      if (w & W_OPTO) {
        printf("WARNING opto not in correct steps\n");
        opto_stray_pending = false;
      }
      warn_sent |= w;
      taskENTER_CRITICAL();
      warn_hmi |= w; /* to the HMI's warning log */
      taskEXIT_CRITICAL();
    }
    go(&g_safe, 100); /* 1 */
    break;
  }
}

static void estop_irq_setup(void);

static void safe_task(void *arg) {
  (void)arg;
  estop_irq_setup(); /* from this task, so the interrupt runs on core 1 */
  for (;;) {
    ulTaskNotifyTake(pdTRUE,
                     pdMS_TO_TICKS(TICK_MS)); /* 20 ms, or now on e-stop */
    safe_tick();
  }
}

// write the isrs inside here, dont define them in a different file
/* ---- interrupts --------------------------------------------------------- */
void estop_isr(void) {
  if (!safe_handle)
    return; /* seedoomba_start() not called yet */
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(safe_handle, &woken);
  portYIELD_FROM_ISR(woken);
}

/* GPIO interrupt on GP11 falling (motor power lost): wake G_SAFE now
 * instead of at the next 20 ms tick. */
static void estop_gpio_irq(void) {
  uint32_t e = gpio_get_irq_event_mask(ESTOP_SENSE_PIN);
  if (!(e & GPIO_IRQ_EDGE_FALL))
    return;
  gpio_acknowledge_irq(ESTOP_SENSE_PIN, e);
  estop_isr();
}

static void estop_irq_setup(void) {
  gpio_add_raw_irq_handler_masked(1u << ESTOP_SENSE_PIN, estop_gpio_irq);
  gpio_set_irq_enabled(ESTOP_SENSE_PIN, GPIO_IRQ_EDGE_FALL, true);
  irq_set_enabled(IO_IRQ_BANK0, true);
}

/* The spike limit switches are read and debounced by the spike module
 * (20 ms poll; a press acts at once), so there is no limit switch ISR. */

/* ---- HMI commands ------------------------------------------------------
 * Overrides the weak default in hmi_server.c. Runs in the hmi task on
 * core 0, so it only sets event bits / variables, or calls thread-safe
 * module APIs. Commands from the page (web/seedoomba_hmi.html):
 *   go, found, cleared, abort, rechargedReset, tare, semiAck
 *   mode      {"value":"auto"|"semi"|"manual"}
 *   drive     {"side":"L"|"R","dir":-1|0|1}      manual only
 *   spike     {"dir":"up"|"down"|"stop"}         manual only
 *   servo     {"action":"open"|"close"}          manual only
 *   calibrate {"grams":g}                        manual only */
void hmi_mission_command(const char *cmd, const char *json, size_t len);

/* Number value of "key" in a flat JSON object (hmi_json_str only does
 * strings). false if missing or not a number. */
static bool json_num(const char *j, size_t len, const char *key, float *out) {
  char pat[24];
  int pl = snprintf(pat, sizeof pat, "\"%s\"", key);
  if (pl <= 0 || (size_t)pl >= sizeof pat)
    return false;
  for (size_t i = 0; i + (size_t)pl <= len; i++) {
    if (memcmp(j + i, pat, (size_t)pl) != 0)
      continue;
    size_t k = i + (size_t)pl;
    while (k < len && (j[k] == ' ' || j[k] == ':'))
      k++;
    char num[24];
    size_t o = 0;
    while (k < len && o + 1 < sizeof num &&
           (isdigit((unsigned char)j[k]) || j[k] == '-' || j[k] == '+' ||
            j[k] == '.' || j[k] == 'e' || j[k] == 'E'))
      num[o++] = j[k++];
    num[o] = 0;
    char *end;
    float v = strtof(num, &end);
    if (o == 0 || end == num || !isfinite(v))
      return false;
    *out = v;
    return true;
  }
  return false;
}

/* String value of "key", "" if missing (same parse as hmi_json_str, which
 * lives in the app library: the test firmwares link the mission without
 * it). */
static void json_s(const char *j, size_t len, const char *key, char *out,
                   size_t n) {
  out[0] = 0;
  char pat[24];
  int pl = snprintf(pat, sizeof pat, "\"%s\"", key);
  if (pl <= 0 || (size_t)pl >= sizeof pat || n == 0)
    return;
  for (size_t i = 0; i + (size_t)pl <= len; i++) {
    if (memcmp(j + i, pat, (size_t)pl) != 0)
      continue;
    size_t k = i + (size_t)pl;
    while (k < len && (j[k] == ' ' || j[k] == ':'))
      k++;
    if (k >= len || j[k] != '"')
      return;
    k++;
    size_t o = 0;
    while (k < len && j[k] != '"' && o + 1 < n)
      out[o++] = j[k++];
    out[o] = 0;
    if (k >= len || j[k] != '"')
      out[0] = 0; /* too long or unterminated */
    return;
  }
}

/* Manual tab "Set known": a known weight lies on the (tared) hopper. The
 * tare point becomes 0 g and the span is scaled so the net reading equals
 * the known weight. RAM only: the line printed goes into loadcell_cal.h. */
static void loadcell_span_cal(float grams) {
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  if (!(grams > 0.0f) || !lc.stable || !lc.in_range || lc.sensor_fault ||
      fabsf(lc.mean_g) < 5.0f || lc.g_per_v == 0.0f) {
    printf("loadcell cal: needs a still, in-range reading of >= 5 g "
           "(tare first, then put the known weight on)\n");
    return;
  }
  float g_per_v = lc.g_per_v * grams / lc.mean_g;
  float zero_v = lc.zero_v + lc.tare_g / lc.g_per_v; /* the tare point */
  if (g_per_v * lc.g_per_v <= 0.0f) {
    printf("loadcell cal: reading has the wrong sign, ignored\n");
    return;
  }
  loadcell_set_cal(zero_v, g_per_v);
  printf("loadcell cal (%.1f g): LOADCELL_CAL_ZERO_V %.4ff, "
         "LOADCELL_CAL_G_PER_V %.1ff  <- RAM only, put these in "
         "loadcell_cal.h\n",
         (double)grams, (double)zero_v, (double)g_per_v);
}

static int8_t dir_of(float v) { return v > 0.5f ? 1 : v < -0.5f ? -1 : 0; }

void hmi_mission_command(const char *cmd, const char *json, size_t len) {
  if (!ev)
    return; /* seedoomba_start() not called yet */
  char v[12];
  float f;
  bool manual = mode_req == MODE_MANUAL;
  if (strcmp(cmd, "go") == 0)
    xEventGroupSetBits(ev, EV_GO);
  else if (strcmp(cmd, "found") == 0)
    xEventGroupSetBits(ev, EV_FOUND);
  else if (strcmp(cmd, "cleared") == 0)
    xEventGroupSetBits(ev, EV_CLEARED);
  else if (strcmp(cmd, "abort") == 0)
    xEventGroupSetBits(ev, EV_HMI_ABORT); /* hmi already stopped the motors */
  else if (strcmp(cmd, "rechargedReset") == 0)
    battery_set_full();
  else if (strcmp(cmd, "tare") == 0)
    loadcell_tare();
  else if (strcmp(cmd, "semiAck") == 0)
    xEventGroupSetBits(ev, EV_SEMI_ACK);
  else if (strcmp(cmd, "mode") == 0) {
    json_s(json, len, "value", v, sizeof v);
    if (strcmp(v, "auto") == 0)
      mode_req = MODE_AUTO;
    else if (strcmp(v, "semi") == 0)
      mode_req = MODE_SEMI;
    else if (strcmp(v, "manual") == 0)
      mode_req = MODE_MANUAL;
  } else if (strcmp(cmd, "drive") == 0) {
    json_s(json, len, "side", v, sizeof v);
    int8_t d = (manual && json_num(json, len, "dir", &f)) ? dir_of(f) : 0;
    if (v[0] == 'L')
      man_l = d; /* port */
    else if (v[0] == 'R')
      man_r = d; /* starboard */
  } else if (strcmp(cmd, "spike") == 0) {
    json_s(json, len, "dir", v, sizeof v);
    man_spike = !manual                  ? 0
                : strcmp(v, "down") == 0 ? 1 /* + duty = down */
                : strcmp(v, "up") == 0   ? -1
                                         : 0;
  } else if (strcmp(cmd, "servo") == 0) {
    json_s(json, len, "action", v, sizeof v);
    if (manual && (strcmp(v, "open") == 0 || strcmp(v, "close") == 0)) {
      man_servo_us = strcmp(v, "open") == 0 ? LOADCELL_SERVO_DROP_US
                                            : LOADCELL_SERVO_LOAD_US;
      xEventGroupSetBits(ev, EV_SERVO);
    }
  } else if (strcmp(cmd, "calibrate") == 0) {
    if (manual && json_num(json, len, "grams", &f))
      loadcell_span_cal(f);
    else
      printf("loadcell cal: Manual tab only\n");
  } else
    printf("mission: HMI '%s' not handled\n", cmd);
}

/* ---- HMI status --------------------------------------------------------
 * Overrides the weak default in hmi_server.c: frames the page merges into
 * its state (applyStatus). Each frame < 512 bytes. Runs on core 0: reads
 * this file's ints/bools as they are (one may be a tick old) and the
 * modules through their thread-safe getters. */
size_t hmi_mission_status(int part, char *buf, size_t cap);

#define TF(b) ((b) ? "true" : "false")
static double fin(float v) { return isfinite(v) ? (double)v : 0.0; }

static size_t fmt_done(int r, size_t cap) {
  return (r < 0 || (size_t)r >= cap) ? 0 : (size_t)r;
}

static size_t status_charts(char *buf, size_t cap) {
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  spike_status_t s;
  spike_get_latest(&s);
  opto_status_t o;
  opto_get_latest(&o);
  int open_d = abs((int)lc.servo_us - (int)LOADCELL_SERVO_DROP_US);
  int load_d = abs((int)lc.servo_us - (int)LOADCELL_SERVO_LOAD_US);
  const chart_t *sc = semi_chart;
  char key[8] = "";
  if (sc) /* "G_SPIKE" -> "spike", the page's chart key */
    for (int i = 0; i < 7 && sc->name[2 + i]; i++)
      key[i] = (char)tolower((unsigned char)sc->name[2 + i]);
  int r = snprintf(
      buf, cap,
      "{\"charts\":{\"main\":%d,\"init\":%d,\"nav\":%d,\"tilt\":%d,"
      "\"spike\":%d,\"seed\":%d,\"safe\":%d},"
      "\"flags\":{\"plantable\":%s,\"seedFault\":%s,\"lastPoint\":%s,"
      "\"tiltAlarm\":%s,\"initDone\":%s,\"motorPower\":%s,\"lsUp\":%s,"
      "\"lsDown\":%s,\"opto\":%s,\"servoOpen\":%s},"
      "\"mode\":\"%s\",\"semi\":{\"chart\":\"%s\",\"step\":%d,\"wait\":%s}}",
      g_main.step, g_init.step, g_nav.step, g_tilt.step, g_spike.step,
      g_seed.step, g_safe.step, TF(plantable), TF(seed_fault), TF(last_point),
      TF(g_tilt.step == 71), TF(init_done), TF(gpio_get(ESTOP_SENSE_PIN)),
      TF(s.limit_up), TF(s.limit_down), TF(o.blocked),
      TF(lc.servo_us && open_d < load_d), mode_name[mode], key,
      sc ? sc->step : 0, TF(mode == MODE_SEMI && semi_wait));
  return fmt_done(r, cap);
}

static size_t status_vals(char *buf, size_t cap) {
  battery_status_t b;
  battery_get_latest(&b);
  spike_status_t s;
  spike_get_latest(&s);
  loadcell_status_t lc;
  loadcell_get_latest(&lc);
  motor_status_t m;
  float isl = 0.0f, isr = 0.0f;
  if (motor_get_latest(&m)) {
    isl = m.m[MOTOR_PORT].i_motor_filt_a;
    isr = m.m[MOTOR_STBD].i_motor_filt_a;
  }
  int us[ULTRASONIC_COUNT] = {400, 400, 400}; /* cm; 400 = nothing seen */
  ultrasonic_reading_t u;
  if (ultrasonic_get_latest(&u, 0))
    for (int i = 0; i < ULTRASONIC_COUNT; i++)
      if (u.ch[i].filtered_valid)
        us[i] = (u.ch[i].filtered_mm + 5) / 10;
  gps_fix_t g;
  bool fix = gps_get_latest(&g);
  float pouch = 0.0f, pg;
  if (pouch_full_g > 0.0f && pouch_weight(&pg))
    pouch = fmaxf(0.0f, 100.0f * pg / pouch_full_g);
  double used_mah =
      b.sensor_ok ? 1000.0 * (BATTERY_CAPACITY_AH - b.charge_ah) : 0.0;
  int r = snprintf(
      buf, cap,
      "{\"vals\":{\"battV\":%.2f,\"battPct\":%.0f,\"coulomb\":%.0f,"
      "\"pouchPct\":%.0f,\"tempC\":%.1f,\"driveIS\":%.2f,\"spikeIS\":%.2f,"
      "\"isL\":%.2f,\"isR\":%.2f,\"weight\":%.1f,\"usF\":%d,\"usP\":%d,"
      "\"usS\":%d,\"gpsFix\":%d,\"gpsSats\":%u,\"point\":%d}}",
      fin(b.bus_v), fin(100.0f * b.soc), used_mah, (double)pouch, fin(s.temp_c),
      fin(fmaxf(isl, isr)), (double)spike_is(&s), fin(isl), fin(isr),
      fin(lc.mean_g), us[ULTRASONIC_FRONT], us[ULTRASONIC_P], us[ULTRASONIC_S],
      fix && g.valid, fix ? (unsigned)g.num_sats : 0u, point_idx);
  return fmt_done(r, cap);
}

static size_t status_errors(char *buf, size_t cap) {
  uint32_t e = g_safe.step >= 101 ? err_shown : 0;
  size_t n = 0;
  int r = snprintf(buf, cap, "{\"errors\":[");
  if (r < 0 || (size_t)r >= cap)
    return 0;
  n = (size_t)r;
  for (int i = 0; i < E_COUNT; i++) {
    if (!(e & (1u << i)))
      continue;
    r = snprintf(buf + n, cap - n, "%s\"%s\"", n > 11 ? "," : "", err_text[i]);
    if (r < 0 || (size_t)r >= cap - n - 3)
      break; /* full: show what fits */
    n += (size_t)r;
  }
  r = snprintf(buf + n, cap - n, "]}");
  return fmt_done(r, cap - n) ? n + (size_t)r : 0;
}

/* One warning per frame, each sent once (the page logs every one it gets). */
static size_t status_warning(char *buf, size_t cap) {
  static const struct {
    uint32_t bit;
    const char *type, *msg;
  } wt[] = {
      {W_BATT_LOW, "battLow", "energy left is near what it takes to get home"},
      {W_SEEDS_LOW, "seedsLow", "pouch below 10 % of its start weight"},
      {W_POUCH_EMPTY, "pouchEmpty", "pouch below 2 %: going home"},
      {W_OPTO, "opto", "seeds outside a gate opening, or the beam is blocked"},
  };
  taskENTER_CRITICAL();
  uint32_t w = warn_hmi;
  for (unsigned i = 0; i < sizeof wt / sizeof wt[0]; i++) {
    if (w & wt[i].bit) {
      warn_hmi &= ~wt[i].bit;
      taskEXIT_CRITICAL();
      int r =
          snprintf(buf, cap, "{\"warning\":{\"type\":\"%s\",\"msg\":\"%s\"}}",
                   wt[i].type, wt[i].msg);
      return fmt_done(r, cap);
    }
  }
  taskEXIT_CRITICAL();
  return 0;
}

size_t hmi_mission_status(int part, char *buf, size_t cap) {
  if (!ev)
    return 0; /* seedoomba_start() not called yet */
  switch (part) {
  case 0:
    hmi_seen = xTaskGetTickCount(); /* a browser is connected */
    return status_charts(buf, cap);
  case 1:
    return status_vals(buf, cap);
  case 2:
    return status_errors(buf, cap);
  case 3:
    return status_warning(buf, cap);
  default:
    return 0;
  }
}

/* ---- start ------------------------------------------------------------- */
#define CORE_CONTROL ((UBaseType_t)1u << 1)

void seedoomba_start(void) {
  gpio_init(ESTOP_SENSE_PIN); /* input; the divider sets the level */
  gpio_set_dir(ESTOP_SENSE_PIN, GPIO_IN);
  gpio_disable_pulls(ESTOP_SENSE_PIN);
  gpio_init(BUZZER_PIN); /* output, off */
  gpio_set_dir(BUZZER_PIN, GPIO_OUT);
  gpio_put(BUZZER_PIN, 0);
  ev = xEventGroupCreate();
  xTaskCreateAffinitySet(safe_task, "safe", 1024, NULL, 4, CORE_CONTROL,
                         &safe_handle);
  xTaskCreateAffinitySet(mission_task, "mission", 2048, NULL, 2, CORE_CONTROL,
                         NULL);

  const char *drivers[] = {"motor",   "imu",  "ultrasonic", "gps",     "fusion",
                           "battery", "opto", "spike",      "loadcell"};
  for (unsigned i = 0; i < sizeof drivers / sizeof drivers[0]; i++) {
    TaskHandle_t h = xTaskGetHandle(drivers[i]);
    if (h)
      vTaskCoreAffinitySet(h, CORE_CONTROL);
  }
}