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
#include "event_groups.h"
#include "task.h"
#include <stdio.h>

#define TICK_MS 20
#define GATE_T_MS 400

/* ---- events from interrupts and other tasks ------------------------- */
#define EV_LS_DOWN (1u << 0)       /* set by spike_ls_isr(true)        */
#define EV_LS_UP (1u << 1)         /* set by spike_ls_isr(false)       */
#define EV_SPIKE_IS_HIGH (1u << 2) /* set by the spike IS monitor      */
#define EV_GO (1u << 3)            /* set by the start input           */
#define EV_BATT_LOW (1u << 8)      /* set by G_SAFE                    */
#define EV_POUCH_EMPTY (1u << 9)   /* set by G_SAFE                    */
#define EV_ABORT (1u << 20)        /* set by G_SAFE while an error is active */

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
} chart_t;

static void go(chart_t *c, int step) {
  c->step = step;
  c->entry = true;
  c->since = xTaskGetTickCount();
  printf("%s:%d\n", c->name, step);
}

static bool entered(chart_t *c) {
  bool e = c->entry;
  c->entry = false;
  return e;
}

static uint32_t time_in_step_ms(const chart_t *c) {
  return (xTaskGetTickCount() - c->since) * portTICK_PERIOD_MS;
}

static chart_t g_main = {"G_MAIN", 20, true, 0};
static chart_t g_init = {"G_INIT", 0, true, 0};
static chart_t g_nav = {"G_NAV", 30, true, 0};
static chart_t g_tilt = {"G_TILT", 70, true, 0};
static chart_t g_spike = {"G_SPIKE", 40, true, 0};
static chart_t g_seed = {"G_SEED", 50, true, 0};
static chart_t g_safe = {"G_SAFE", 100, true, 0};

/* values passed between charts */
static bool init_done, plantable, seed_fault, last_point;
static int n;

/* ======================================================================= */
/* G_TILT - parallel to G_NAV. Returns true while G_NAV is frozen.         */
/* ======================================================================= */
static bool tilt_tick(void) {
  switch (g_tilt.step) {
  case 70:
    if (entered(&g_tilt)) {
      /* 70: monitor tilt rate (small slope change ok) */
    }
    bool tilt_rate_high = false; /* TODO T70: |dtheta/dt| > dtheta_max */
    if (tilt_rate_high)
      go(&g_tilt, 71);
    return false;

  case 71:
    if (entered(&g_tilt)) {
      /* 71: tiltAlarm:=1; drives stop; F/G_NAV:{} */
    }
    bool settled = false; /* TODO T71: |dtheta/dt| < dtheta_ok for t_settle */
    if (settled)
      go(&g_tilt, 72);
    return true;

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
static void nav_start(void) /* TODO: pass the target point */
{
  go(&g_nav, 30);
  go(&g_tilt, 70);
}

static run_t nav_tick(void) {
  if (tilt_tick())
    return RUNNING; /* G_TILT has frozen G_NAV */

  switch (g_nav.step) {
  case 30:
    if (entered(&g_nav)) {
      /* E30: n:=0; seedFault:=0; plantable:=0; point # in grid? */
    }
    /* E30: turn towards next point */
    bool turn_ok = false; /* TODO T30: IMU: turn ok */
    if (turn_ok)
      go(&g_nav, 31);
    break;

  case 31:
    if (entered(&g_nav)) {
    }
    /* 31: Drive: ramp drives up till max */
    bool near_point = false; /* TODO T31: d < x m from point */
    if (near_point)
      go(&g_nav, 32);
    break;

  case 32:
    if (entered(&g_nav)) {
    }
    /* 32: Drive: ramp down */
    bool at_point = false; /* TODO T32: GPS: at point */
    if (at_point)
      go(&g_nav, 33);
    break;

  case 33:
    /* S33: at last point? yes => lastPoint:=1, else lastPoint:=0; atPoint:=1 */
    return DONE;
  }

  /* Obstacle reaction (ultrasonic P / F / S, 1 = obstacle), every tick:
   *   P F S                P F S
   *   0 0 0  FWD           1 0 0  FWD
   *   0 0 1  FWD           1 0 1  FWD
   *   0 1 0  turn P or S   1 1 0  turn S
   *   0 1 1  turn P        1 1 1  back up      */
  return RUNNING;
}

/* ======================================================================= */
/* G_SPIKE -> plantable                                                    */
/* ======================================================================= */
static void spike_start(void) {
  plantable = false;
  n = 0;
  go(&g_spike, 40);
}

static run_t spike_tick(void) {
  switch (g_spike.step) {
  case 40:
    if (entered(&g_spike)) {
      event(EV_LS_DOWN | EV_SPIKE_IS_HIGH); /* forget old events */
      /* E40: enable IS monitor; spike down */
    }
    if (event(EV_LS_DOWN))
      go(&g_spike, 41); /* TE40a: LS_down */
    else if (event(EV_SPIKE_IS_HIGH))
      go(&g_spike, 44); /* TE40h: IS high */
    break;

  case 41:
    if (entered(&g_spike)) {
      /* 41: temp check, log T */
    }
    bool t_read = false; /* TODO T41: t_read T */
    if (t_read)
      go(&g_spike, 42);
    break;

  case 42:
    if (entered(&g_spike)) {
      event(EV_LS_UP);
      /* 42: spike up */
    }
    if (event(EV_LS_UP)) {     /* up_LS */
      bool t_in_range = false; /* TODO T42a / T42b: T in range */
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
      event(EV_LS_UP);
      /* 44: spike up; n:=n+1 */
      n++;
    }
    if (event(EV_LS_UP))
      go(&g_spike, 45); /* up_LS */
    break;

  case 45:
    if (entered(&g_spike)) {
      /* 45: move a bit */
      nav_start();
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

static run_t seed_tick(void) {
  switch (g_seed.step) {
  case 50:
    if (entered(&g_seed)) {
      /* E50: check weight; FWD offset dist */
      nav_start();
    }
    if (nav_tick() == DONE)
      go(&g_seed, 51); /* offset_dist_reached */
    break;

  case 51:
    if (entered(&g_seed)) {
      /* 51: open gate; opto */
    }
    if (time_in_step_ms(&g_seed) >= GATE_T_MS)
      go(&g_seed, 52); /* gate_t */
    break;

  case 52:
    if (entered(&g_seed)) {
      /* 52: check weight */
    }
    bool seeds = false; /* TODO T52a / T52f: seeds */
    go(&g_seed, seeds ? 59 : 53);
    break;

  case 53:
    if (entered(&g_seed)) {
      /* 53: open gate; opto (no seeds dispensed) */
    }
    if (time_in_step_ms(&g_seed) >= GATE_T_MS)
      go(&g_seed, 54); /* gate_t */
    break;

  case 54:
    if (entered(&g_seed)) {
      /* 54: check weight */
    }
    bool seeds2 = false; /* TODO T54b / T54f: seeds */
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
  switch (g_init.step) {
  case 0: {
    if (entered(&g_init)) {
      /* 0: battery voltage check */
    }
    bool batt_ok = false; /* TODO T0: U > 12.8 V */
    if (batt_ok)
      go(&g_init, 1);
    break;
  }
  case 1: {
    if (entered(&g_init)) {
      /* 1: coulombCount=0 */
    }
    bool batt_reset = false; /* TODO T1: batt_reset */
    if (batt_reset)
      go(&g_init, 2);
    break;
  }
  case 2: {
    if (entered(&g_init)) {
      /* 2: read pouch weight */
    }
    bool pouch_ok = false; /* TODO T2: weight > 0.5 kg */
    if (pouch_ok)
      go(&g_init, 3);
    break;
  }
  case 3: {
    if (entered(&g_init)) {
      /* 3: init + cal IMU */
    }
    bool imu_ok = false; /* TODO T3: imu_ok */
    if (imu_ok)
      go(&g_init, 4);
    break;
  }
  case 4:
    if (entered(&g_init)) {
      event(EV_LS_UP);
      /* 4: spike up */
    }
    if (event(EV_LS_UP))
      go(&g_init, 5); /* T4: LS_up */
    break;

  case 5: {
    if (entered(&g_init)) {
      /* 5: move x dist */
    }
    bool moved = false; /* TODO T5: x dist moved */
    if (moved)
      go(&g_init, 6);
    break;
  }
  case 6: {
    if (entered(&g_init)) {
      /* 6: find heading */
    }
    bool heading_found = false; /* TODO T6: heading found */
    if (heading_found)
      go(&g_init, 9);
    break;
  }
  case 9:
    /* 9: init_done */
    return DONE;
  }
  return RUNNING;
}

/* ======================================================================= */
/* G_MAIN                                                                  */
/* ======================================================================= */
static void main_tick(void) {
  /* F/G_MAIN:{20} and F/G_INIT:{9} while G_SAFE is in 101 or 102 */
  if (state(EV_ABORT)) {
    if (g_main.step != 20)
      go(&g_main, 20);
    if (g_init.step != 9)
      go(&g_init, 9);
    init_done = true;
    return;
  }

  switch (g_main.step) {
  case 20:
    if (entered(&g_main)) {
      event(EV_GO);
      /* 20: initialise (G_INIT) */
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
      nav_start();
    }
    if (nav_tick() == DONE)
      go(&g_main, 22); /* atPoint */
    break;

  case 22:
    if (entered(&g_main)) {
      /* 22: ground test (G_SPIKE) */
      spike_start();
    }
    if (spike_tick() == DONE)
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
      nav_start();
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
static void safe_tick(void) {
  /* warnings for G_MAIN step 24, updated every tick */
  EventBits_t warnings = 0; /* TODO: EV_BATT_LOW | EV_POUCH_EMPTY */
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
    bool error = false;       /* TODO T100a: error */
    bool new_warning = false; /* TODO T100f: warning */
    if (error)
      go(&g_safe, 101);
    else if (new_warning)
      go(&g_safe, 103);
    break;
  }
  case 101: {
    if (entered(&g_safe)) {
      /* 101: F/G_INIT:{9}; buzz on; F/G_MAIN:{20} */
      xEventGroupSetBits(ev, EV_ABORT);
    }
    bool found = false; /* TODO T101: found SeeDoomBa */
    if (found)
      go(&g_safe, 102);
    break;
  }
  case 102: {
    if (entered(&g_safe)) {
      /* 102: F/G_INIT:{9}; buzz off; F/G_MAIN:{20} */
    }
    bool cleared = false; /* TODO T102: cleared */
    if (cleared) {
      xEventGroupClearBits(ev, EV_ABORT);
      go(&g_safe, 100);
    }
    break;
  }
  case 103:
    if (entered(&g_safe)) {
      /* 103: send warning text at log time */
    }
    go(&g_safe, 100); /* 1 */
    break;
  }
}

static void safe_task(void *arg) {
  (void)arg;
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

void spike_ls_isr(bool down) {
  if (!ev)
    return; /* seedoomba_start() not called yet */
  BaseType_t woken = pdFALSE;
  xEventGroupSetBitsFromISR(ev, down ? EV_LS_DOWN : EV_LS_UP, &woken);
  portYIELD_FROM_ISR(woken);
}

/* ---- start ------------------------------------------------------------- */
#define CORE_CONTROL ((UBaseType_t)1u << 1)

void seedoomba_start(void) {
  ev = xEventGroupCreate();
  xTaskCreateAffinitySet(safe_task, "safe", 1024, NULL, 4, CORE_CONTROL,
                         &safe_handle);
  xTaskCreateAffinitySet(mission_task, "mission", 2048, NULL, 2, CORE_CONTROL,
                         NULL);

  const char *drivers[] = {"motor", "imu", "ultrasonic", "gps", "fusion"};
  for (unsigned i = 0; i < sizeof drivers / sizeof drivers[0]; i++) {
    TaskHandle_t h = xTaskGetHandle(drivers[i]);
    if (h)
      vTaskCoreAffinitySet(h, CORE_CONTROL);
  }
}