/*
 * loadcell_calc.h - pure C part of the load cell / seed counter (no Pico,
 * no FreeRTOS), so it can be tested on the host.
 *
 *  - lc_window_t: last N weight samples -> mean, sd, drift (stability test)
 *  - lc_count_seeds(): weight change -> whole number of seeds
 *  - lc_disp_t: dispense state machine. One "stroke" = servo to DROP, back
 *    to LOAD, let it settle, weigh. Strokes repeat until the wanted number of
 *    seeds has left the hopper, or the hopper looks empty, or it gives up.
 *
 * Counting is differential: the weight just before and just after a stroke
 * at the same stop is compared, so zero drift, robot tilt and the hopper's
 * own weight cancel out.
 */
#ifndef LOADCELL_CALC_H
#define LOADCELL_CALC_H

#include <stdbool.h>
#include <stdint.h>

/* ------------------------------------------------------------- window -- */

#define LC_WIN_MAX 64

typedef struct {
    float    buf[LC_WIN_MAX];
    uint16_t len;     /* window length in use (<= LC_WIN_MAX) */
    uint16_t n;       /* samples held (<= len) */
    uint16_t head;    /* next write index */
    uint32_t total;   /* samples pushed since init (never reset) */
} lc_window_t;

void lc_window_init(lc_window_t *w, uint16_t len);
void lc_window_clear(lc_window_t *w);          /* drop samples, keep total */
void lc_window_push(lc_window_t *w, float x);
bool lc_window_full(const lc_window_t *w);
/* drift = mean(newer half) - mean(older half). Needs n >= 2. */
void lc_window_stats(const lc_window_t *w, float *mean, float *sd, float *drift);

typedef struct {
    float sd_max_g;     /* sample sd over the window */
    float drift_max_g;  /* |newer half mean - older half mean| */
} lc_stable_cfg_t;

/* true if the window is full and still. *mean = window mean (always set if n > 0). */
bool lc_is_stable(const lc_window_t *w, const lc_stable_cfg_t *c, float *mean);

/* ------------------------------------------------------------ counting -- */

/* Seeds in a weight change: round(delta / seed). *resid = delta/seed - n
 * (|resid| near 0.5 = can't tell n from n+1). Negative counts are returned
 * as they are (weight went up). */
int lc_count_seeds(float delta_g, float seed_g, float *resid);

/* ------------------------------------------------------ state machine -- */

typedef enum {
    LC_SERVO_REST = 0,  /* hold LOAD or relax (no pulses), task decides */
    LC_SERVO_LOAD,      /* drive to the fill position */
    LC_SERVO_DROP,      /* drive to the release position */
} lc_servo_cmd_t;

typedef enum {
    LC_DISP_IDLE = 0,
    LC_DISP_WAIT_W0,    /* waiting for a still reading before the first stroke */
    LC_DISP_DROP,       /* servo at DROP */
    LC_DISP_RETURN,     /* servo back to LOAD */
    LC_DISP_SETTLE,     /* fixed wait for the bounce to die down */
    LC_DISP_WAIT_W1,    /* waiting for a still reading after the stroke */
} lc_disp_state_t;

typedef enum {
    LC_RES_NONE = 0,     /* nothing run yet */
    LC_RES_BUSY,         /* job running */
    LC_RES_DONE,         /* counted == target */
    LC_RES_OVERDOSE,     /* counted > target (last stroke dropped extra) */
    LC_RES_EMPTY,        /* max_empty strokes in a row gave 0 seeds */
    LC_RES_UNSTABLE,     /* no still reading within stable_timeout_ms */
    LC_RES_MAX_STROKES,  /* gave up after target + extra_strokes */
    LC_RES_ABORTED,      /* lc_disp_abort() */
    LC_RES_SENSOR,       /* lc_disp_fail(): ADC error / out of range */
    LC_RES_STROKES_DONE, /* fixed-stroke test run finished */
} lc_result_t;

const char *lc_result_name(lc_result_t r);
const char *lc_state_name(lc_disp_state_t s);

typedef struct {
    float    seed_g;             /* mean mass of one seed */
    float    sign;               /* +1: seeds leave the cell (hopper on it): delta = w0 - w1
                                    -1: seeds land on the cell (catch cup):   delta = w1 - w0 */
    float    count_tol;          /* |resid| above this = ambiguous stroke (counted anyway) */
    uint32_t drop_ms;            /* time at DROP (servo travel + seeds falling out) */
    uint32_t return_ms;          /* time to drive back to LOAD */
    uint32_t settle_ms;          /* wait after the return before weighing */
    uint32_t stable_timeout_ms;  /* max wait for a still reading */
    uint16_t max_empty;          /* this many 0-seed strokes in a row -> EMPTY */
    uint16_t extra_strokes;      /* max strokes = target + extra_strokes */
    bool     learn;              /* refine seed_g from clean 1-seed strokes */
    float    learn_gain;         /* 0..1 per clean stroke */
    float    learn_limit;        /* seed_g kept within (1 +- limit) * configured value */
    lc_stable_cfg_t stable;
} lc_disp_cfg_t;

/* Sensible defaults for a 50 Hz sample rate (window 25 = 0.5 s). */
void lc_disp_default_cfg(lc_disp_cfg_t *c, float seed_g);

typedef struct {
    lc_disp_cfg_t cfg;
    float    seed_g_set;     /* seed_g as configured (learning limit centre) */
    lc_disp_state_t state;
    lc_result_t result;
    bool     fixed_strokes;  /* test mode: run exactly max_strokes, no target/empty stop */
    uint16_t target;
    uint16_t max_strokes;
    uint16_t counted;
    uint16_t strokes;
    uint16_t empty_run;
    uint16_t ambiguous;
    uint32_t t_state_ms;
    uint32_t win_mark;       /* window total when the current wait started */
    float    w0, w1;
    float    last_delta_g;
    float    last_resid;
    int      last_n;
    bool     stroke_event;   /* a stroke was weighed (until lc_disp_clear_events) */
    bool     job_event;      /* a job ended (until lc_disp_clear_events) */
} lc_disp_t;

void lc_disp_init(lc_disp_t *d, const lc_disp_cfg_t *cfg);
void lc_disp_set_seed_mass(lc_disp_t *d, float seed_g);
bool lc_disp_busy(const lc_disp_t *d);
/* Start a job: dispense n seeds (n >= 1). false if busy. */
bool lc_disp_start(lc_disp_t *d, uint16_t n, uint32_t now_ms);
/* Test job: exactly n strokes, each one weighed and counted. */
bool lc_disp_start_strokes(lc_disp_t *d, uint16_t n, uint32_t now_ms);
void lc_disp_abort(lc_disp_t *d);
void lc_disp_fail(lc_disp_t *d, lc_result_t why);
/* Clear stroke_event / job_event. Call once per tick before anything that
 * can end a job (abort, fail, step), check the flags after. */
void lc_disp_clear_events(lc_disp_t *d);
/* Call once per new sample, after pushing it into w. */
lc_servo_cmd_t lc_disp_step(lc_disp_t *d, const lc_window_t *w, uint32_t now_ms);

#endif /* LOADCELL_CALC_H */
