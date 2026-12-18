/*
 * loadcell_calc.c - see loadcell_calc.h.
 */
#include "loadcell_calc.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------- window -- */

void lc_window_init(lc_window_t *w, uint16_t len)
{
    memset(w, 0, sizeof(*w));
    if (len < 4) {
        len = 4;
    }
    if (len > LC_WIN_MAX) {
        len = LC_WIN_MAX;
    }
    w->len = len;
}

void lc_window_clear(lc_window_t *w)
{
    w->n = 0;
    w->head = 0;
}

void lc_window_push(lc_window_t *w, float x)
{
    w->buf[w->head] = x;
    w->head = (uint16_t)((w->head + 1u) % w->len);
    if (w->n < w->len) {
        w->n++;
    }
    w->total++;
}

bool lc_window_full(const lc_window_t *w)
{
    return w->n >= w->len;
}

/* i = 0 oldest .. n-1 newest */
static float win_at(const lc_window_t *w, uint16_t i)
{
    uint16_t start = (uint16_t)((w->head + w->len - w->n) % w->len);
    return w->buf[(start + i) % w->len];
}

void lc_window_stats(const lc_window_t *w, float *mean, float *sd, float *drift)
{
    float m = 0.0f, s = 0.0f, d = 0.0f;
    if (w->n > 0) {
        /* Mean first, then deviations: weights are ~1e2 g with ~1e-2 g
         * noise, so sum-of-squares in float would lose the noise. */
        double sum = 0.0;
        for (uint16_t i = 0; i < w->n; i++) {
            sum += (double)win_at(w, i);
        }
        double md = sum / (double)w->n;
        double ss = 0.0, older = 0.0, newer = 0.0;
        uint16_t half = (uint16_t)(w->n / 2u);
        for (uint16_t i = 0; i < w->n; i++) {
            double e = (double)win_at(w, i) - md;
            ss += e * e;
            if (i < half) {
                older += e;
            } else if (i >= w->n - half) {
                newer += e;
            }
        }
        m = (float)md;
        if (w->n >= 2) {
            s = (float)sqrt(ss / (double)(w->n - 1u));
            d = (float)((newer - older) / (double)half);
        }
    }
    if (mean) {
        *mean = m;
    }
    if (sd) {
        *sd = s;
    }
    if (drift) {
        *drift = d;
    }
}

bool lc_is_stable(const lc_window_t *w, const lc_stable_cfg_t *c, float *mean)
{
    float m, s, d;
    lc_window_stats(w, &m, &s, &d);
    if (mean) {
        *mean = m;
    }
    return lc_window_full(w) && s <= c->sd_max_g && fabsf(d) <= c->drift_max_g;
}

/* ------------------------------------------------------------ counting -- */

int lc_count_seeds(float delta_g, float seed_g, float *resid)
{
    if (!(seed_g > 0.0f)) {
        if (resid) {
            *resid = 0.0f;
        }
        return 0;
    }
    float x = delta_g / seed_g;
    int n = (int)lroundf(x);
    if (resid) {
        *resid = x - (float)n;
    }
    return n;
}

/* ------------------------------------------------------ state machine -- */

const char *lc_result_name(lc_result_t r)
{
    switch (r) {
    case LC_RES_NONE:         return "NONE";
    case LC_RES_BUSY:         return "BUSY";
    case LC_RES_DONE:         return "DONE";
    case LC_RES_OVERDOSE:     return "OVERDOSE";
    case LC_RES_EMPTY:        return "EMPTY";
    case LC_RES_UNSTABLE:     return "UNSTABLE";
    case LC_RES_MAX_STROKES:  return "MAX_STROKES";
    case LC_RES_ABORTED:      return "ABORTED";
    case LC_RES_SENSOR:       return "SENSOR";
    case LC_RES_STROKES_DONE: return "STROKES_DONE";
    }
    return "?";
}

const char *lc_state_name(lc_disp_state_t s)
{
    switch (s) {
    case LC_DISP_IDLE:    return "IDLE";
    case LC_DISP_WAIT_W0: return "WAIT_W0";
    case LC_DISP_DROP:    return "DROP";
    case LC_DISP_RETURN:  return "RETURN";
    case LC_DISP_SETTLE:  return "SETTLE";
    case LC_DISP_WAIT_W1: return "WAIT_W1";
    }
    return "?";
}

void lc_disp_default_cfg(lc_disp_cfg_t *c, float seed_g)
{
    memset(c, 0, sizeof(*c));
    c->seed_g            = seed_g;
    c->sign              = 1.0f;
    c->count_tol         = 0.35f;
    c->drop_ms           = 500;
    c->return_ms         = 400;
    c->settle_ms         = 300;
    c->stable_timeout_ms = 3000;
    c->max_empty         = 3;
    c->extra_strokes     = 4;
    c->learn             = true;
    c->learn_gain        = 0.1f;
    c->learn_limit       = 0.3f;
    c->stable.sd_max_g    = 0.08f;
    c->stable.drift_max_g = 0.05f;
}

void lc_disp_init(lc_disp_t *d, const lc_disp_cfg_t *cfg)
{
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
    d->seed_g_set = cfg->seed_g;
    d->state = LC_DISP_IDLE;
    d->result = LC_RES_NONE;
}

void lc_disp_set_seed_mass(lc_disp_t *d, float seed_g)
{
    if (seed_g > 0.0f) {
        d->cfg.seed_g = seed_g;
        d->seed_g_set = seed_g;
    }
}

bool lc_disp_busy(const lc_disp_t *d)
{
    return d->state != LC_DISP_IDLE;
}

static void enter(lc_disp_t *d, lc_disp_state_t s, const lc_window_t *w, uint32_t now_ms)
{
    d->state = s;
    d->t_state_ms = now_ms;
    d->win_mark = w ? w->total : 0u;
}

static void finish(lc_disp_t *d, lc_result_t r)
{
    d->state = LC_DISP_IDLE;
    d->result = r;
    d->job_event = true;
}

static bool start_common(lc_disp_t *d, uint32_t now_ms)
{
    if (lc_disp_busy(d) || !(d->cfg.seed_g > 0.0f)) {
        return false;
    }
    d->counted = 0;
    d->strokes = 0;
    d->empty_run = 0;
    d->ambiguous = 0;
    d->last_n = 0;
    d->last_delta_g = 0.0f;
    d->last_resid = 0.0f;
    d->result = LC_RES_BUSY;
    d->stroke_event = false;
    d->job_event = false;
    /* win_mark = 0: samples taken before the job count (robot already stopped). */
    d->state = LC_DISP_WAIT_W0;
    d->t_state_ms = now_ms;
    d->win_mark = 0;
    return true;
}

bool lc_disp_start(lc_disp_t *d, uint16_t n, uint32_t now_ms)
{
    if (n == 0 || !start_common(d, now_ms)) {
        return false;
    }
    d->fixed_strokes = false;
    d->target = n;
    d->max_strokes = (uint16_t)(n + d->cfg.extra_strokes);
    return true;
}

bool lc_disp_start_strokes(lc_disp_t *d, uint16_t n, uint32_t now_ms)
{
    if (n == 0 || !start_common(d, now_ms)) {
        return false;
    }
    d->fixed_strokes = true;
    d->target = 0;
    d->max_strokes = n;
    return true;
}

void lc_disp_abort(lc_disp_t *d)
{
    if (lc_disp_busy(d)) {
        finish(d, LC_RES_ABORTED);
    }
}

void lc_disp_fail(lc_disp_t *d, lc_result_t why)
{
    if (lc_disp_busy(d)) {
        finish(d, why);
    }
}

/* Still reading taken only from samples pushed after the wait started. */
static bool fresh_stable(const lc_disp_t *d, const lc_window_t *w, float *mean)
{
    if (w->total - d->win_mark < w->len) {
        return false;
    }
    return lc_is_stable(w, &d->cfg.stable, mean);
}

static void weigh_stroke(lc_disp_t *d, float w1)
{
    d->w1 = w1;
    d->strokes++;
    float delta = d->cfg.sign * (d->w0 - w1);
    float resid;
    int n = lc_count_seeds(delta, d->cfg.seed_g, &resid);
    d->last_delta_g = delta;
    d->last_resid = resid;
    d->last_n = n;
    if (n < 0) {          /* weight went the wrong way: something touched it */
        n = 0;
        d->ambiguous++;
    } else if (fabsf(resid) > d->cfg.count_tol) {
        d->ambiguous++;
    }
    d->counted = (uint16_t)(d->counted + (uint16_t)n);
    d->empty_run = (n == 0) ? (uint16_t)(d->empty_run + 1u) : 0u;

    if (d->cfg.learn && n == 1 && fabsf(resid) < 0.2f) {
        float s = d->cfg.seed_g + d->cfg.learn_gain * (delta - d->cfg.seed_g);
        float lo = d->seed_g_set * (1.0f - d->cfg.learn_limit);
        float hi = d->seed_g_set * (1.0f + d->cfg.learn_limit);
        d->cfg.seed_g = s < lo ? lo : (s > hi ? hi : s);
    }
    d->stroke_event = true;
    d->w0 = w1;   /* next stroke starts from this still reading */
}

void lc_disp_clear_events(lc_disp_t *d)
{
    d->stroke_event = false;
    d->job_event = false;
}

lc_servo_cmd_t lc_disp_step(lc_disp_t *d, const lc_window_t *w, uint32_t now_ms)
{
    uint32_t dt = now_ms - d->t_state_ms;
    float m;

    switch (d->state) {
    case LC_DISP_IDLE:
        return LC_SERVO_REST;

    case LC_DISP_WAIT_W0:
        if (fresh_stable(d, w, &m)) {
            d->w0 = m;
            enter(d, LC_DISP_DROP, w, now_ms);
            return LC_SERVO_DROP;
        }
        if (dt >= d->cfg.stable_timeout_ms) {
            finish(d, LC_RES_UNSTABLE);
        }
        return LC_SERVO_REST;

    case LC_DISP_DROP:
        if (dt >= d->cfg.drop_ms) {
            enter(d, LC_DISP_RETURN, w, now_ms);
            return LC_SERVO_LOAD;
        }
        return LC_SERVO_DROP;

    case LC_DISP_RETURN:
        if (dt >= d->cfg.return_ms) {
            enter(d, LC_DISP_SETTLE, w, now_ms);
            return LC_SERVO_REST;
        }
        return LC_SERVO_LOAD;

    case LC_DISP_SETTLE:
        if (dt >= d->cfg.settle_ms) {
            enter(d, LC_DISP_WAIT_W1, w, now_ms);
        }
        return LC_SERVO_REST;

    case LC_DISP_WAIT_W1:
        if (fresh_stable(d, w, &m)) {
            weigh_stroke(d, m);
            if (d->fixed_strokes) {
                if (d->strokes >= d->max_strokes) {
                    finish(d, LC_RES_STROKES_DONE);
                    return LC_SERVO_REST;
                }
            } else if (d->counted >= d->target) {
                finish(d, d->counted > d->target ? LC_RES_OVERDOSE : LC_RES_DONE);
                return LC_SERVO_REST;
            } else if (d->empty_run >= d->cfg.max_empty) {
                finish(d, LC_RES_EMPTY);
                return LC_SERVO_REST;
            } else if (d->strokes >= d->max_strokes) {
                finish(d, LC_RES_MAX_STROKES);
                return LC_SERVO_REST;
            }
            enter(d, LC_DISP_DROP, w, now_ms);
            return LC_SERVO_DROP;
        }
        if (dt >= d->cfg.stable_timeout_ms) {
            finish(d, LC_RES_UNSTABLE);
        }
        return LC_SERVO_REST;
    }
    return LC_SERVO_REST;
}
