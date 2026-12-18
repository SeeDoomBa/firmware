/*
 * test_loadcell_calc_host.c - host test + simulation of the seed counter.
 *
 *   gcc -O2 -Wall -Wextra -Werror -Wdouble-promotion -I../../src/actuators \
 *       test_loadcell_calc_host.c ../../src/actuators/loadcell_calc.c -lm
 *
 * Unit checks of the window and counting, then a closed-loop simulation:
 * hopper on a TAL221 500 g cell, 2.5 V excitation, INA125 gain 404,
 * 10 Hz RC, ADS1115 +-4.096 V at 50 Hz, servo strokes that drop 0-3 seeds
 * and shake the hopper. Compares counted seeds with seeds really dropped.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "loadcell_calc.h"

/* ------------------------------------------------------------------ rng */

static uint64_t rng_s = 88172645463325252ull;
static double urand(void)
{
    rng_s ^= rng_s << 13;
    rng_s ^= rng_s >> 7;
    rng_s ^= rng_s << 17;
    return (double)(rng_s >> 11) * (1.0 / 9007199254740992.0);
}
static double nrand(void)
{
    double u1 = urand(), u2 = urand();
    if (u1 < 1e-300) u1 = 1e-300;
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* ------------------------------------------------------------ unit tests */

static void unit_tests(void)
{
    lc_window_t w;
    lc_window_init(&w, 10);
    for (int i = 0; i < 10; i++) lc_window_push(&w, 100.0f);
    float m, s, d;
    lc_window_stats(&w, &m, &s, &d);
    CHECK(fabsf(m - 100.0f) < 1e-4f && s < 1e-4f && fabsf(d) < 1e-4f);
    for (int i = 0; i < 10; i++) lc_window_push(&w, (float)i);   /* ramp 0..9 */
    lc_window_stats(&w, &m, &s, &d);
    CHECK(fabsf(m - 4.5f) < 1e-4f);
    CHECK(fabsf(d - 5.0f) < 1e-4f);              /* mean(5..9) - mean(0..4) */
    CHECK(fabsf(s - 3.02765f) < 1e-3f);
    lc_window_push(&w, 10.0f);                   /* wraps: 1..10 */
    lc_window_stats(&w, &m, NULL, NULL);
    CHECK(fabsf(m - 5.5f) < 1e-4f);
    /* precision: 300 g with 0.01 g noise */
    lc_window_init(&w, 25);
    for (int i = 0; i < 25; i++) lc_window_push(&w, 300.0f + ((i & 1) ? 0.01f : -0.01f));
    lc_window_stats(&w, &m, &s, NULL);
    CHECK(fabsf(s - 0.0102f) < 0.001f);

    float r;
    CHECK(lc_count_seeds(0.36f, 0.35f, &r) == 1 && fabsf(r - 0.0286f) < 1e-3f);
    CHECK(lc_count_seeds(0.69f, 0.35f, &r) == 2);
    CHECK(lc_count_seeds(0.05f, 0.35f, &r) == 0);
    CHECK(lc_count_seeds(-0.40f, 0.35f, &r) == -1);
    CHECK(lc_count_seeds(1.0f, 0.0f, &r) == 0);

    /* state machine: start / busy / abort */
    lc_disp_cfg_t c;
    lc_disp_default_cfg(&c, 0.35f);
    lc_disp_t dsp;
    lc_disp_init(&dsp, &c);
    CHECK(!lc_disp_start(&dsp, 0, 0));
    CHECK(lc_disp_start(&dsp, 2, 0));
    CHECK(!lc_disp_start(&dsp, 2, 0));
    lc_disp_clear_events(&dsp);
    lc_disp_abort(&dsp);
    CHECK(dsp.result == LC_RES_ABORTED && dsp.job_event && !lc_disp_busy(&dsp));
}

/* ------------------------------------------------------------ simulation */

typedef struct {
    double seed_mean_g, seed_cv;       /* real seeds */
    double p[4];                       /* P(0,1,2,3 seeds per stroke) */
    double shake_g;                    /* bounce amplitude per servo move */
    double shake_hz, shake_tau_s;
    double ext_vib_g, ext_vib_hz;      /* steady vibration (0 = none) */
    double seed_cfg_err;               /* configured seed mass = true * (1+err) */
    int    hopper_seeds;               /* seeds in the hopper at start */
    bool   learn;
    float  sd_max, drift_max;
} sim_cfg_t;

typedef struct {
    int jobs, exact, over, under;
    int res[16];
    double time_s, strokes, ambig;
    int miscount_strokes, strokes_total;
    int conf[4][5];        /* [seeds really dropped][counted 0..3, 4 = other] */
    double err_sum2;       /* (measured delta - real mass)^2 */
    int err_n;
} sim_out_t;

/* Electrical setup (set by use_wiring()) */
static double G_PER_V = 707.0;          /* 500 g / (2.5 V * 0.7 mV/V * 404) */
static double V_ZERO  = 2.48;           /* output at 0 g */
static double LSB_V   = 4.096 / 32768.0;
static double V_FLOOR = 0.0;            /* INA125 bottom rail */
static double PRELOAD_G = 180.0;        /* empty hopper + dispenser */

/* 0 = as drawn (1.24 V, IAREF GND, +-1.024 V), 1 = modified (2.5 V, IAREF 2.5 V) */
static void use_wiring(int w)
{
    if (w == 0) {
        G_PER_V = 1425.0; V_ZERO = 0.0; LSB_V = 1.024 / 32768.0; V_FLOOR = 0.15; PRELOAD_G = 350.0;
    } else {
        G_PER_V = 707.0; V_ZERO = 2.48; LSB_V = 4.096 / 32768.0; V_FLOOR = 0.0; PRELOAD_G = 180.0;
    }
}
#define FS_HZ     1000.0    /* inner simulation rate */

typedef struct {
    double t, w_true, v_rc, drift_v, shake_amp, shake_t0;
    int    seeds_left;
    double falling_g;  /* mass still falling out during a drop */
} plant_t;

static double ext_vib_g_now(const sim_cfg_t *c, double t)
{
    return c->ext_vib_g * sin(6.283185307 * c->ext_vib_hz * t);
}

/* advance the plant 1 ms; returns nothing. servo_moved = start of a move */
static void plant_step(plant_t *p, const sim_cfg_t *c, bool servo_moved)
{
    const double dt = 1.0 / FS_HZ;
    p->t += dt;
    if (servo_moved) {
        p->shake_amp = c->shake_g * (0.7 + 0.6 * urand());
        p->shake_t0 = p->t;
    }
    /* seeds leave gradually over ~150 ms */
    if (p->falling_g > 0.0) {
        double step = fmin(p->falling_g, dt / 0.15 * 0.5);   /* ~0.5 g / 150 ms */
        p->w_true -= step;
        p->falling_g -= step;
    }
    double ts = p->t - p->shake_t0;
    double shake = p->shake_amp * exp(-ts / c->shake_tau_s) * sin(6.283185307 * c->shake_hz * ts);
    double w = p->w_true + shake + ext_vib_g_now(c, p->t);
    /* INA125 noise ~15 uV/rtHz at the output (38 nV * 404) + slow drift */
    p->drift_v += 2e-7 * nrand();
    double v = V_ZERO + w / G_PER_V + 15e-6 * sqrt(FS_HZ / 2.0) * nrand() + p->drift_v;
    if (v < V_FLOOR) v = V_FLOOR;             /* output can't reach ground */
    double a = dt / (dt + 16e3 * 1e-6);       /* R602 16k, C601 1 uF */
    p->v_rc += a * (v - p->v_rc);
}

static float adc_sample(const plant_t *p)
{
    double v = p->v_rc + 30e-6 * nrand();     /* ADS noise */
    double raw = floor(v / LSB_V + 0.5);
    return (float)raw * (float)LSB_V;
}

/* firmware conversion, in float like loadcell.c */
static float sample_g(const plant_t *p)
{
    return (adc_sample(p) - (float)V_ZERO) * (float)G_PER_V;
}

static void sim_run(const sim_cfg_t *c, int jobs, int target, sim_out_t *o, bool verbose)
{
    memset(o, 0, sizeof(*o));
    lc_disp_cfg_t cfg;
    lc_disp_default_cfg(&cfg, (float)(c->seed_mean_g * (1.0 + c->seed_cfg_err)));
    cfg.learn = c->learn;
    cfg.stable.sd_max_g = c->sd_max;
    cfg.stable.drift_max_g = c->drift_max;
    lc_disp_t d;
    lc_disp_init(&d, &cfg);
    lc_window_t w;
    lc_window_init(&w, 25);

    plant_t p;
    memset(&p, 0, sizeof(p));
    p.seeds_left = c->hopper_seeds;
    p.w_true = PRELOAD_G + p.seeds_left * c->seed_mean_g;   /* hopper + dispenser + seeds */
    p.v_rc = V_ZERO + p.w_true / G_PER_V;
    p.shake_t0 = -10.0;

    lc_servo_cmd_t servo = LC_SERVO_REST, servo_pos = LC_SERVO_LOAD;
    uint32_t ms = 0;
    /* settle 2 s */
    for (int i = 0; i < 2000; i++) {
        plant_step(&p, c, false);
        ms++;
        if (ms % 20 == 0) lc_window_push(&w, sample_g(&p));
    }

    int stroke_k = 0;
    double stroke_m = 0.0;
    for (int j = 0; j < jobs; j++) {
        int dropped = 0;
        uint32_t t0 = ms;
        lc_disp_clear_events(&d);
        bool ok = lc_disp_start(&d, (uint16_t)target, ms);
        assert(ok);
        (void)ok;
        while (lc_disp_busy(&d) && ms - t0 < 60000) {
            /* servo command -> mechanical position change */
            bool moved = false;
            lc_servo_cmd_t want = servo == LC_SERVO_REST ? servo_pos : servo;
            if (want != servo_pos) {
                moved = true;
                if (want == LC_SERVO_DROP && p.seeds_left > 0) {
                    /* seeds in the pocket fall out */
                    double u = urand(), acc = 0.0;
                    int k = 0;
                    for (k = 0; k < 3; k++) { acc += c->p[k]; if (u < acc) break; }
                    if (k > p.seeds_left) k = p.seeds_left;
                    stroke_k = k;
                    stroke_m = 0.0;
                    for (int i = 0; i < k; i++) {
                        double m = c->seed_mean_g * (1.0 + c->seed_cv * nrand());
                        if (m < 0.2 * c->seed_mean_g) m = 0.2 * c->seed_mean_g;
                        p.falling_g += m;
                        stroke_m += m;
                    }
                    p.seeds_left -= k;
                    dropped += k;
                }
                servo_pos = want;
            }
            for (int i = 0; i < 20; i++) {
                plant_step(&p, c, moved && i == 0);
                ms++;
            }
            float va = adc_sample(&p);
            float g = (va - (float)V_ZERO) * (float)G_PER_V;
            lc_window_push(&w, g);
            lc_disp_clear_events(&d);
            if (V_FLOOR > 0.0 && va < 0.20f) {     /* LOADCELL_V_MIN, as in loadcell.c */
                lc_disp_fail(&d, LC_RES_SENSOR);
            }
            servo = lc_disp_step(&d, &w, ms);
            if (d.stroke_event) {
                o->strokes_total++;
                int n = d.last_n < 0 ? 4 : (d.last_n > 3 ? 4 : d.last_n);
                o->conf[stroke_k][n]++;
                if (n != stroke_k) o->miscount_strokes++;
                double e = (double)d.last_delta_g - stroke_m;
                o->err_sum2 += e * e;
                o->err_n++;
                stroke_k = 0;
                stroke_m = 0.0;
            }
        }
        /* let any falling seed finish before the next job */
        o->jobs++;
        o->res[d.result]++;
        o->time_s += (ms - t0) / 1000.0;
        o->strokes += d.strokes;
        o->ambig += d.ambiguous;
        if (d.result == LC_RES_DONE || d.result == LC_RES_OVERDOSE || d.result == LC_RES_EMPTY ||
            d.result == LC_RES_MAX_STROKES) {
            if (d.counted == dropped) o->exact++;
            else if (d.counted > dropped) o->over++;
            else o->under++;
        }
        if (verbose && j < 3) {
            printf("    job %d: %s counted %u dropped %d strokes %u seed_g %.3f\n", j,
                   lc_result_name(d.result), d.counted, dropped, d.strokes, (double)d.cfg.seed_g);
        }
        /* refill: keep the hopper from running dry unless testing that */
        if (c->hopper_seeds > 50 && p.seeds_left < 20) {
            p.seeds_left += 200;
            p.w_true += 200 * c->seed_mean_g;
            for (int i = 0; i < 1000; i++) { plant_step(&p, c, i == 0); ms++;
                if (ms % 20 == 0) lc_window_push(&w, sample_g(&p)); }
        }
        /* robot drives to the next stop: shaking, then 1 s standing */
        for (int i = 0; i < 1000; i++) {
            plant_step(&p, c, i == 0);
            ms++;
            if (ms % 20 == 0) lc_window_push(&w, sample_g(&p));
        }
    }
}

static void report(const char *name, const sim_out_t *o)
{
    int counted_jobs = o->exact + o->over + o->under;
    printf("  %-44s jobs %4d | exact %5.1f%% over %4.1f%% under %4.1f%% | ", name, o->jobs,
           counted_jobs ? 100.0 * o->exact / counted_jobs : 0.0,
           counted_jobs ? 100.0 * o->over / counted_jobs : 0.0,
           counted_jobs ? 100.0 * o->under / counted_jobs : 0.0);
    printf("%.1f s/job %.2f strokes/job ambig %.2f/job |", o->time_s / o->jobs,
           o->strokes / o->jobs, o->ambig / o->jobs);
    for (int r = 0; r < 16; r++) {
        if (o->res[r]) printf(" %s %d", lc_result_name((lc_result_t)r), o->res[r]);
    }
    printf("\n");
    printf("  %-44s weighing error %.3f g rms | strokes right by seeds dropped:", "",
           sqrt(o->err_sum2 / (o->err_n ? o->err_n : 1)));
    for (int k = 0; k < 4; k++) {
        int tot = 0;
        for (int n = 0; n < 5; n++) tot += o->conf[k][n];
        if (tot) printf(" %d: %.2f%% of %d", k, 100.0 * o->conf[k][k] / tot, tot);
    }
    printf("\n");
}

static double stroke_ok(const sim_out_t *o, int k)
{
    int tot = 0;
    for (int n = 0; n < 5; n++) tot += o->conf[k][n];
    return tot ? (double)o->conf[k][k] / tot : 1.0;
}

static sim_cfg_t base_cfg(void)
{
    sim_cfg_t c = {
        .seed_mean_g = 0.35, .seed_cv = 0.15,
        .p = { 0.10, 0.75, 0.13, 0.02 },
        .shake_g = 3.0, .shake_hz = 12.0, .shake_tau_s = 0.10,
        .ext_vib_g = 0.0, .ext_vib_hz = 5.0,
        .seed_cfg_err = 0.0, .hopper_seeds = 400, .learn = true,
        .sd_max = 0.08f, .drift_max = 0.05f,
    };
    return c;
}

static sim_cfg_t drawn_cfg(void)
{
    sim_cfg_t c = base_cfg();
    c.sd_max = 0.16f;            /* LOADCELL_WIRING 0 defaults */
    c.drift_max = 0.12f;
    return c;
}

static void as_drawn(void)
{
    sim_out_t o;
    sim_cfg_t c;
    use_wiring(0);
    printf("AS DRAWN (1.24 V excitation, IAREF GND, +-1.024 V), 350 g preload:\n");
    c = drawn_cfg();
    sim_run(&c, 2000, 1, &o, false); report("target 1, 0.35 g seeds", &o);
    CHECK(stroke_ok(&o, 1) > 0.99);
    sim_run(&c, 1000, 3, &o, false); report("target 3, 0.35 g seeds", &o);
    double sm[] = { 0.20, 0.15, 0.10 };
    for (int i = 0; i < 3; i++) {
        c = drawn_cfg(); c.seed_mean_g = sm[i];
        sim_run(&c, 1000, 1, &o, false);
        char n[64]; snprintf(n, sizeof n, "target 1, %.2f g seeds", sm[i]);
        report(n, &o);
    }
    c = drawn_cfg();
    PRELOAD_G = 30.0;            /* hopper too light: output on the 0.15 V rail */
    sim_run(&c, 10, 1, &o, false); report("preload 30 g + 140 g seeds (on the rail)", &o);
    CHECK(o.res[LC_RES_SENSOR] == 10);
    use_wiring(1);
}

int main(int argc, char **argv)
{
    bool sweep = argc > 1 && strcmp(argv[1], "sweep") == 0;
    unit_tests();
    if (argc > 1 && strcmp(argv[1], "drawn") == 0) {
        as_drawn();
        printf("%s\n", fails ? "FAILED" : "all checks passed");
        return fails ? 1 : 0;
    }
    printf("unit tests: %s\n", fails ? "FAILED" : "ok");

    sim_out_t o;
    sim_cfg_t c;

    if (sweep) {   /* pick still thresholds */
        float sds[] = { 0.05f, 0.08f, 0.12f, 0.2f };
        float drs[] = { 0.03f, 0.05f, 0.08f, 0.12f };
        for (int i = 0; i < 4; i++) for (int k = 0; k < 4; k++) {
            c = base_cfg(); c.sd_max = sds[i]; c.drift_max = drs[k];
            sim_run(&c, 400, 1, &o, false);
            char n[64]; snprintf(n, sizeof n, "sd %.2f drift %.2f", (double)sds[i], (double)drs[k]);
            report(n, &o);
        }
        return fails ? 1 : 0;
    }

    printf("simulation (0.35 g seeds, CV 15%%, 0/1/2/3 per stroke 10/75/13/2%%):\n");
    c = base_cfg();
    sim_run(&c, 2000, 1, &o, true);  report("target 1", &o);
    CHECK(stroke_ok(&o, 0) > 0.995 && stroke_ok(&o, 1) > 0.995);
    CHECK(sqrt(o.err_sum2 / o.err_n) < 0.05);
    sim_run(&c, 1000, 3, &o, false); report("target 3", &o);
    CHECK(stroke_ok(&o, 1) > 0.995);

    c = base_cfg(); c.seed_cfg_err = 0.15;
    sim_run(&c, 1000, 2, &o, false); report("target 2, seed mass set 15% high, learning", &o);
    c.learn = false;
    sim_run(&c, 1000, 2, &o, false); report("target 2, seed mass set 15% high, no learning", &o);

    c = base_cfg(); c.seed_cv = 0.25;
    sim_run(&c, 1000, 2, &o, false); report("target 2, CV 25%", &o);

    printf("smaller seeds:\n");
    double sm[] = { 0.15, 0.10, 0.06, 0.03 };
    for (int i = 0; i < 4; i++) {
        c = base_cfg(); c.seed_mean_g = sm[i];
        sim_run(&c, 1000, 1, &o, false);
        char n[64]; snprintf(n, sizeof n, "target 1, %.2f g seeds", sm[i]);
        report(n, &o);
    }

    printf("failure cases:\n");
    c = base_cfg(); c.hopper_seeds = 0;
    sim_run(&c, 20, 1, &o, false); report("empty hopper", &o);
    CHECK(o.res[LC_RES_EMPTY] == 20);
    c = base_cfg(); c.ext_vib_g = 0.5;
    sim_run(&c, 20, 1, &o, false); report("steady 0.5 g / 5 Hz vibration", &o);
    CHECK(o.res[LC_RES_UNSTABLE] == 20);
    c = base_cfg(); c.p[0] = 0.0; c.p[1] = 0.0; c.p[2] = 0.0; c.p[3] = 1.0;
    sim_run(&c, 200, 1, &o, false); report("dispenser drops 3 every stroke, target 1", &o);
    CHECK(o.res[LC_RES_OVERDOSE] == 200 && o.exact >= 180);

    as_drawn();
    printf("%s\n", fails ? "FAILED" : "all checks passed");
    return fails ? 1 : 0;
}
