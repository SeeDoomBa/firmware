/*
 * loadcell.c - see loadcell.h.
 */
#include "loadcell.h"

#include <math.h>
#include <string.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include "ads1115.h"
#include "i2c_bus.h"
#include "loadcell_cal.h"
#include "servo.h"

#define TARE_TIMEOUT_MS    3000u
#define SERVO_STARTUP_MS   600u    /* drive to LOAD at start, then relax */
#define MUTEX_WAIT         pdMS_TO_TICKS(5)

/* ---------------------------------------------------------------- shared */

typedef struct {
    bool     dispense;
    bool     strokes;
    uint16_t n;
    bool     abort;
    bool     tare;
    bool     cal;
    float    zero_v, g_per_v;
    bool     seed;
    float    seed_g;
    bool     stable;
    float    sd_max_g, drift_max_g;
    bool     servo_cfg;
    uint16_t load_us, drop_us;
    bool     manual;
    uint16_t manual_us;
} cmd_t;

static SemaphoreHandle_t s_mutex;
static QueueHandle_t     s_strokes;
static loadcell_status_t s_pub;
static cmd_t             s_cmd;

/* -------------------------------------------------------- task-only data */

static lc_window_t s_win;
static lc_disp_t   s_disp;
static float       s_zero_v  = LOADCELL_CAL_ZERO_V;
static float       s_g_per_v = LOADCELL_CAL_G_PER_V;
static float       s_tare_g;
static uint16_t    s_load_us = LOADCELL_SERVO_LOAD_US;
static uint16_t    s_drop_us = LOADCELL_SERVO_DROP_US;
static uint16_t    s_manual_us;          /* 0 = none */
static uint32_t    s_jobs;

/* --------------------------------------------------------------- helpers */

static uint32_t now_ms(void)
{
    return to_ms_since_boot(get_absolute_time());
}

static bool lock(void)
{
    return xSemaphoreTake(s_mutex, MUTEX_WAIT) == pdTRUE;
}

static void unlock(void)
{
    xSemaphoreGive(s_mutex);
}

/* Commands are merged into s_cmd by the API and taken here once per tick. */
static cmd_t take_commands(void)
{
    cmd_t c;
    memset(&c, 0, sizeof(c));
    if (lock()) {
        c = s_cmd;
        /* keep deferred ones (applied only when idle) */
        bool keep_tare = s_cmd.tare && lc_disp_busy(&s_disp);
        bool keep_cal  = s_cmd.cal && lc_disp_busy(&s_disp);
        float zv = s_cmd.zero_v, gv = s_cmd.g_per_v;
        memset(&s_cmd, 0, sizeof(s_cmd));
        s_cmd.tare = keep_tare;
        s_cmd.cal = keep_cal;
        s_cmd.zero_v = zv;
        s_cmd.g_per_v = gv;
        unlock();
    }
    return c;
}

static void apply_servo(lc_servo_cmd_t cmd, uint32_t t, uint32_t startup_until)
{
    uint16_t us;
    switch (cmd) {
    case LC_SERVO_DROP:
        us = s_drop_us;
        break;
    case LC_SERVO_LOAD:
        us = s_load_us;
        break;
    case LC_SERVO_REST:
    default:
        if (!lc_disp_busy(&s_disp) && s_manual_us) {
            us = s_manual_us;
        } else if ((int32_t)(startup_until - t) > 0 || !LOADCELL_SERVO_RELAX) {
            us = s_load_us;
        } else {
            us = 0;
        }
        break;
    }
    if (us == 0) {
        if (servo_get_us() != 0) {
            servo_relax();
        }
    } else if (servo_get_us() != us) {
        servo_set_us(us);
    }
}

/* ------------------------------------------------------------------ task */

static void loadcell_task(void *arg)
{
    (void)arg;
    const float fsr_v = ads1115_raw_to_volts(32767, LOADCELL_FSR);
    const float v_top = fminf(LOADCELL_V_MAX, 0.98f * fsr_v);

    uint32_t seq = 0, errors = 0, err_run = 0;
    bool     tare_pending = true;          /* zero once at start */
    uint32_t tare_t0 = now_ms();
    uint32_t startup_until = now_ms() + SERVO_STARTUP_MS;
    loadcell_status_t st;
    memset(&st, 0, sizeof(st));

    servo_set_us(s_load_us);
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(LOADCELL_PERIOD_MS));
        uint32_t t = now_ms();

        lc_disp_clear_events(&s_disp);

        /* ---- commands */
        cmd_t c = take_commands();
        bool busy = lc_disp_busy(&s_disp);
        if (c.abort) {
            lc_disp_abort(&s_disp);
        }
        if (c.seed) {
            lc_disp_set_seed_mass(&s_disp, c.seed_g);
        }
        if (c.stable) {
            s_disp.cfg.stable.sd_max_g = c.sd_max_g;
            s_disp.cfg.stable.drift_max_g = c.drift_max_g;
        }
        if (c.servo_cfg) {
            s_load_us = c.load_us;
            s_drop_us = c.drop_us;
        }
        if (c.manual && !busy) {
            s_manual_us = c.manual_us;
        }
        if (c.cal && !busy) {         /* new calibration: its zero replaces the tare */
            s_zero_v = c.zero_v;
            s_g_per_v = c.g_per_v;
            s_tare_g = 0.0f;
            lc_window_clear(&s_win);
        }
        if (c.tare && !busy && !tare_pending) {
            tare_pending = true;
            tare_t0 = t;
        }
        if ((c.dispense || c.strokes) && !busy && !st.sensor_fault) {
            bool ok = c.dispense ? lc_disp_start(&s_disp, c.n, t)
                                 : lc_disp_start_strokes(&s_disp, c.n, t);
            if (ok) {
                s_manual_us = 0;
            }
        }

        /* ---- one sample */
        int16_t raw;
        bool got = ads1115_read_single(ADS1115_ADDR_GND, LOADCELL_ADS_CH, LOADCELL_FSR, &raw);
        lc_servo_cmd_t scmd = LC_SERVO_REST;
        if (!got) {
            errors++;
            if (++err_run >= LOADCELL_ERR_FAULT) {
                st.sensor_fault = true;
                lc_disp_fail(&s_disp, LC_RES_SENSOR);
            }
            /* hold the servo where the state machine left it */
            scmd = s_disp.state == LC_DISP_DROP ? LC_SERVO_DROP
                 : s_disp.state == LC_DISP_RETURN ? LC_SERVO_LOAD : LC_SERVO_REST;
        } else {
            err_run = 0;
            st.sensor_fault = false;
            seq++;
            float v = ads1115_raw_to_volts(raw, LOADCELL_FSR);
            bool in_range = !ads1115_is_saturated(raw) && v >= LOADCELL_V_MIN && v <= v_top;
            float g = (v - s_zero_v) * s_g_per_v - s_tare_g;
            lc_window_push(&s_win, g);

            float mean, sd, drift;
            lc_window_stats(&s_win, &mean, &sd, &drift);
            bool stable = lc_is_stable(&s_win, &s_disp.cfg.stable, NULL);

            /* tare: first still reading, or whatever we have after 3 s */
            if (tare_pending && !lc_disp_busy(&s_disp)) {
                if (stable || (t - tare_t0 >= TARE_TIMEOUT_MS && s_win.n >= 5)) {
                    s_tare_g += mean;
                    lc_window_clear(&s_win);
                    tare_pending = false;
                }
            }

            if (!in_range) {
                lc_disp_fail(&s_disp, LC_RES_SENSOR);
            }
            scmd = lc_disp_step(&s_disp, &s_win, t);

            if (s_disp.stroke_event) {
                loadcell_stroke_t ev = {
                    .job = s_jobs + 1u, .stroke = s_disp.strokes,
                    /* s_disp.w0 already moved on to w1; rebuild this stroke's w0 */
                    .w0_g = s_disp.w1 + s_disp.cfg.sign * s_disp.last_delta_g,
                    .w1_g = s_disp.w1,
                    .delta_g = s_disp.last_delta_g, .resid = s_disp.last_resid,
                    .seed_g = s_disp.cfg.seed_g, .n = s_disp.last_n,
                    .counted = s_disp.counted, .target = s_disp.target,
                };
                xQueueSend(s_strokes, &ev, 0);
            }

            st.raw = raw;
            st.volts = v;
            st.grams = g;
            st.mean_g = mean;
            st.sd_g = sd;
            st.stable = stable;
            st.in_range = in_range;
        }
        if (s_disp.job_event) {   /* done, failed or aborted this tick */
            s_jobs++;
        }

        apply_servo(scmd, t, startup_until);

        /* ---- publish */
        st.seq = seq;
        st.t_ms = t;
        st.ads_errors = errors;
        st.tare_g = s_tare_g;
        st.zero_v = s_zero_v;
        st.g_per_v = s_g_per_v;
        st.state = s_disp.state;
        st.result = s_disp.result;
        st.jobs_done = s_jobs;
        st.target = s_disp.target;
        st.counted = s_disp.counted;
        st.strokes = s_disp.strokes;
        st.ambiguous = s_disp.ambiguous;
        st.seed_g = s_disp.cfg.seed_g;
        st.last_delta_g = s_disp.last_delta_g;
        st.last_n = s_disp.last_n;
        st.last_resid = s_disp.last_resid;
        st.servo_us = servo_get_us();
        if (lock()) {
            s_pub = st;
            unlock();
        }
    }
}

/* ------------------------------------------------------------------- API */

bool loadcell_start(UBaseType_t priority)
{
    i2c_bus0_init();
    ads1115_init();
    servo_init(LOADCELL_SERVO_GPIO);

    lc_window_init(&s_win, LOADCELL_WINDOW);
    lc_disp_cfg_t cfg;
    lc_disp_default_cfg(&cfg, LOADCELL_SEED_MASS_G);
    cfg.sign = LOADCELL_SIGN;
    cfg.stable.sd_max_g = LOADCELL_STABLE_SD_G;
    cfg.stable.drift_max_g = LOADCELL_STABLE_DRIFT_G;
    lc_disp_init(&s_disp, &cfg);

    s_mutex = xSemaphoreCreateMutex();
    s_strokes = xQueueCreate(8, sizeof(loadcell_stroke_t));
    if (!s_mutex || !s_strokes) {
        return false;
    }
    return xTaskCreate(loadcell_task, "loadcell", 1024, NULL, priority, NULL) == pdPASS;
}

/* The task owns s_disp; reading busy here is only a hint (a word read). */
static bool start_job(uint16_t n, bool strokes)
{
    if (n == 0 || lc_disp_busy(&s_disp) || !lock()) {
        return false;
    }
    s_cmd.dispense = !strokes;
    s_cmd.strokes = strokes;
    s_cmd.n = n;
    unlock();
    return true;
}

bool loadcell_dispense(uint16_t n)
{
    return start_job(n, false);
}

bool loadcell_run_strokes(uint16_t n)
{
    return start_job(n, true);
}

void loadcell_abort(void)
{
    if (lock()) {
        s_cmd.abort = true;
        s_cmd.dispense = false;
        s_cmd.strokes = false;
        unlock();
    }
}

void loadcell_tare(void)
{
    if (lock()) {
        s_cmd.tare = true;
        unlock();
    }
}

void loadcell_set_cal(float zero_v, float g_per_v)
{
    if (g_per_v == 0.0f || !lock()) {
        return;
    }
    s_cmd.cal = true;
    s_cmd.zero_v = zero_v;
    s_cmd.g_per_v = g_per_v;
    unlock();
}

void loadcell_set_seed_mass(float g)
{
    if (!(g > 0.0f) || !lock()) {
        return;
    }
    s_cmd.seed = true;
    s_cmd.seed_g = g;
    unlock();
}

void loadcell_set_stable(float sd_max_g, float drift_max_g)
{
    if (!(sd_max_g > 0.0f) || !(drift_max_g > 0.0f) || !lock()) {
        return;
    }
    s_cmd.stable = true;
    s_cmd.sd_max_g = sd_max_g;
    s_cmd.drift_max_g = drift_max_g;
    unlock();
}

void loadcell_set_servo(uint16_t load_us, uint16_t drop_us)
{
    if (!lock()) {
        return;
    }
    s_cmd.servo_cfg = true;
    s_cmd.load_us = load_us;
    s_cmd.drop_us = drop_us;
    unlock();
}

void loadcell_servo_manual(uint16_t us)
{
    if (!lock()) {
        return;
    }
    s_cmd.manual = true;
    s_cmd.manual_us = us;
    unlock();
}

/* Waits for the mutex (the task holds it only to copy the status): with a
 * timeout the caller's struct would be left as uninitialised stack data. */
void loadcell_get_latest(loadcell_status_t *out)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_pub;
    unlock();
}

bool loadcell_get_stroke(loadcell_stroke_t *out, TickType_t wait)
{
    return xQueueReceive(s_strokes, out, wait) == pdTRUE;
}
