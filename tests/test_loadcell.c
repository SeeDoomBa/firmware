/*
 * test_loadcell.c - bench test for the load cell + seed dispenser, and the
 * data stream for the MATLAB scripts (lc_calibrate.m, lc_seed_mass.m).
 *
 * Line commands (lowercase; a line ends at CR/LF or after 100 ms idle):
 *   s            stream every sample: L,seq,t_ms,raw,volts,grams,stable,state,servo_us
 *   x            stop streaming (human status every 500 ms instead)
 *   t            tare (zero the net weight)
 *   k <g>        span calibration: put a known mass of <g> grams on after `t`
 *   c <z> <gpv>  set calibration: zero volts, grams per volt (from MATLAB)
 *   m <g>        seed mass
 *   b <sd> <dr>  still thresholds (g): window sd, half-window drift
 *   p <us>       servo pulse by hand (0 = relax), only when no job runs
 *   o <ld> <dr>  servo LOAD and DROP pulse widths (us)
 *   d <n>        dispense n seeds
 *   r <n>        run n test strokes (each weighed and counted)
 *   a            abort the job
 *   ?  h         status / help
 * Always printed:
 *   E,job,stroke,w0,w1,delta_g,n,resid,seed_g,counted,target   per weighed stroke
 *   J,job,result,target,counted,strokes,ambiguous,seed_g       per finished job
 * Lines starting with # are comments (the MATLAB scripts skip them).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "loadcell.h"
#include "loadcell_cal.h"

#define LINE_MAX_LEN   48
#define LINE_IDLE_US   100000u

static bool s_stream;

static void help(void)
{
    printf("# test_loadcell: s stream, x stop, t tare, k <g> span cal, c <zero_v> <g_per_v>,\n"
           "#   m <seed_g>, b <sd> <drift>, p <us> servo, o <load_us> <drop_us>,\n"
           "#   d <n> dispense, r <n> test strokes, a abort, ? status\n");
}

static void print_status(const loadcell_status_t *s)
{
    printf("# %7lu ms  %.4f V  net %8.3f g  mean %8.3f sd %.3f %s%s%s | %s %s %u/%u seeds, "
           "%u strokes, %u ambig, seed %.3f g, last d %.3f g n %d r %+.2f | servo %u us | "
           "tare %.2f g zero %.4f V %.1f g/V err %lu\n",
           (unsigned long)s->t_ms, (double)s->volts, (double)s->grams, (double)s->mean_g,
           (double)s->sd_g, s->stable ? "STILL" : "moving",
           s->in_range ? "" : " OUT_OF_RANGE", s->sensor_fault ? " SENSOR_FAULT" : "",
           lc_state_name(s->state), lc_result_name(s->result), s->counted, s->target,
           s->strokes, s->ambiguous, (double)s->seed_g, (double)s->last_delta_g, s->last_n,
           (double)s->last_resid, s->servo_us, (double)s->tare_g, (double)s->zero_v,
           (double)s->g_per_v, (unsigned long)s->ads_errors);
}

static void span_cal(float known_g)
{
    loadcell_status_t s;
    loadcell_get_latest(&s);
    if (!s.stable) {
        printf("# k: not still, try again\n");
        return;
    }
    if (known_g <= 0.0f || s.mean_g * known_g <= 0.0f || s.mean_g / known_g < 0.05f) {
        printf("# k: reading %.3f g for a %.3f g mass - wrong sign or nothing on the cell?\n",
               (double)s.mean_g, (double)known_g);
        return;
    }
    /* net = (v - zero)*gpv - tare  ->  new zero = zero + tare/gpv */
    float zero = s.zero_v + s.tare_g / s.g_per_v;
    float gpv = s.g_per_v * known_g / s.mean_g;
    loadcell_set_cal(zero, gpv);
    printf("# span cal: read %.3f g for %.3f g -> paste into loadcell_cal.h:\n"
           "#define LOADCELL_CAL_ZERO_V       %.4ff\n"
           "#define LOADCELL_CAL_G_PER_V      %.2ff\n",
           (double)s.mean_g, (double)known_g, (double)zero, (double)gpv);
}

static void handle_line(char *line)
{
    char *arg = line + 1;
    float a = strtof(arg, &arg);
    float b = strtof(arg, &arg);
    switch (line[0]) {
    case 's': s_stream = true; printf("# stream on\n"); break;
    case 'x': s_stream = false; printf("# stream off\n"); break;
    case 't': loadcell_tare(); printf("# tare\n"); break;
    case 'k': span_cal(a); break;
    case 'c': loadcell_set_cal(a, b); printf("# cal zero %.4f V, %.2f g/V\n", (double)a, (double)b); break;
    case 'm': loadcell_set_seed_mass(a); printf("# seed %.4f g\n", (double)a); break;
    case 'b': loadcell_set_stable(a, b); printf("# still sd %.3f g drift %.3f g\n", (double)a, (double)b); break;
    case 'p': loadcell_servo_manual((uint16_t)a); printf("# servo %u us\n", (unsigned)a); break;
    case 'o': loadcell_set_servo((uint16_t)a, (uint16_t)b);
              printf("# servo load %u us drop %u us\n", (unsigned)a, (unsigned)b); break;
    case 'd': printf("# dispense %u: %s\n", (unsigned)a, loadcell_dispense((uint16_t)a) ? "ok" : "BUSY/BAD"); break;
    case 'r': printf("# %u strokes: %s\n", (unsigned)a, loadcell_run_strokes((uint16_t)a) ? "ok" : "BUSY/BAD"); break;
    case 'a': loadcell_abort(); printf("# abort\n"); break;
    case '?': { loadcell_status_t s; loadcell_get_latest(&s); print_status(&s); break; }
    case 'h': help(); break;
    default: if (line[0]) printf("# ? '%s' (h = help)\n", line); break;
    }
}

static void console_task(void *arg)
{
    (void)arg;
    char line[LINE_MAX_LEN];
    size_t len = 0;
    uint64_t last_char_us = 0;
    uint32_t last_seq = 0, last_jobs = 0, last_human = 0;

    vTaskDelay(pdMS_TO_TICKS(1500));   /* give the USB host time to open the port */
    help();

    for (;;) {
        /* ---- input */
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            last_char_us = time_us_64();
            if (ch == '\r' || ch == '\n') {
                line[len] = 0;
                if (len) handle_line(line);
                len = 0;
            } else if (len < LINE_MAX_LEN - 1) {
                line[len++] = (char)ch;
            }
        }
        if (len && time_us_64() - last_char_us > LINE_IDLE_US) {
            line[len] = 0;
            handle_line(line);
            len = 0;
        }

        /* ---- output */
        loadcell_status_t s;
        loadcell_get_latest(&s);
        if (s_stream && s.seq != last_seq) {
            printf("L,%lu,%lu,%d,%.5f,%.4f,%d,%d,%u\n", (unsigned long)s.seq,
                   (unsigned long)s.t_ms, s.raw, (double)s.volts, (double)s.grams,
                   s.stable ? 1 : 0, (int)s.state, s.servo_us);
        }
        last_seq = s.seq;

        loadcell_stroke_t e;
        while (loadcell_get_stroke(&e, 0)) {
            printf("E,%lu,%u,%.4f,%.4f,%.4f,%d,%.3f,%.4f,%u,%u\n", (unsigned long)e.job,
                   e.stroke, (double)e.w0_g, (double)e.w1_g, (double)e.delta_g, e.n,
                   (double)e.resid, (double)e.seed_g, e.counted, e.target);
        }
        if (s.jobs_done != last_jobs) {
            last_jobs = s.jobs_done;
            printf("J,%lu,%s,%u,%u,%u,%u,%.4f\n", (unsigned long)s.jobs_done,
                   lc_result_name(s.result), s.target, s.counted, s.strokes, s.ambiguous,
                   (double)s.seed_g);
        }
        if (!s_stream && s.t_ms - last_human >= 500u) {
            last_human = s.t_ms;
            print_status(&s);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

int main(void)
{
    stdio_init_all();
    if (!loadcell_start(tskIDLE_PRIORITY + 3)) {
        for (;;) {
            printf("# loadcell_start failed\n");
            sleep_ms(1000);
        }
    }
    xTaskCreate(console_task, "console", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
    vTaskStartScheduler();
    for (;;) {
    }
}
