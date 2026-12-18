/*
 * test_spike.c - bench test for the spike motor (DRV8871 + INA219)
 *
 * Line commands (lowercase; a line ends at CR/LF or after 100 ms idle, so the
 * VS Code Serial Monitor works with no line ending):
 *   d <duty>   duty -1..1 (+ = down), e.g. "d 0.5", "d -1"
 *   x          stop (ramp to 0, brake)
 *   f          stop and coast
 *   l <A>      stall guard limit (winding current)
 *   n          take the current 100 ms average as the no-load current
 *              (run with the shaft free at the duty you will use, e.g. d 1)
 *   z          re-measure the zero-current offset (stops ~0.3 s)
 *   c          clear faults
 *   h          help
 * Prints every 500 ms.
 *
 * Bring-up order: 0) press each limit switch by hand: "lim UP"/"lim DOWN"
 * must follow it; 1) no motor load, "d 0.3": the spike must move DOWN (else
 * SPIKE_INVERT 1), and pressing Limit Down must stop it; 2) "d 1", wait, "n"; 3) meter in series with a motor lead
 * at "d 1": I_mot avg should match the meter (at 100 % I_sup = I_mot).
 */
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "spike.h"

#define LINE_IDLE_MS   100
#define PRINT_MS       500

static void help(void)
{
    printf("\r\nspike test (+ = down): d <duty -1..1> | x stop | f coast | l <A> limit | "
           "n set no-load | z zero | c clear | h help\r\n");
}

static const char *fault_str(uint8_t f)
{
    static char s[32];
    if (!f) return "-";
    snprintf(s, sizeof s, "%s%s%s%s",
             (f & SPIKE_FAULT_STALL)     ? "STALL " : "",
             (f & SPIKE_FAULT_SENSE)     ? "SENSE " : "",
             (f & SPIKE_FAULT_SATURATED) ? "SAT "   : "",
             (f & SPIKE_FAULT_LIMITS)    ? "LIMITS" : "");
    return s;
}

static void handle(char *line)
{
    char *p = line;
    while (*p && isspace((unsigned char)*p)) p++;
    char c = (char)tolower((unsigned char)*p);
    if (!c) return;
    char *end;
    float v = strtof(p + 1, &end);
    bool has = end != p + 1;

    switch (c) {
    case 'd':
        if (has) { spike_set_duty(v); printf("duty %.2f\r\n", (double)v); }
        else printf("usage: d <duty>\r\n");
        break;
    case 'x': spike_stop();  printf("stop (brake)\r\n"); break;
    case 'f': spike_coast(); printf("stop (coast)\r\n"); break;
    case 'l':
        if (has) { spike_set_current_limit(v); printf("limit %.2f A (clamped)\r\n", (double)v); }
        else printf("usage: l <A>\r\n");
        break;
    case 'n': {
        spike_status_t st;
        spike_get_latest(&st);
        if (st.i_motor_filt_a > 0.0f && st.duty != 0.0f) {
            spike_set_no_load_current(st.i_motor_filt_a);
            printf("no-load = %.3f A -> put it in SPIKE_NO_LOAD_CURRENT_A\r\n",
                   (double)st.i_motor_filt_a);
        } else {
            printf("no valid current yet (run d >= %.2f, steady, sensor ok)\r\n",
                   (double)SPIKE_MIN_MEASURE_DUTY);
        }
        break;
    }
    case 'z': spike_zero_current(); printf("zeroing\r\n"); break;
    case 'c': spike_clear_faults(); printf("faults cleared, target 0\r\n"); break;
    case 'h': help(); break;
    default:  printf("? (h = help)\r\n"); break;
    }
}

static void print_status(void)
{
    spike_status_t st;
    spike_get_latest(&st);
    char imot[12], iavg[12], temp[32];
    if (isnan(st.temp_c)) snprintf(temp, sizeof temp, "n/a (%.3f V, err %lu)",
                                   (double)st.ntc_v, (unsigned long)st.ntc_errors);
    else                  snprintf(temp, sizeof temp, "%.1f C (%.3f V)",
                                   (double)st.temp_c, (double)st.ntc_v);
    if (st.i_valid) snprintf(imot, sizeof imot, "%.3f", (double)st.i_motor_a);
    else            snprintf(imot, sizeof imot, "n/a");
    if (st.i_motor_filt_a > 0.0f || st.i_valid)
        snprintf(iavg, sizeof iavg, "%.3f", (double)st.i_motor_filt_a);
    else
        snprintf(iavg, sizeof iavg, "n/a");

    printf("tgt %+.2f duty %+.2f | %5.2f V  I_sup %.3f A  I_mot %s avg %s A | "
           "T %+5.2f kg*cm (%+.3f N*m) | lim %.2f i0 %.3f off %.3f over %u | "
           "lim %s%s%s | NTC %s | ok %d%s flt %s i2c %lu lock %lu\r\n",
           (double)st.duty_target, (double)st.duty, (double)st.bus_v,
           (double)st.i_sup_a, imot, iavg,
           (double)st.torque_kgcm, (double)st.torque_nm,
           (double)st.current_limit_a, (double)st.no_load_a, (double)st.offset_a,
           st.over_count,
           st.limit_up ? "UP " : "", st.limit_down ? "DOWN " : "",
           st.blocked ? "(blocked)" : (st.limit_up || st.limit_down) ? "" : "-",
           temp,
           st.sensor_ok, st.zeroing ? " zeroing" : "",
           fault_str(st.faults),
           (unsigned long)st.i2c_errors, (unsigned long)st.lock_timeouts);
}

static void cli_task(void *arg)
{
    (void)arg;
    char line[48];
    size_t n = 0;
    TickType_t last_rx = 0;
    TickType_t last_print = xTaskGetTickCount();

    vTaskDelay(pdMS_TO_TICKS(2000));                /* time to open the monitor */
    help();

    for (;;) {
        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {
                line[n] = '\0'; handle(line); n = 0;
            } else if (n < sizeof line - 1) {
                line[n++] = (char)ch;
            }
            last_rx = xTaskGetTickCount();
        }
        TickType_t now = xTaskGetTickCount();
        if (n && now - last_rx >= pdMS_TO_TICKS(LINE_IDLE_MS)) {
            line[n] = '\0'; handle(line); n = 0;
        }
        if (now - last_print >= pdMS_TO_TICKS(PRINT_MS)) {
            last_print = now;
            print_status();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

int main(void)
{
    stdio_init_all();
    if (!spike_start(tskIDLE_PRIORITY + 3)) {
        for (;;) { printf("spike_start failed\r\n"); sleep_ms(1000); }
    }
    xTaskCreate(cli_task, "cli", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
    vTaskStartScheduler();
    for (;;) { }
}
