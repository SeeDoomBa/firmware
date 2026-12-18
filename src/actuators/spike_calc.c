/*
 * spike_calc.c - pure C helpers for the spike motor (see spike_calc.h)
 */
#include "spike_calc.h"
#include <math.h>

void spike_avg_init(spike_avg_t *a, uint8_t len)
{
    if (len < 1) len = 1;
    if (len > SPIKE_AVG_MAX) len = SPIKE_AVG_MAX;
    a->len = len;
    spike_avg_reset(a);
}

void spike_avg_reset(spike_avg_t *a)
{
    a->sum = 0.0f;
    a->n   = 0;
    a->idx = 0;
}

void spike_avg_push(spike_avg_t *a, float x)
{
    if (a->n == a->len) a->sum -= a->buf[a->idx];
    else                a->n++;
    a->buf[a->idx] = x;
    a->sum += x;
    a->idx = (uint8_t)((a->idx + 1u) % a->len);
}

bool spike_avg_full(const spike_avg_t *a)
{
    return a->n == a->len;
}

float spike_avg_value(const spike_avg_t *a)
{
    return a->n ? a->sum / (float)a->n : 0.0f;
}

bool spike_stall_update(spike_stall_t *s, bool over)
{
    if (over) {
        if (s->count < s->trip) s->count++;
    } else if (s->count > 0) {
        s->count--;
    }
    return s->trip > 0 && s->count >= s->trip;
}

float spike_slew(float cur, float target, float step)
{
    if (target > cur + step) return cur + step;
    if (target < cur - step) return cur - step;
    return target;
}

void spike_levels(float duty, bool coast, uint16_t top,
                  uint16_t *in1, uint16_t *in2)
{
    const uint32_t full = (uint32_t)top + 1u;

    if (!(duty == duty)) duty = 0.0f;          /* NaN -> stop */
    if (duty >  1.0f) duty =  1.0f;
    if (duty < -1.0f) duty = -1.0f;

    if (duty == 0.0f) {
        *in1 = *in2 = coast ? 0u : (uint16_t)full;
        return;
    }

    float a = duty > 0.0f ? duty : -duty;
    /* PWM'd pin is HIGH (brake) for the off part: (1 - |duty|) of the period */
    uint32_t high = (uint32_t)((1.0f - a) * (float)full + 0.5f);
    if (high > full) high = full;

    if (duty > 0.0f) { *in1 = (uint16_t)full; *in2 = (uint16_t)high; }
    else             { *in2 = (uint16_t)full; *in1 = (uint16_t)high; }
}

bool spike_winding_current(float i_sup_a, float duty_abs, float min_duty,
                           float *i_motor_a)
{
    if (duty_abs < min_duty || duty_abs <= 0.0f) {
        *i_motor_a = 0.0f;
        return false;
    }
    float i = i_sup_a / duty_abs;
    *i_motor_a = i > 0.0f ? i : 0.0f;
    return true;
}

float spike_torque_kgcm(float i_motor_a, float i_noload_a,
                        float i_stall_a, float t_stall_kgcm)
{
    if (i_stall_a <= i_noload_a || i_motor_a <= i_noload_a) return 0.0f;
    return t_stall_kgcm * (i_motor_a - i_noload_a) / (i_stall_a - i_noload_a);
}

bool spike_debounce(spike_debounce_t *d, bool raw_pressed)
{
    if (raw_pressed) {
        d->pressed = true;
        d->cnt = 0;
    } else if (d->pressed) {
        if (++d->cnt >= d->release_ticks) { d->pressed = false; d->cnt = 0; }
    }
    return d->pressed;
}

float spike_limit_gate(float duty, bool up_pressed, bool down_pressed)
{
    if (duty > 0.0f && down_pressed) return 0.0f;
    if (duty < 0.0f && up_pressed)   return 0.0f;
    return duty;
}

float spike_ntc_c(float v_node, float v_supply, float r_fixed,
                  float r25, float beta)
{
    if (!(v_supply > 0.0f) || !(v_node > 0.005f * v_supply)
        || !(v_node < 0.995f * v_supply))
        return NAN;
    float r_ntc = r_fixed * (v_supply / v_node - 1.0f);
    float inv_t = 1.0f / 298.15f + logf(r_ntc / r25) / beta;
    return 1.0f / inv_t - 273.15f;
}
