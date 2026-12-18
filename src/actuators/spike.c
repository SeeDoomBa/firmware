/*
 * spike.c - spike motor task: DRV8871 PWM + INA219 current + torque estimate
 *
 * Port of the Nano/DRV8871 bench sketch to the Pico 2 W + FreeRTOS project.
 * What changed against the sketch:
 *  - The current sensor is no longer a low-side shunt sampled mid drive window
 *    (instantaneous FULL motor current). It is an INA219 in the 12 V feed, whose
 *    delta-sigma ADC averages over 8.5 ms. With slow decay the supply only
 *    carries current during the drive part of the period, so the average supply
 *    current is |duty| x motor current: we now divide by duty.
 *  - The reading is only valid at steady duty (not while slewing) and at
 *    |duty| >= SPIKE_MIN_MEASURE_DUTY.
 *  - Both directions, slewed duty, brake/coast stop, stall guard, faults.
 *  - INA219 shares I2C0 with the IMU, ADS1115 and battery INA226: every
 *    transaction holds i2c_bus0_lock().
 */
#include "spike.h"
#include "spike_calc.h"

#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/i2c.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "i2c_bus.h"
#include "ads1115.h"

#if SPIKE_INA219_ADDR == 0x40
#error "0x40 is the battery INA226: strap the spike INA219 to another address (A0 bridged = 0x41)"
#endif
#if SPIKE_INA219_ADDR == 0x48 || SPIKE_INA219_ADDR == 0x6A || SPIKE_INA219_ADDR == 0x6B
#error "SPIKE_INA219_ADDR clashes with the ADS1115 (0x48) or the IMU (0x6A/0x6B)"
#endif

#ifndef SPIKE_I2C
#define SPIKE_I2C              i2c0          /* the bus behind i2c_bus0_*() */
#endif
#define I2C_LOCK_TIMEOUT        pdMS_TO_TICKS(10)  /* i2c_bus0_lock() takes ticks */
#ifdef I2C_BUS0_XFER_TIMEOUT_US
#define I2C_XFER_TIMEOUT_US    I2C_BUS0_XFER_TIMEOUT_US
#else
#define I2C_XFER_TIMEOUT_US    5000
#endif

/* INA219 registers */
#define INA219_REG_CONFIG      0x00
#define INA219_REG_SHUNT       0x01
#define INA219_REG_BUS         0x02
#define INA219_RESET           0x8000u
/* BRNG 16 V | PGA /8 (+-320 mV) | BADC 16 avg | SADC 16 avg | shunt+bus continuous
 * = 0x1E67. 8.5 ms per conversion, new shunt+bus pair every ~17 ms.
 * Shunt LSB is 10 uV at any PGA setting, so /8 costs no resolution. */
#define INA219_CONFIG          0x1E67u
#define INA219_SHUNT_LSB_V     10e-6f
#define INA219_SHUNT_SAT_RAW   31990         /* full scale +-32000 counts */
#define INA219_BUS_LSB_V       0.004f

#define SENSE_FAIL_LIMIT       10
#define PROBE_PERIOD_MS        1000
#define CONFIG_CHECK_MS        5000
#define ZERO_SETTLE_TICKS      5             /* at 0 duty before averaging */
#define ZERO_TICKS             10            /* averaged readings for the offset */
#define STALL_TRIP_TICKS       (SPIKE_STALL_TIME_MS / SPIKE_PERIOD_MS)
#define NTC_EVERY_TICKS        (SPIKE_NTC_PERIOD_MS / SPIKE_PERIOD_MS)
#define NTC_AVG                4                  /* 2 s average */

/* ---- shared with the API (under s_mutex) ---- */
static SemaphoreHandle_t s_mutex;
static spike_status_t    s_status;
static float s_cmd_duty;
static bool  s_cmd_coast;
static float s_limit_a   = SPIKE_CURRENT_LIMIT_A;
static float s_no_load_a = SPIKE_NO_LOAD_CURRENT_A;
static bool  s_zero_req;
static bool  s_clear_req;

/* ---- task only ---- */
static uint16_t s_top;
static uint32_t s_i2c_errors, s_lock_timeouts, s_saturated;

/* ================= INA219 ================= */

static bool ina_write(uint8_t reg, uint16_t v)
{
    uint8_t b[3] = { reg, (uint8_t)(v >> 8), (uint8_t)v };
    if (!i2c_bus0_lock(I2C_LOCK_TIMEOUT)) { s_lock_timeouts++; return false; }
    int r = i2c_write_blocking_until(SPIKE_I2C, SPIKE_INA219_ADDR, b, 3, false,
                                     make_timeout_time_us(I2C_XFER_TIMEOUT_US));
    i2c_bus0_unlock();
    if (r != 3) { s_i2c_errors++; return false; }
    return true;
}

static bool ina_read(uint8_t reg, uint16_t *v)
{
    uint8_t b[2];
    if (!i2c_bus0_lock(I2C_LOCK_TIMEOUT)) { s_lock_timeouts++; return false; }
    int r = i2c_write_blocking_until(SPIKE_I2C, SPIKE_INA219_ADDR, &reg, 1, true,
                                     make_timeout_time_us(I2C_XFER_TIMEOUT_US));
    if (r == 1)
        r = i2c_read_blocking_until(SPIKE_I2C, SPIKE_INA219_ADDR, b, 2, false,
                                    make_timeout_time_us(I2C_XFER_TIMEOUT_US));
    i2c_bus0_unlock();
    if (r != 2) { s_i2c_errors++; return false; }
    *v = (uint16_t)((b[0] << 8) | b[1]);
    return true;
}

/* The INA219 has no ID register: reset, write config, read it back. */
static bool ina_setup(void)
{
    if (!ina_write(INA219_REG_CONFIG, INA219_RESET)) return false;
    vTaskDelay(pdMS_TO_TICKS(2));
    if (!ina_write(INA219_REG_CONFIG, INA219_CONFIG)) return false;
    uint16_t v;
    return ina_read(INA219_REG_CONFIG, &v) && v == INA219_CONFIG;
}

static bool ina_sample(float *i_a, float *bus_v, bool *sat)
{
    uint16_t sh, bus;
    if (!ina_read(INA219_REG_SHUNT, &sh) || !ina_read(INA219_REG_BUS, &bus))
        return false;
    int16_t raw = (int16_t)sh;
    *sat   = raw >= INA219_SHUNT_SAT_RAW || raw <= -INA219_SHUNT_SAT_RAW
          || (bus & 0x0001u);                       /* OVF */
    *i_a   = (float)raw * INA219_SHUNT_LSB_V / SPIKE_SHUNT_OHM;
    *bus_v = (float)(bus >> 3) * INA219_BUS_LSB_V;
    return true;
}

/* ================= NTC on ADS1115 AIN3 ================= */

/* One reading. Holds the ADS1115 device lock ~2-4 ms (motor reads wait). */
static bool ntc_read_volts(float *v)
{
    int16_t raw;
    if (!ads1115_read_single(ADS1115_ADDR_GND, SPIKE_NTC_ADS_CHANNEL,
                             ADS1115_FSR_4V096, &raw))
        return false;
    *v = ads1115_raw_to_volts(raw, ADS1115_FSR_4V096);
    return true;
}

/* ================= PWM ================= */

static void pwm_pin_init(uint pin)
{
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv(&c, 1.0f);
    pwm_config_set_wrap(&c, s_top);
    pwm_init(slice, &c, false);
    pwm_set_gpio_level(pin, 0);                     /* low = coast */
    pwm_set_enabled(slice, true);
}

static void apply(float duty, bool coast)
{
    uint16_t in1, in2;
    spike_levels(SPIKE_INVERT ? -duty : duty, coast, s_top, &in1, &in2);
    pwm_set_gpio_level(SPIKE_PIN_IN1, in1);
    pwm_set_gpio_level(SPIKE_PIN_IN2, in2);
}

/* ================= limit switches ================= */

static void limit_pin_init(uint pin)
{
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);        /* external 10k pull-down; the internal one
                                       makes RP2350 erratum E9 worse */
}

static bool limit_raw(uint pin)
{
    return gpio_get(pin) == (SPIKE_LIMIT_ACTIVE_HIGH ? 1 : 0);
}

/* ================= task ================= */

static void spike_task(void *arg)
{
    (void)arg;
    const float step = SPIKE_SLEW_PER_S * (float)SPIKE_PERIOD_MS / 1000.0f;

    float duty = 0.0f, d1 = 0.0f, d2 = 0.0f;   /* now, applied last tick, tick before */
    float offset = 0.0f, i_sup = 0.0f, bus_v = 0.0f;
    bool  sensor_ok = false;
    uint32_t fail = 0;
    uint8_t  faults = 0;
    TickType_t last_probe = 0, last_cfg = 0;
    bool  first_probe = true;

    bool  zeroing = true;                      /* measure the offset at start */
    uint16_t zero_wait = 0, zero_n = 0;
    float zero_sum = 0.0f;

    spike_avg_t avg;
    spike_avg_init(&avg, SPIKE_FILTER_TICKS);
    spike_stall_t stall = { 0, STALL_TRIP_TICKS };
    spike_avg_t ntc_avg;
    spike_avg_init(&ntc_avg, NTC_AVG);
    uint16_t ntc_tick = 0;
    float ntc_v = 0.0f, temp_c = NAN;
    uint32_t ntc_errors = 0;
    spike_debounce_t deb_up   = { SPIKE_LIMIT_RELEASE_TICKS, 0, false };
    spike_debounce_t deb_down = { SPIKE_LIMIT_RELEASE_TICKS, 0, false };

    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SPIKE_PERIOD_MS));
        TickType_t now = xTaskGetTickCount();

        /* ---- commands ---- */
        float target, limit, no_load;
        bool  coast, zero_req, clear_req;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        target  = s_cmd_duty;   coast = s_cmd_coast;
        limit   = s_limit_a;    no_load = s_no_load_a;
        zero_req = s_zero_req;  s_zero_req = false;
        clear_req = s_clear_req; s_clear_req = false;
        xSemaphoreGive(s_mutex);

        if (clear_req) { faults = 0; stall.count = 0; fail = 0; }
        if (zero_req)  { zeroing = true; zero_wait = 0; zero_n = 0; zero_sum = 0.0f; }

        /* ---- sensor ---- */
        float i_raw = 0.0f;
        bool  got = false, sat = false;
#if SPIKE_CURRENT_SENSE
        if (!sensor_ok) {
            if (first_probe || now - last_probe >= pdMS_TO_TICKS(PROBE_PERIOD_MS)) {
                first_probe = false;
                last_probe = now;
                sensor_ok = ina_setup();
                if (sensor_ok) { fail = 0; last_cfg = now; }
            }
        } else if (now - last_cfg >= pdMS_TO_TICKS(CONFIG_CHECK_MS)) {
            last_cfg = now;                         /* brown-out -> config lost */
            uint16_t v;
            if (ina_read(INA219_REG_CONFIG, &v) && v != INA219_CONFIG)
                sensor_ok = ina_setup();
        }
        if (sensor_ok) {
            got = ina_sample(&i_raw, &bus_v, &sat);
            if (got) {
                fail = 0;
            } else if (++fail >= SENSE_FAIL_LIMIT) {
                sensor_ok = false;
                faults |= SPIKE_FAULT_SENSE;
            }
        }
        if (got && sat) { s_saturated++; faults |= SPIKE_FAULT_SATURATED; }
#else
        (void)first_probe; (void)last_probe; (void)last_cfg; (void)sat;
        zeroing = false;
#endif

        /* ---- zero-current offset: motor held at 0, then average ---- */
        if (zeroing && sensor_ok) {
            if (duty == 0.0f && d1 == 0.0f) {
                if (zero_wait < ZERO_SETTLE_TICKS) {
                    zero_wait++;
                } else if (got) {
                    zero_sum += i_raw;
                    if (++zero_n >= ZERO_TICKS) {
                        offset  = zero_sum / (float)zero_n;
                        zeroing = false;
                    }
                }
            }
        }

        if (got) i_sup = i_raw - offset;

        /* ---- winding current, measured over the last tick at d1 ---- */
        float i_mot = 0.0f;
        bool  valid = false;
        if (got && !zeroing) {
            bool steady = fabsf(d1 - d2) <= 0.001f;
            valid = steady && spike_winding_current(i_sup, fabsf(d1),
                                                    SPIKE_MIN_MEASURE_DUTY, &i_mot);
            if (valid) spike_avg_push(&avg, i_mot);
            else       spike_avg_reset(&avg);
        } else if (!got) {
            spike_avg_reset(&avg);
        }
        bool  filt_ok = spike_avg_full(&avg);
        float i_filt  = filt_ok ? spike_avg_value(&avg) : 0.0f;

        float torque = 0.0f;
        if (filt_ok) {
            torque = spike_torque_kgcm(i_filt, no_load, SPIKE_STALL_CURRENT_A,
                                       SPIKE_STALL_TORQUE_KGCM);
            if (d1 < 0.0f) torque = -torque;
        }

        /* ---- stall guard ---- */
        if (spike_stall_update(&stall, filt_ok && i_filt > limit))
            faults |= SPIKE_FAULT_STALL;

        /* ---- NTC (slow; runs whether or not the motor moves) ---- */
#if SPIKE_NTC_ENABLE
        if (++ntc_tick >= NTC_EVERY_TICKS) {
            ntc_tick = 0;
            float v;
            if (ntc_read_volts(&v)) {
                ntc_v = v;
                float t = spike_ntc_c(v, SPIKE_NTC_SUPPLY_V, SPIKE_NTC_RFIXED_OHM,
                                      SPIKE_NTC_R25_OHM, SPIKE_NTC_BETA);
                if (isnan(t)) { spike_avg_reset(&ntc_avg); temp_c = NAN; }
                else          { spike_avg_push(&ntc_avg, t); temp_c = spike_avg_value(&ntc_avg); }
            } else {
                ntc_errors++;
            }
        }
#else
        (void)ntc_tick; (void)ntc_read_volts;
#endif

        /* ---- limit switches ---- */
        bool up   = spike_debounce(&deb_up,   limit_raw(SPIKE_PIN_LIMIT_UP));
        bool down = spike_debounce(&deb_down, limit_raw(SPIKE_PIN_LIMIT_DOWN));
        if (up && down) faults |= SPIKE_FAULT_LIMITS;
        bool blocked = spike_limit_gate(target, up, down) == 0.0f && target != 0.0f;

        /* ---- output ---- */
        bool allow = faults == 0 && !zeroing
#if SPIKE_CURRENT_SENSE
                  && sensor_ok
#endif
                  ;
        float want = spike_limit_gate(allow ? target : 0.0f, up, down);
        if (faults) {
            duty = 0.0f;                            /* fault: brake at once */
        } else {
            duty = spike_limit_gate(duty, up, down);  /* at a limit: brake at once */
            duty = spike_slew(duty, want, step);
        }
        apply(duty, coast && duty == 0.0f && !faults);

        d2 = d1;
        d1 = duty;

        /* ---- publish ---- */
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        s_status.sensor_ok       = sensor_ok;
        s_status.zeroing         = zeroing;
        s_status.ntc_v           = ntc_v;
        s_status.temp_c          = temp_c;
        s_status.ntc_errors      = ntc_errors;
        s_status.limit_up        = up;
        s_status.limit_down      = down;
        s_status.blocked         = blocked;
        s_status.duty_target     = target;
        s_status.duty            = duty;
        s_status.bus_v           = bus_v;
        s_status.i_sup_a         = i_sup;
        s_status.i_valid         = valid;
        s_status.i_motor_a       = i_mot;
        s_status.i_motor_filt_a  = i_filt;
        s_status.torque_kgcm     = torque;
        s_status.torque_nm       = torque * SPIKE_KGCM_TO_NM;
        s_status.offset_a        = offset;
        s_status.no_load_a       = no_load;
        s_status.current_limit_a = limit;
        s_status.faults          = faults;
        s_status.over_count      = stall.count;
        s_status.i2c_errors      = s_i2c_errors;
        s_status.lock_timeouts   = s_lock_timeouts;
        s_status.saturated       = s_saturated;
        s_status.seq++;
        xSemaphoreGive(s_mutex);
    }
}

/* ================= API ================= */

bool spike_start(UBaseType_t prio)
{
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) return false;

    uint32_t top = clock_get_hz(clk_sys) / SPIKE_PWM_HZ - 1u;   /* 6249 at 150 MHz */
    if (top > 65534u) top = 65534u;                              /* level = top+1 must fit */
    s_top = (uint16_t)top;
    pwm_pin_init(SPIKE_PIN_IN1);
    pwm_pin_init(SPIKE_PIN_IN2);                                 /* both low: coast */
    limit_pin_init(SPIKE_PIN_LIMIT_UP);
    limit_pin_init(SPIKE_PIN_LIMIT_DOWN);

#if SPIKE_CURRENT_SENSE || SPIKE_NTC_ENABLE
    i2c_bus0_init();                                             /* idempotent */
#endif
#if SPIKE_NTC_ENABLE
    if (!ads1115_init()) return false;                           /* device lock */
#endif
    return xTaskCreate(spike_task, "spike", 1024, NULL, prio, NULL) == pdPASS;
}

void spike_set_duty(float duty)
{
    if (!(duty == duty)) duty = 0.0f;
    if (duty >  1.0f) duty =  1.0f;
    if (duty < -1.0f) duty = -1.0f;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_cmd_duty  = duty;
    s_cmd_coast = false;
    xSemaphoreGive(s_mutex);
}

void spike_stop(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_cmd_duty = 0.0f; s_cmd_coast = false;
    xSemaphoreGive(s_mutex);
}

void spike_coast(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_cmd_duty = 0.0f; s_cmd_coast = true;
    xSemaphoreGive(s_mutex);
}

void spike_set_current_limit(float amps)
{
    if (!(amps == amps)) return;
    if (amps < SPIKE_CURRENT_LIMIT_MIN_A) amps = SPIKE_CURRENT_LIMIT_MIN_A;
    if (amps > SPIKE_CURRENT_LIMIT_MAX_A) amps = SPIKE_CURRENT_LIMIT_MAX_A;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_limit_a = amps;
    xSemaphoreGive(s_mutex);
}

void spike_set_no_load_current(float amps)
{
    if (!(amps == amps) || amps < 0.0f || amps >= SPIKE_STALL_CURRENT_A) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_no_load_a = amps;
    xSemaphoreGive(s_mutex);
}

void spike_zero_current(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_zero_req = true;
    xSemaphoreGive(s_mutex);
}

void spike_clear_faults(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_cmd_duty  = 0.0f;
    s_clear_req = true;
    xSemaphoreGive(s_mutex);
}

void spike_get_latest(spike_status_t *out)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_status;
    xSemaphoreGive(s_mutex);
}
