/*
 * battery.c - battery energy counter: INA226 + energy kept in flash
 *
 * See battery.h. Task `battery`:
 *   every BATTERY_POLL_MS: read shunt + bus voltage (one locked I2C0
 *   transaction each), I = Vshunt / R, P = V * I,
 *   energy -= P * dt, charge -= I * dt (dt measured with time_us_64()),
 *   clamp to 0 .. capacity, save to flash when it changed by
 *   BATTERY_SAVE_STEP_WH or after BATTERY_SAVE_PERIOD_S.
 *
 * INA226 runs continuously: 16-sample average, 1.1 ms bus + 1.1 ms shunt
 * conversion -> a new averaged value every 35 ms, so each 100 ms poll sees
 * an average, not a single spike. Current is computed from the shunt
 * register directly (no calibration register needed).
 *
 * Flash storage is in battery_log.c (Pico SDK hardware_flash +
 * flash_safe_execute): about 1 ms stall per save, plus about 50 ms once every
 * 128 saves when a sector is erased. Saves are rare (every 0.5 % of capacity).
 */
#include "battery.h"

#include <math.h>
#include <string.h>

#include "hardware/i2c.h"
#include "i2c_bus.h"
#include "pico/time.h"
#include "task.h"

#include "battery_log.h"

#define BATTERY_I2C i2c0
#define I2C_TIMEOUT_US 2000
#define I2C_LOCK_TIMEOUT_MS 10
#define REPROBE_MS 1000
#define CONFIG_CHECK_MS 5000
#define MAX_CONSEC_ERRORS 10
#define MAX_DT_S 2.0 // longer gaps (task starved) are counted as 2 s

// INA226 registers
#define REG_CONFIG 0x00
#define REG_SHUNT 0x01 // signed, 2.5 uV/LSB
#define REG_BUS 0x02   // 1.25 mV/LSB
#define REG_MFG_ID 0xFE
#define REG_DIE_ID 0xFF
#define MFG_ID_TI 0x5449
#define DIE_ID_INA226 0x2260

#define CFG_RESET 0x8000
// bit 14 always reads 1 | AVG 16 (010) | VBUSCT 1.1 ms (100) |
// VSHCT 1.1 ms (100) | MODE shunt + bus continuous (111)
#define CFG_VALUE (0x4000 | (2u << 9) | (4u << 6) | (4u << 3) | 7u)

#define SHUNT_LSB_V 2.5e-6f
#define BUS_LSB_V 1.25e-3f

#if BATTERY_CURRENT_INVERT
#define CURRENT_SIGN (-1.0f)
#else
#define CURRENT_SIGN (1.0f)
#endif

// ---- State -----------------------------------------------------------------

static battery_status_t s_status; // guarded by taskENTER_CRITICAL
static TaskHandle_t s_task;

// Requests from other tasks (guarded by taskENTER_CRITICAL).
enum { REQ_NONE, REQ_FULL, REQ_SET };
static int s_req;
static double s_req_wh;
static bool s_req_save;

// Owned by the battery task (and battery_start before the scheduler).
static double s_energy_wh, s_charge_ah;
static double s_saved_wh;
static uint64_t s_saved_us;

// ---- I2C (one locked transaction each) ------------------------------------

static void count(uint32_t *field) {
  taskENTER_CRITICAL();
  (*field)++;
  taskEXIT_CRITICAL();
}

static bool bus_lock(void) {
  if (i2c_bus0_lock(pdMS_TO_TICKS(I2C_LOCK_TIMEOUT_MS)))
    return true;
  count(&s_status.lock_timeouts);
  return false;
}

static bool reg_write(uint8_t reg, uint16_t val) {
  uint8_t buf[3] = {reg, (uint8_t)(val >> 8), (uint8_t)val};
  if (!bus_lock())
    return false;
  bool ok = i2c_write_timeout_us(BATTERY_I2C, BATTERY_INA226_ADDR, buf, 3,
                                 false, I2C_TIMEOUT_US) == 3;
  i2c_bus0_unlock();
  if (!ok)
    count(&s_status.i2c_errors);
  return ok;
}

// Pointer write + read as one locked transaction (repeated start).
static bool reg_read(uint8_t reg, uint16_t *val) {
  uint8_t buf[2];
  if (!bus_lock())
    return false;
  bool ok = i2c_write_timeout_us(BATTERY_I2C, BATTERY_INA226_ADDR, &reg, 1,
                                 true, I2C_TIMEOUT_US) == 1 &&
            i2c_read_timeout_us(BATTERY_I2C, BATTERY_INA226_ADDR, buf, 2,
                                false, I2C_TIMEOUT_US) == 2;
  i2c_bus0_unlock();
  if (!ok) {
    count(&s_status.i2c_errors);
    return false;
  }
  *val = (uint16_t)((buf[0] << 8) | buf[1]);
  return true;
}

static bool ina226_setup(void) {
  uint16_t mfg, die;
  if (!reg_read(REG_MFG_ID, &mfg) || !reg_read(REG_DIE_ID, &die) ||
      mfg != MFG_ID_TI || die != DIE_ID_INA226)
    return false;
  if (!reg_write(REG_CONFIG, CFG_RESET))
    return false;
  vTaskDelay(pdMS_TO_TICKS(2));
  uint16_t cfg;
  return reg_write(REG_CONFIG, CFG_VALUE) && reg_read(REG_CONFIG, &cfg) &&
         cfg == CFG_VALUE;
}

// ---- Flash (battery_log.c) -------------------------------------------------

static void save(uint32_t flags) {
  if (!battery_log_save(s_energy_wh, s_charge_ah, flags)) {
    count(&s_status.save_fail);
    return;
  }
  s_saved_wh = s_energy_wh;
  s_saved_us = time_us_64();
  taskENTER_CRITICAL();
  s_status.saves++;
  s_status.seq = battery_log_seq();
  taskEXIT_CRITICAL();
}

// ---- Task ------------------------------------------------------------------

static double clampd(double x, double hi) {
  return x < 0.0 ? 0.0 : (x > hi ? hi : x);
}

static void publish(float v, float i, double used_wh) {
  taskENTER_CRITICAL();
  s_status.bus_v = v;
  s_status.current_a = i;
  s_status.power_w = v * i;
  s_status.energy_wh = s_energy_wh;
  s_status.charge_ah = s_charge_ah;
  s_status.soc = (float)(s_energy_wh / BATTERY_CAPACITY_WH);
  s_status.used_wh = used_wh;
  taskEXIT_CRITICAL();
}

static void battery_task(void *arg) {
  (void)arg;
  const uint64_t poll_us = (uint64_t)BATTERY_POLL_MS * 1000u;
  uint64_t next_poll = time_us_64();
  uint64_t last_us = 0;  // 0 = no previous sample to integrate from
  uint64_t next_probe = 0, next_cfg_check = 0;
  int errors = 0;
  bool ok = false;
  double used_wh = 0.0;
  float v = 0.0f, i = 0.0f;

  for (;;) {
    uint64_t now = time_us_64();
    if (next_poll > now) {
      uint32_t ms = (uint32_t)((next_poll - now + 999u) / 1000u);
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms) ? pdMS_TO_TICKS(ms) : 1);
    }

    // ---- requests from other tasks
    int req;
    double req_wh;
    bool req_save;
    taskENTER_CRITICAL();
    req = s_req;
    req_wh = s_req_wh;
    req_save = s_req_save;
    s_req = REQ_NONE;
    s_req_save = false;
    taskEXIT_CRITICAL();

    if (req == REQ_FULL) {
      s_energy_wh = BATTERY_CAPACITY_WH;
      s_charge_ah = BATTERY_CAPACITY_AH;
      publish(v, i, used_wh);
      save(BATLOG_FLAG_SET_FULL);
    } else if (req == REQ_SET) {
      s_energy_wh = clampd(req_wh, BATTERY_CAPACITY_WH);
      s_charge_ah = BATTERY_CAPACITY_AH * s_energy_wh / BATTERY_CAPACITY_WH;
      publish(v, i, used_wh);
      save(BATLOG_FLAG_SET_MANUAL);
    } else if (req_save) {
      save(0);
    }

    now = time_us_64();
    if (now < next_poll)
      continue; // woken early by a request
    next_poll += poll_us;
    if (next_poll < now)
      next_poll = now + poll_us; // fell behind (long flash erase)

    // ---- (re)probe the INA226
    if (!ok) {
      if (now < next_probe)
        continue;
      ok = ina226_setup();
      next_probe = now + REPROBE_MS * 1000u;
      next_cfg_check = now + CONFIG_CHECK_MS * 1000u;
      errors = 0;
      last_us = 0;
      taskENTER_CRITICAL();
      s_status.sensor_ok = ok;
      taskEXIT_CRITICAL();
      if (!ok)
        continue;
    }

    // A brown-out resets the INA226 to its default config: check now and then.
    if (now >= next_cfg_check) {
      uint16_t cfg;
      next_cfg_check = now + CONFIG_CHECK_MS * 1000u;
      if (reg_read(REG_CONFIG, &cfg) && cfg != CFG_VALUE) {
        ok = false;
        continue;
      }
    }

    // ---- read and integrate
    uint16_t raw_shunt, raw_bus;
    if (!reg_read(REG_SHUNT, &raw_shunt) || !reg_read(REG_BUS, &raw_bus)) {
      if (++errors >= MAX_CONSEC_ERRORS) {
        ok = false;
        taskENTER_CRITICAL();
        s_status.sensor_ok = false;
        taskEXIT_CRITICAL();
      }
      continue; // the gap is integrated with the next good reading
    }
    errors = 0;

    int16_t shunt = (int16_t)raw_shunt;
    if (shunt >= 32767 || shunt <= -32767)
      count(&s_status.saturated);
    i = CURRENT_SIGN * (float)shunt * SHUNT_LSB_V / BATTERY_SHUNT_OHM;
    v = (float)raw_bus * BUS_LSB_V;

    uint64_t t = time_us_64();
    if (last_us != 0) {
      double dt = (double)(t - last_us) * 1e-6;
      if (dt > MAX_DT_S)
        dt = MAX_DT_S;
      double de_wh = (double)v * (double)i * dt / 3600.0;
      s_energy_wh = clampd(s_energy_wh - de_wh, BATTERY_CAPACITY_WH);
      s_charge_ah =
          clampd(s_charge_ah - (double)i * dt / 3600.0, BATTERY_CAPACITY_AH);
      used_wh += de_wh;
    }
    last_us = t;

    publish(v, i, used_wh);
    taskENTER_CRITICAL();
    s_status.samples++;
    taskEXIT_CRITICAL();

    // ---- save when it changed enough, or changed at all for a long time
    double diff = fabs(s_energy_wh - s_saved_wh);
    if (diff >= BATTERY_SAVE_STEP_WH ||
        (diff > 0.0 &&
         t - s_saved_us >= (uint64_t)BATTERY_SAVE_PERIOD_S * 1000000u))
      save(0);
  }
}

// ---- API -------------------------------------------------------------------

bool battery_start(UBaseType_t priority) {
  memset(&s_status, 0, sizeof s_status);

  // Finds the newest saved record; refuses to save if the program reaches
  // into the log area (save_fail counts up then).
  battery_log_init();

  batlog_record_t r;
  if (battery_log_load(&r)) {
    s_energy_wh = clampd(r.energy_wh, BATTERY_CAPACITY_WH);
    s_charge_ah = clampd(r.charge_ah, BATTERY_CAPACITY_AH);
    s_status.restored = true;
  } else {
    // Nothing saved yet: assume full. Call battery_set_full() after the
    // first charge (or battery_set_energy()) to make it right.
    s_energy_wh = BATTERY_CAPACITY_WH;
    s_charge_ah = BATTERY_CAPACITY_AH;
  }
  s_saved_wh = s_energy_wh;
  s_saved_us = time_us_64();
  s_status.energy_wh = s_energy_wh;
  s_status.charge_ah = s_charge_ah;
  s_status.soc = (float)(s_energy_wh / BATTERY_CAPACITY_WH);
  s_status.seq = battery_log_seq();

  i2c_bus0_init(); // shared I2C0 (idempotent, before the scheduler)

  return xTaskCreate(battery_task, "battery", 1024, NULL, priority, &s_task) ==
         pdPASS;
}

void battery_get_latest(battery_status_t *out) {
  taskENTER_CRITICAL();
  *out = s_status;
  taskEXIT_CRITICAL();
}

static void request(int req, double wh, bool save_req) {
  taskENTER_CRITICAL();
  if (req != REQ_NONE) {
    s_req = req;
    s_req_wh = wh;
  }
  if (save_req)
    s_req_save = true;
  taskEXIT_CRITICAL();
  if (s_task)
    xTaskNotifyGive(s_task);
}

void battery_set_full(void) { request(REQ_FULL, 0.0, false); }

void battery_set_energy(double energy_wh) {
  request(REQ_SET, energy_wh, false);
}

void battery_save_now(void) { request(REQ_NONE, 0.0, true); }
