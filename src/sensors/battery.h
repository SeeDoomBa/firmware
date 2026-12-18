/*
 * battery.h - battery energy counter (INA226 on the shared I2C0 bus)
 *
 * Task `battery` reads the INA226 bus voltage and shunt voltage every
 * BATTERY_POLL_MS, integrates power and current over time, and keeps the
 * energy (Wh) and charge (Ah) left in the battery. The value is saved to the
 * last BATTERY_FLASH_SECTORS sectors of the Pico 2 flash and restored by
 * battery_start(), so it survives power-off and reflashing (as long as the
 * program does not grow into those sectors).
 *
 * Wiring assumed: INA226 SDA/SCL on I2C0 (GP4/GP5, shared with the ADS1115
 * and the IMU), A0 = A1 = GND -> address 0x40, shunt in the battery lead so
 * all robot current goes through it, VBUS on the battery + side.
 */
#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

// ---- Settings (override with -D or before including) ----------------------

#ifndef BATTERY_INA226_ADDR
#define BATTERY_INA226_ADDR 0x40 // A0, A1 to GND
#endif

// Shunt resistance: the board's shunt is marked "R002" = 0.002 ohm.
// Full scale 81.92 mV / 0.002 = 40.96 A, resolution 2.5 uV / 0.002 =
// 1.25 mA per LSB, loss at 5 A = 50 mW.
#ifndef BATTERY_SHUNT_OHM
#define BATTERY_SHUNT_OHM 0.002f
#endif

// Full battery: 12.8 V nominal, 2 Ah, 25.6 Wh.
#ifndef BATTERY_NOMINAL_V
#define BATTERY_NOMINAL_V 12.8
#endif
#ifndef BATTERY_CAPACITY_AH
#define BATTERY_CAPACITY_AH 2.0
#endif
#ifndef BATTERY_CAPACITY_WH
#define BATTERY_CAPACITY_WH (BATTERY_CAPACITY_AH * BATTERY_NOMINAL_V) // 25.6
#endif

// 1 if the INA226 reads negative current while the robot discharges
// (shunt wired the other way round).
#ifndef BATTERY_CURRENT_INVERT
#define BATTERY_CURRENT_INVERT 0
#endif

#ifndef BATTERY_POLL_MS
#define BATTERY_POLL_MS 100
#endif

// Save to flash when the energy has changed by this much since the last
// save (0.5 % of capacity), or after BATTERY_SAVE_PERIOD_S if it changed at
// all. A power cut loses at most this much counting.
#ifndef BATTERY_SAVE_STEP_WH
#define BATTERY_SAVE_STEP_WH (BATTERY_CAPACITY_WH * 0.005)
#endif
#ifndef BATTERY_SAVE_PERIOD_S
#define BATTERY_SAVE_PERIOD_S 600
#endif

// Flash sectors used for the log: BATTERY_FLASH_SECTORS in battery_log.h
// (default 2 x 4 KB = 256 records, at the very end of flash).

// ---- Status ----------------------------------------------------------------

typedef struct {
  bool sensor_ok;      // INA226 answering and configured
  bool restored;       // energy was loaded from flash at start-up
  float bus_v;         // battery voltage (V)
  float current_a;     // + = discharging, - = charging (A)
  float power_w;       // bus_v * current_a (W)
  double energy_wh;    // energy left (Wh), 0 .. BATTERY_CAPACITY_WH
  double charge_ah;    // charge left (Ah), 0 .. BATTERY_CAPACITY_AH
  float soc;           // energy_wh / BATTERY_CAPACITY_WH, 0 .. 1
  double used_wh;      // energy taken out since start-up (Wh)
  uint32_t seq;        // record number of the last save
  uint32_t saves;      // saves since start-up
  uint32_t save_fail;  // flash writes that failed
  uint32_t i2c_errors; // failed INA226 transfers
  uint32_t lock_timeouts; // I2C0 bus lock not obtained in time
  uint32_t saturated;  // readings with the shunt ADC at full scale
  uint32_t samples;    // readings integrated
} battery_status_t;

// Restores the saved energy from flash, sets up I2C0 and creates the task.
// Call before vTaskStartScheduler(). Returns false if the task could not be
// created.
bool battery_start(UBaseType_t priority);

// Latest status (any task).
void battery_get_latest(battery_status_t *out);

// The battery has just been charged full: energy = capacity, saved at once.
void battery_set_full(void);

// Set the energy left by hand (Wh, clamped); charge is scaled to match.
// Saved at once.
void battery_set_energy(double energy_wh);

// Save now (e.g. before switching off). Returns at once; the battery task
// writes the flash.
void battery_save_now(void);

#endif
