/*
 * i2c_bus.h - shared I2C0 bus (GP4 SDA, GP5 SCL, 400 kHz).
 *
 * I2C0 is used by the IMU (LSM6DS3TR-C, 0x6A) and the ADS1115 (U401, 0x48)
 * from different tasks, possibly on different cores. Every transaction must
 * hold the bus lock, otherwise transfers interleave and corrupt each other.
 *
 *   i2c_bus0_init();                      // once, before the scheduler
 *   if (i2c_bus0_lock(pdMS_TO_TICKS(5))) {
 *       i2c_write_timeout_us(i2c0, ...);  // one complete transaction
 *       i2c_read_timeout_us(i2c0, ...);
 *       i2c_bus0_unlock();
 *   }
 *
 * Hold the lock for one transaction only (a register write, or a pointer
 * write + read), never across a sleep.
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdbool.h>

#include "FreeRTOS.h"
#include "hardware/i2c.h"

#ifndef I2C_BUS0_SDA_PIN
#define I2C_BUS0_SDA_PIN  4
#endif
#ifndef I2C_BUS0_SCL_PIN
#define I2C_BUS0_SCL_PIN  5
#endif
#ifndef I2C_BUS0_BAUD_HZ
#define I2C_BUS0_BAUD_HZ  400000u
#endif

/* Timeout per transfer, so a stuck device cannot hang a task. */
#define I2C_BUS0_XFER_TIMEOUT_US  2000u

/* Sets up I2C0, its pins (internal pull-ups on; R401/R402 are DNP) and the
 * lock. Safe to call more than once; only the first call does anything.
 * Call before vTaskStartScheduler() (or from one task only). */
void i2c_bus0_init(void);

/* Take / release the bus. Before the scheduler starts these do nothing and
 * lock always succeeds. */
bool i2c_bus0_lock(TickType_t timeout);
void i2c_bus0_unlock(void);

#endif /* I2C_BUS_H */
