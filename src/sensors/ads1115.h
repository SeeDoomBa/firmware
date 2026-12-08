/*
 * ads1115.h - ADS1115 16-bit ADC (U401) on the shared I2C0 bus.
 *
 * ADDR tied to GND -> 0x48. Single-shot, single-ended reads (AINx vs GND)
 * at 860 SPS. Blocking (~1.5-3 ms): call from a task, not an ISR. The bus
 * lock is held per transfer only, not during the conversion, so the IMU can
 * use the bus in between.
 *
 * Inputs on the board: AIN1 = ADS_A1 (port motor IS), AIN2 = ADS_A2
 * (starboard motor IS). Only one task (motor) should start conversions.
 */
#ifndef ADS1115_H
#define ADS1115_H

#include <stdbool.h>
#include <stdint.h>

#define ADS1115_ADDR_GND  0x48

typedef enum {
    ADS1115_FSR_6V144 = 0,
    ADS1115_FSR_4V096 = 1,
    ADS1115_FSR_2V048 = 2,
    ADS1115_FSR_1V024 = 3,
    ADS1115_FSR_0V512 = 4,
    ADS1115_FSR_0V256 = 5,
} ads1115_fsr_t;

/* Start one conversion on AIN<channel> (0..3), wait for it, read it.
 * false on I2C error, bus-lock timeout or conversion timeout. */
bool ads1115_read_single(uint8_t addr, uint8_t channel, ads1115_fsr_t fsr, int16_t *raw);

/* Raw count -> volts for that full-scale range. */
float ads1115_raw_to_volts(int16_t raw, ads1115_fsr_t fsr);

/* true if the reading is at the top of the range (input >= full scale). */
static inline bool ads1115_is_saturated(int16_t raw) { return raw >= 32760; }

#endif /* ADS1115_H */
