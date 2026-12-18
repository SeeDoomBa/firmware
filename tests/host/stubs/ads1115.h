#pragma once
#include <stdbool.h>
#include <stdint.h>
#define ADS1115_ADDR_GND 0x48
typedef enum { ADS1115_FSR_6V144=0, ADS1115_FSR_4V096, ADS1115_FSR_2V048, ADS1115_FSR_1V024, ADS1115_FSR_0V512, ADS1115_FSR_0V256 } ads1115_fsr_t;
bool ads1115_init(void);
bool ads1115_read_single(uint8_t addr, uint8_t channel, ads1115_fsr_t fsr, int16_t *raw);
float ads1115_raw_to_volts(int16_t raw, ads1115_fsr_t fsr);
static inline bool ads1115_is_saturated(int16_t raw) { return raw >= 32760; }
