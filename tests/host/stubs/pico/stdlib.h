#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef unsigned int uint; typedef uint64_t absolute_time_t;
absolute_time_t get_absolute_time(void); uint32_t to_ms_since_boot(absolute_time_t);
uint64_t time_us_64(void); int getchar_timeout_us(uint32_t); bool stdio_init_all(void); void sleep_ms(uint32_t);
#define PICO_ERROR_TIMEOUT (-1)
