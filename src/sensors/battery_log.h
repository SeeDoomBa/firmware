/*
 * battery_log.h - battery energy kept in flash (Pico SDK hardware_flash)
 *
 * The log lives in the last BATTERY_FLASH_SECTORS (>= 2) sectors of flash.
 * Each save appends one 32-byte record to the next blank slot with
 * flash_range_program(); a sector is erased (flash_range_erase()) only when
 * the log wraps into it, about once per 128 saves. Writes go through
 * flash_safe_execute(), which parks the other core (FreeRTOS SMP) and turns
 * interrupts off while the flash is busy.
 *
 * The newest valid record (highest seq, good CRC) is the current value. A
 * record cut short by a power loss fails its CRC and is ignored, so the
 * previous one is used.
 *
 * Not thread safe: call battery_log_init() before the scheduler, then load
 * and save from one task only (the battery task).
 */
#ifndef BATTERY_LOG_H
#define BATTERY_LOG_H

#include <stdbool.h>
#include <stdint.h>

#ifndef BATTERY_FLASH_SECTORS
#define BATTERY_FLASH_SECTORS 2
#endif

#define BATLOG_MAGIC 0xBA77E26Bu
#define BATLOG_RECORD_SIZE 32u

typedef struct {
  uint32_t magic;
  uint32_t seq;       // increases by 1 per save
  double energy_wh;   // energy left in the battery
  double charge_ah;   // charge left in the battery
  uint32_t flags;     // BATLOG_FLAG_*
  uint32_t crc;       // CRC-32 of the 28 bytes before it
} batlog_record_t;

#define BATLOG_FLAG_SET_FULL 0x1u   // written by battery_set_full()
#define BATLOG_FLAG_SET_MANUAL 0x2u // written by battery_set_energy()

_Static_assert(sizeof(batlog_record_t) == BATLOG_RECORD_SIZE,
               "batlog_record_t must be 32 bytes");

// Check that the log area lies beyond the program and find the newest
// record. Returns false if the program reaches into the log area (saving is
// then refused, so code is never overwritten).
bool battery_log_init(void);

// Newest saved record. Returns false if nothing valid is stored.
bool battery_log_load(batlog_record_t *out);

// Append a record. Returns false if the write failed or could not be
// verified (the previous record stays the current one).
bool battery_log_save(double energy_wh, double charge_ah, uint32_t flags);

// seq of the newest record (0 = none).
uint32_t battery_log_seq(void);

#endif
