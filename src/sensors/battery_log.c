/*
 * battery_log.c - battery energy kept in flash (see battery_log.h)
 */
#include "battery_log.h"

#include <stddef.h>
#include <string.h>

#include "hardware/flash.h"
#include "pico/flash.h"

// Flash area: last BATTERY_FLASH_SECTORS sectors.
#define LOG_SIZE (BATTERY_FLASH_SECTORS * FLASH_SECTOR_SIZE)
#define LOG_OFFSET (PICO_FLASH_SIZE_BYTES - LOG_SIZE) // from start of flash
#define LOG_SLOTS (LOG_SIZE / BATLOG_RECORD_SIZE)
#define SLOTS_PER_SECTOR (FLASH_SECTOR_SIZE / BATLOG_RECORD_SIZE)

// Read view of the log and end of the program. The host test overrides these.
#ifndef BATLOG_MEM
#define BATLOG_MEM ((const uint8_t *)(XIP_BASE + LOG_OFFSET))
#endif
#ifndef BATLOG_PROGRAM_END
extern char __flash_binary_end; // linker symbol
#define BATLOG_PROGRAM_END ((uint32_t)((uintptr_t)&__flash_binary_end - XIP_BASE))
#endif

#define SAFE_EXECUTE_TIMEOUT_MS 100

_Static_assert(BATTERY_FLASH_SECTORS >= 2, "need at least 2 flash sectors");
_Static_assert(FLASH_PAGE_SIZE % BATLOG_RECORD_SIZE == 0, "record size");

static bool s_ok;          // log area is free to use
static bool s_have_latest; // a valid record exists
static uint32_t s_latest_slot;
static batlog_record_t s_latest;

// flash_safe_execute() job
typedef struct {
  int32_t erase_sector; // -1 = none
  uint32_t page_offset; // from LOG_OFFSET
} flash_job_t;
static uint8_t s_page[FLASH_PAGE_SIZE];

// ---- Records ---------------------------------------------------------------

static uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++)
      c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

static void seal(batlog_record_t *r) {
  r->magic = BATLOG_MAGIC;
  r->crc = crc32((const uint8_t *)r, offsetof(batlog_record_t, crc));
}

static bool valid(const batlog_record_t *r) {
  return r->magic == BATLOG_MAGIC &&
         r->crc == crc32((const uint8_t *)r, offsetof(batlog_record_t, crc));
}

static bool slot_blank(uint32_t slot) {
  const uint8_t *p = BATLOG_MEM + slot * BATLOG_RECORD_SIZE;
  for (uint32_t i = 0; i < BATLOG_RECORD_SIZE; i++)
    if (p[i] != 0xFF)
      return false;
  return true;
}

static void find_latest(void) {
  s_have_latest = false;
  for (uint32_t i = 0; i < LOG_SLOTS; i++) {
    batlog_record_t r;
    memcpy(&r, BATLOG_MEM + i * BATLOG_RECORD_SIZE, sizeof r);
    if (!valid(&r))
      continue;
    // Newer = larger seq (wrap-safe compare).
    if (!s_have_latest || (int32_t)(r.seq - s_latest.seq) > 0) {
      s_latest = r;
      s_latest_slot = i;
      s_have_latest = true;
    }
  }
}

// Slot for the next record; *erase_sector = sector to erase first, or -1.
static uint32_t plan_write(int32_t *erase_sector) {
  uint32_t slot = s_have_latest ? (s_latest_slot + 1) % LOG_SLOTS : 0;

  *erase_sector = -1;
  if (slot_blank(slot))
    return slot;

  // Not blank: the log wrapped onto old records (slot at a sector start) or
  // the slot was half-written. Erase the sector starting here, or the next
  // one. With >= 2 sectors this never erases the newest record.
  if (slot % SLOTS_PER_SECTOR != 0)
    slot = ((slot / SLOTS_PER_SECTOR + 1) * SLOTS_PER_SECTOR) % LOG_SLOTS;
  *erase_sector = (int32_t)(slot / SLOTS_PER_SECTOR);
  return slot;
}

// Runs inside flash_safe_execute(): other core parked, interrupts off.
static void flash_job(void *arg) {
  const flash_job_t *j = arg;
  if (j->erase_sector >= 0)
    flash_range_erase(LOG_OFFSET + (uint32_t)j->erase_sector * FLASH_SECTOR_SIZE,
                      FLASH_SECTOR_SIZE);
  flash_range_program(LOG_OFFSET + j->page_offset, s_page, FLASH_PAGE_SIZE);
}

// ---- API -------------------------------------------------------------------

bool battery_log_init(void) {
  s_ok = BATLOG_PROGRAM_END <= LOG_OFFSET;
  s_have_latest = false;
  if (s_ok)
    find_latest();
  return s_ok;
}

bool battery_log_load(batlog_record_t *out) {
  if (!s_ok || !s_have_latest)
    return false;
  *out = s_latest;
  return true;
}

uint32_t battery_log_seq(void) { return s_have_latest ? s_latest.seq : 0; }

bool battery_log_save(double energy_wh, double charge_ah, uint32_t flags) {
  if (!s_ok)
    return false;

  batlog_record_t r;
  memset(&r, 0, sizeof r);
  r.seq = battery_log_seq() + 1;
  r.energy_wh = energy_wh;
  r.charge_ah = charge_ah;
  r.flags = flags;
  seal(&r);

  flash_job_t job;
  uint32_t slot = plan_write(&job.erase_sector);
  uint32_t off = slot * BATLOG_RECORD_SIZE;
  job.page_offset = off - off % FLASH_PAGE_SIZE;

  // Program the whole page: 0xFF everywhere except the new record, so the
  // records already in the page stay as they are (programming 1s is a no-op).
  memset(s_page, 0xFF, sizeof s_page);
  memcpy(s_page + off % FLASH_PAGE_SIZE, &r, sizeof r);

  int rc = flash_safe_execute(flash_job, &job, SAFE_EXECUTE_TIMEOUT_MS);

  // Read back through XIP (the SDK flushes the XIP cache after programming).
  if (rc != PICO_OK || memcmp(BATLOG_MEM + off, &r, sizeof r) != 0)
    return false; // newest record unchanged; next save skips the bad slot

  s_latest = r;
  s_latest_slot = slot;
  s_have_latest = true;
  return true;
}
