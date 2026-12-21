#include "hmi_log.h"

#include "hardware/sync.h"
#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include <stdint.h>
#include <stdio.h>

#if (HMI_LOG_BUF_BYTES & (HMI_LOG_BUF_BYTES - 1)) != 0
#error "HMI_LOG_BUF_BYTES must be a power of two"
#endif
#define MASK (HMI_LOG_BUF_BYTES - 1u)

// head: written by any printf (both cores, under the spinlock).
// tail: moved only by the hmi task (hmi_log_commit).
static char s_buf[HMI_LOG_BUF_BYTES];
static volatile uint32_t s_head, s_tail;
static volatile uint32_t s_lost; // bytes dropped, buffer full
static volatile uint32_t s_lost_at; // where they were dropped (a head value)
static uint32_t s_lost_shown;    // part of s_lost in the frame being sent
static spin_lock_t *s_lock;

// Called by printf (any task, either core). Never waits on the reader: a
// write that doesn't fit is dropped whole, so lines aren't cut in half.
// Interrupts are off only while copying.
static void log_out_chars(const char *buf, int len) {
  if (!s_lock || len <= 0)
    return;
  uint32_t save = spin_lock_blocking(s_lock);
  uint32_t head = s_head;
  if ((uint32_t)len <= HMI_LOG_BUF_BYTES - (head - s_tail)) {
    for (uint32_t i = 0; i < (uint32_t)len; i++)
      s_buf[(head + i) & MASK] = buf[i];
    s_head = head + (uint32_t)len;
  } else {
    if (s_lost == 0)
      s_lost_at = head; // the page shows the marker at this point
    s_lost += (uint32_t)len;
  }
  spin_unlock(s_lock, save);
}

static stdio_driver_t s_driver = {
    .out_chars = log_out_chars,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = false, // plain "\n": the page splits lines itself
#endif
};

void hmi_log_init(void) {
  if (s_lock)
    return;
  s_lock = spin_lock_init(spin_lock_claim_unused(true));
  stdio_set_driver_enabled(&s_driver, true);
}

// One character as JSON string content; returns its length (0 = skip it).
static size_t esc(char c, char out[6]) {
  unsigned char u = (unsigned char)c;
  if (c == '"' || c == '\\') {
    out[0] = '\\';
    out[1] = c;
    return 2;
  }
  if (c == '\n') {
    out[0] = '\\';
    out[1] = 'n';
    return 2;
  }
  if (c == '\t') {
    out[0] = '\\';
    out[1] = 't';
    return 2;
  }
  if (u < 0x20 || u == 0x7f)
    return 0; // \r and other control characters: not needed on a page
  out[0] = u >= 0x80 ? '?' : c; // keep the frame valid UTF-8
  return 1;
}

size_t hmi_log_frame(char *buf, size_t cap, size_t *taken) {
  static const char head[] = "{\"log\":\"", tail[] = "\"}";
  *taken = 0;
  if (!s_lock || cap < sizeof head + sizeof tail + 32)
    return 0;
  uint32_t save = spin_lock_blocking(s_lock); // a consistent snapshot
  uint32_t t = s_tail, h = s_head, lost = s_lost, at = s_lost_at;
  spin_unlock(s_lock, save);
  if (t == h && lost == 0)
    return 0;
  size_t n = 0, end = cap - (sizeof tail - 1);
  for (const char *p = head; *p; p++)
    buf[n++] = *p;
  s_lost_shown = 0;
  // Only the hmi task moves s_tail and the bytes between tail and head are
  // never rewritten, so they are read without the lock.
  uint32_t i = t;
  for (;;) {
    if (lost && !s_lost_shown && i == at) { // ASCII only, nothing to escape
      int r = snprintf(buf + n, end - n, "\\n[%lu bytes lost]\\n",
                       (unsigned long)lost);
      if (r <= 0 || (size_t)r >= end - n)
        break; // next frame
      n += (size_t)r;
      s_lost_shown = lost;
    }
    if (i == h)
      break;
    char e[6];
    size_t l = esc(s_buf[i & MASK], e);
    if (n + l > end)
      break;
    for (size_t k = 0; k < l; k++)
      buf[n++] = e[k];
    i++;
  }
  if (n == sizeof head - 1)
    return 0; // nothing fitted (cannot happen with a 512 byte frame)
  for (const char *p = tail; *p; p++)
    buf[n++] = *p;
  *taken = i - t;
  return n;
}

void hmi_log_commit(size_t taken) {
  uint32_t save = spin_lock_blocking(s_lock);
  s_tail += (uint32_t)taken;
  s_lost -= s_lost_shown;
  if (s_lost_shown && s_lost)
    s_lost_at = s_head; // more was dropped after the snapshot: show it next
  spin_unlock(s_lock, save);
  s_lost_shown = 0;
}
