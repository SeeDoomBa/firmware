/*
 * opto.c - seed counter on the slot optocoupler. See opto.h.
 *
 * The GPIO interrupt (both edges of D1) does the timing; the task ends
 * pulses after the clear gap, catches missed edges and flags a stuck beam.
 * Both share the state below under one hardware
 * spin lock (works across cores and from the interrupt).
 */
#include "opto.h"

#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "task.h"

#define CORE_CONTROL ((UBaseType_t)1u << 1)

static spin_lock_t *s_lock;

/* shared with the interrupt, under s_lock */
static bool s_level;          /* last level seen: true = blocked */
static bool s_in_pulse;
static bool s_pulse_in_window;/* the current pulse started in a window */
static uint32_t s_t_start;    /* pulse start, us */
static uint32_t s_t_clear;    /* last blocked -> clear edge, us */
static bool s_window;
static opto_status_t s_st;    /* counters + level/window flags */

static inline bool read_blocked(void) {
  return gpio_get(OPTO_PIN) == (OPTO_ACTIVE_HIGH ? 1 : 0);
}

/* A pulse has ended: sort it. Lock held. */
static void finish(uint32_t width_us) {
  if (width_us < OPTO_MIN_PULSE_US) {
    s_st.glitches++;
  } else if (width_us > OPTO_MAX_PULSE_MS * 1000u) {
    s_st.long_pulses++;
  } else {
    s_st.seeds++;
    s_st.last_width_us = width_us;
    if (s_pulse_in_window)
      s_st.window_seeds++;
    else
      s_st.stray++;
  }
  s_in_pulse = false;
}

/* New level on D1 at time now. Lock held. */
static void edge(bool blocked, uint32_t now) {
  if (blocked == s_level)
    return;
  s_level = blocked;
  if (blocked) {
    if (s_in_pulse && now - s_t_clear < OPTO_GAP_US)
      return; /* chatter: same pulse */
    if (s_in_pulse)
      finish(s_t_clear - s_t_start); /* gap was long enough: old one ended */
    s_in_pulse = true;
    s_pulse_in_window = s_window;
    s_t_start = now;
  } else {
    s_t_clear = now;
  }
}

static void opto_isr(void) {
  uint32_t ev = gpio_get_irq_event_mask(OPTO_PIN);
  if (!(ev & (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL)))
    return;
  gpio_acknowledge_irq(OPTO_PIN, ev);
  uint32_t now = time_us_32();
  uint32_t save = spin_lock_blocking(s_lock);
  edge(read_blocked(), now);
  spin_unlock(s_lock, save);
}

static void opto_task(void *arg) {
  (void)arg;
  /* Register the interrupt from here so it runs on this task's core (1). */
  gpio_add_raw_irq_handler_masked(1u << OPTO_PIN, opto_isr);
  gpio_set_irq_enabled(OPTO_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
  irq_set_enabled(IO_IRQ_BANK0, true);

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(OPTO_PERIOD_MS));
    uint32_t now = time_us_32();
    uint32_t save = spin_lock_blocking(s_lock);
    edge(read_blocked(), now); /* catches an edge the interrupt missed */
    if (s_in_pulse && !s_level && now - s_t_clear >= OPTO_GAP_US)
      finish(s_t_clear - s_t_start);
    s_st.blocked = s_level;
    s_st.stuck = s_in_pulse && s_level &&
                 now - s_t_start > OPTO_STUCK_MS * 1000u;
    s_st.window_open = s_window;
    s_st.seq++;
    spin_unlock(s_lock, save);
  }
}

bool opto_start(UBaseType_t priority) {
  int n = spin_lock_claim_unused(false);
  if (n < 0)
    return false;
  s_lock = spin_lock_init((uint)n);

  gpio_init(OPTO_PIN);
  gpio_set_dir(OPTO_PIN, GPIO_IN);
  gpio_disable_pulls(OPTO_PIN); /* the module drives D1 (pull-up on board) */

  s_level = read_blocked();
  s_in_pulse = false; /* blocked at start-up is not counted as a seed */

  return xTaskCreateAffinitySet(opto_task, "opto", 768, NULL, priority,
                                CORE_CONTROL, NULL) == pdPASS;
}

void opto_get_latest(opto_status_t *out) {
  if (!s_lock) {
    *out = (opto_status_t){0};
    return;
  }
  uint32_t save = spin_lock_blocking(s_lock);
  *out = s_st;
  spin_unlock(s_lock, save);
}

void opto_window_open(void) {
  if (!s_lock)
    return;
  uint32_t save = spin_lock_blocking(s_lock);
  s_st.window_seeds = 0;
  s_window = true;
  s_st.window_open = true;
  spin_unlock(s_lock, save);
}

uint32_t opto_window_close(void) {
  if (!s_lock)
    return 0;
  uint32_t save = spin_lock_blocking(s_lock);
  s_window = false;
  s_st.window_open = false;
  uint32_t n = s_st.window_seeds;
  spin_unlock(s_lock, save);
  return n;
}

void opto_reset_counts(void) {
  if (!s_lock)
    return;
  uint32_t save = spin_lock_blocking(s_lock);
  s_st.seeds = s_st.window_seeds = s_st.stray = 0;
  s_st.glitches = s_st.long_pulses = 0;
  spin_unlock(s_lock, save);
}
