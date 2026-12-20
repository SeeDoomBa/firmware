/*
 * opto.h - slot-type optocoupler (U703, sheet "3.3V components") under the
 * seed gate: counts seeds falling through the slot.
 *
 * Wiring: module powered from 3V3,
 *   D1 (comparator output) -> J702.2 -> GP27       edge interrupts, counting
 * The analogue output A1 is no longer used: GP26 is the buzzer now.
 *
 * A seed is a "blocked" pulse on D1. The comparator on these modules has no
 * hysteresis and chatters on slow edges, so a pulse only ends once the beam
 * has been clear for OPTO_GAP_US; shorter gaps are merged into one pulse.
 *   width <  OPTO_MIN_PULSE_US  -> glitch (not counted)
 *   width >  OPTO_MAX_PULSE_MS  -> long pulse (not a seed: jam, hand, dirt)
 *   otherwise                   -> seed
 * Blocked for longer than OPTO_STUCK_MS -> status.stuck until it clears.
 *
 * Window (G_SEED 51/53 "open gate; opto"): opto_window_open() before the gate
 * opens, opto_window_close() after gate_t returns the seeds seen. Seeds seen
 * while no window is open count as stray (G_SAFE warning "opto not in correct
 * steps").
 *
 * The edge interrupt runs on core 1 (the task registers it there), so the
 * Wi-Fi core is not disturbed.
 */
#ifndef OPTO_H
#define OPTO_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

#ifndef OPTO_PIN
#define OPTO_PIN 27 /* D1 */
#endif
/* 1 = D1 goes high when the beam is blocked (usual for LM393 slot modules),
 * 0 = low when blocked. Check with test_opto: put a card in the slot. */
#ifndef OPTO_ACTIVE_HIGH
#define OPTO_ACTIVE_HIGH 1
#endif
#ifndef OPTO_GAP_US
#define OPTO_GAP_US 500 /* clear this long = pulse over */
#endif
#ifndef OPTO_MIN_PULSE_US
#define OPTO_MIN_PULSE_US 200 /* TODO: measure the smallest seed */
#endif
#ifndef OPTO_MAX_PULSE_MS
#define OPTO_MAX_PULSE_MS 200 /* a falling seed is a few ms */
#endif
#ifndef OPTO_STUCK_MS
#define OPTO_STUCK_MS 2000
#endif
#ifndef OPTO_PERIOD_MS
#define OPTO_PERIOD_MS 10 /* task: end pulses, catch missed edges */
#endif

typedef struct {
  bool blocked;         /* beam blocked now */
  bool stuck;           /* blocked > OPTO_STUCK_MS */
  bool window_open;     /* between opto_window_open() and _close() */
  uint32_t seeds;       /* seed pulses since start / opto_reset_counts() */
  uint32_t window_seeds;/* seed pulses in the current / last window */
  uint32_t stray;       /* seed pulses with no window open */
  uint32_t glitches;    /* pulses shorter than OPTO_MIN_PULSE_US */
  uint32_t long_pulses; /* pulses longer than OPTO_MAX_PULSE_MS */
  uint32_t last_width_us; /* width of the last seed pulse */
  uint32_t seq;         /* updates every OPTO_PERIOD_MS */
} opto_status_t;

/* Sets up the pin and starts the "opto" task on core 1.
 * Call before vTaskStartScheduler(). */
bool opto_start(UBaseType_t priority);

void opto_get_latest(opto_status_t *out);

/* Start counting a gate opening (clears window_seeds). */
void opto_window_open(void);
/* Stop counting; returns the seeds seen in the window. A pulse counts for the
 * window it started in, so a seed still in the slot at close is added to
 * window_seeds (not stray) when it ends. */
uint32_t opto_window_close(void);

/* Zero seeds, stray, glitches, long_pulses, window_seeds. */
void opto_reset_counts(void);

#endif /* OPTO_H */
