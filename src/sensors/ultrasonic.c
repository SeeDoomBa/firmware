#include "ultrasonic.h"

#include <stdio.h>

#include "hardware/pio.h"
#include "pico/stdlib.h"
#include "queue.h"

#include "ultrasonic.pio.h"

// HC-SR04 valid range 2 cm .. 400 cm  ->  ~116 us .. ~23300 us
#define US_MIN_PULSE_US 116u
#define US_MAX_PULSE_US 23300u
// Trigger-to-echo delay (~0.5 ms) + 4 m round trip (~23.3 ms) + margin
#define US_LISTEN_MS 30u
#define US_STACK_WORDS 512u
#define US_FILTER_LEN 3u
#define US_NO_ECHO UINT32_MAX

static const uint s_echo_pins[ULTRASONIC_COUNT] = {
    [ULTRASONIC_FRONT] = ULTRASONIC_ECHO_FRONT_PIN,
    [ULTRASONIC_P] = ULTRASONIC_ECHO_P_PIN,
    [ULTRASONIC_S] = ULTRASONIC_ECHO_S_PIN,
};

static const char *const s_names[ULTRASONIC_COUNT] = {
    [ULTRASONIC_FRONT] = "front",
    [ULTRASONIC_P] = "P",
    [ULTRASONIC_S] = "S",
};

static PIO s_pio[ULTRASONIC_COUNT];
static uint s_sm[ULTRASONIC_COUNT];
static uint s_offset[ULTRASONIC_COUNT];
static QueueHandle_t s_mailbox; // length 1, always holds the newest reading

// Last 3 distances per sensor, US_NO_ECHO for a missed/out-of-range ping.
static uint32_t s_hist[ULTRASONIC_COUNT][US_FILTER_LEN];

// ---------------------------------------------------------------------------
// Hardware
// ---------------------------------------------------------------------------

// Load the program once and put all three SMs on it. Falls back to another
// PIO block if the first one has no free SMs left.
static bool ultrasonic_pio_init(void) {
  for (uint i = 0; i < ULTRASONIC_COUNT; i++) {
    bool claimed = false;

    if (i > 0) {
      int sm = pio_claim_unused_sm(s_pio[0], false);
      if (sm >= 0) {
        s_pio[i] = s_pio[0];
        s_sm[i] = (uint)sm;
        s_offset[i] = s_offset[0];
        claimed = true;
      }
    }
    if (!claimed && !pio_claim_free_sm_and_add_program_for_gpio_range(
                        &ultrasonic_echo_program, &s_pio[i], &s_sm[i],
                        &s_offset[i], s_echo_pins[i], 1, true)) {
      return false;
    }

    ultrasonic_echo_program_init(s_pio[i], s_sm[i], s_offset[i],
                                 s_echo_pins[i]);
  }
  return true;
}

static void ultrasonic_trigger(uint trig_pin) {
  gpio_put(trig_pin, 1);
  busy_wait_us_32(12); // >= 10 us
  gpio_put(trig_pin, 0);
}

static void ultrasonic_trig_pin_init(uint pin) {
  gpio_init(pin);
  gpio_set_dir(pin, GPIO_OUT);
  gpio_put(pin, 0);
}

// Firing schedule: alternate slots, never front and sides together
typedef struct {
  uint trig_pin;
  uint32_t channels; // bit mask of ultrasonic_id_t
} ultrasonic_slot_t;

static const ultrasonic_slot_t s_slots[] = {
    {ULTRASONIC_TRIG_FRONT_PIN, 1u << ULTRASONIC_FRONT},
    {ULTRASONIC_TRIG_SIDES_PIN, (1u << ULTRASONIC_P) | (1u << ULTRASONIC_S)},
};
#define US_SLOT_COUNT (sizeof(s_slots) / sizeof(s_slots[0]))

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static uint32_t median3(uint32_t a, uint32_t b, uint32_t c) {
  if (a > b) {
    uint32_t t = a;
    a = b;
    b = t;
  }
  if (b > c) {
    b = c;
  }
  return a > b ? a : b;
}

static uint32_t pulse_to_mm(uint32_t us) {
  // 343 m/s at 20 °C, round trip -> 0.1715 mm/us
  return (us * 1715u + 5000u) / 10000u;
}

// ---------------------------------------------------------------------------
// Task
// ---------------------------------------------------------------------------

static void ultrasonic_task(void *params) {
  (void)params;

  ultrasonic_trig_pin_init(ULTRASONIC_TRIG_FRONT_PIN);
  ultrasonic_trig_pin_init(ULTRASONIC_TRIG_SIDES_PIN);

  if (!ultrasonic_pio_init()) {
    printf("ultrasonic: no free PIO state machines / instruction memory\n");
    vTaskDelete(NULL);
  }

  for (uint i = 0; i < ULTRASONIC_COUNT; i++)
    for (uint k = 0; k < US_FILTER_LEN; k++)
      s_hist[i][k] = US_NO_ECHO;

  // Sensors not fired in a slot keep their previous values in r
  ultrasonic_reading_t r = {0};
  uint hist_idx[ULTRASONIC_COUNT] = {0};
  uint slot = 0;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    const ultrasonic_slot_t *s = &s_slots[slot];
    slot = (slot + 1) % US_SLOT_COUNT;
    r.seq++;

    // Drop anything left over (e.g. a late 38 ms no-object pulse)
    for (uint i = 0; i < ULTRASONIC_COUNT; i++)
      if (s->channels & (1u << i))
        pio_sm_clear_fifos(s_pio[i], s_sm[i]);

    TickType_t fired = xTaskGetTickCount();
    ultrasonic_trigger(s->trig_pin);
    vTaskDelay(pdMS_TO_TICKS(US_LISTEN_MS)); // PIO times the echoes meanwhile

    for (uint i = 0; i < ULTRASONIC_COUNT; i++) {
      if (!(s->channels & (1u << i)))
        continue;

      ultrasonic_channel_t *c = &r.ch[i];
      uint32_t mm = US_NO_ECHO;

      c->seq++;
      c->timestamp = fired;
      c->pulse_us = 0;
      c->raw_mm = 0;
      c->raw_valid = false;

      if (!pio_sm_is_rx_fifo_empty(s_pio[i], s_sm[i])) {
        c->pulse_us = pio_sm_get(s_pio[i], s_sm[i]);
        if (c->pulse_us >= US_MIN_PULSE_US && c->pulse_us <= US_MAX_PULSE_US) {
          mm = pulse_to_mm(c->pulse_us);
          c->raw_mm = (uint16_t)mm;
          c->raw_valid = true;
        }
      }

      s_hist[i][hist_idx[i]] = mm;
      hist_idx[i] = (hist_idx[i] + 1) % US_FILTER_LEN;

      uint32_t med = median3(s_hist[i][0], s_hist[i][1], s_hist[i][2]);
      c->filtered_valid = (med != US_NO_ECHO);
      c->filtered_mm = c->filtered_valid ? (uint16_t)med : 0;
    }

    xQueueOverwrite(s_mailbox, &r);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ULTRASONIC_SLOT_MS));
  }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

void ultrasonic_start(UBaseType_t priority) {
  s_mailbox = xQueueCreate(1, sizeof(ultrasonic_reading_t));
  configASSERT(s_mailbox);

  BaseType_t ok = xTaskCreate(ultrasonic_task, "ultrasonic", US_STACK_WORDS,
                              NULL, priority, NULL);
  configASSERT(ok == pdPASS);
  (void)ok; // unused when configASSERT is compiled out
}

bool ultrasonic_get_latest(ultrasonic_reading_t *out, TickType_t wait) {
  if (s_mailbox == NULL)
    return false;
  return xQueuePeek(s_mailbox, out, wait) == pdTRUE;
}

const char *ultrasonic_name(ultrasonic_id_t id) {
  return id < ULTRASONIC_COUNT ? s_names[id] : "?";
}