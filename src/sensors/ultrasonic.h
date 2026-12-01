#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

// Pins (override from CMake with target_compile_definitions if needed)
#ifndef ULTRASONIC_TRIG_FRONT_PIN
#define ULTRASONIC_TRIG_FRONT_PIN 22 // front sensor only
#endif
#ifndef ULTRASONIC_TRIG_SIDES_PIN
#define ULTRASONIC_TRIG_SIDES_PIN 14 // shared by P and S
#endif
#ifndef ULTRASONIC_ECHO_FRONT_PIN
#define ULTRASONIC_ECHO_FRONT_PIN 15
#endif
#ifndef ULTRASONIC_ECHO_P_PIN
#define ULTRASONIC_ECHO_P_PIN 16
#endif
#ifndef ULTRASONIC_ECHO_S_PIN
#define ULTRASONIC_ECHO_S_PIN 17
#endif

// The front and the P+S pair are fired in alternate slots, so each sensor
// pings every 2 * ULTRASONIC_SLOT_MS (120 ms -> ~8 Hz per sensor by default).
// A slot must outlast a no-object echo (~38 ms) so the next group starts quiet.
#ifndef ULTRASONIC_SLOT_MS
#define ULTRASONIC_SLOT_MS 60
#endif

typedef enum {
  ULTRASONIC_FRONT = 0,
  ULTRASONIC_P,
  ULTRASONIC_S,
  ULTRASONIC_COUNT
} ultrasonic_id_t;

typedef struct {
  uint32_t pulse_us; // raw echo width, 0 = no echo within the listen window
  uint16_t raw_mm;   // this ping, valid only if raw_valid
  uint16_t
      filtered_mm; // median of the last 3 pings, valid only if filtered_valid
  bool raw_valid;  // echo seen and inside 2 cm .. 400 cm
  bool filtered_valid;
  uint32_t seq;         // pings of this sensor so far (0 = not measured yet)
  TickType_t timestamp; // tick count when this sensor was last triggered
} ultrasonic_channel_t;

typedef struct {
  ultrasonic_channel_t ch[ULTRASONIC_COUNT];
  uint32_t seq; // increments every slot (any sensor updated)
} ultrasonic_reading_t;

// Creates the mailbox and the "ultrasonic" task. Call before
// vTaskStartScheduler().
void ultrasonic_start(UBaseType_t priority);

// Copy of the latest reading (non-destructive, any number of readers).
// Returns false if no reading is available within 'wait'.
bool ultrasonic_get_latest(ultrasonic_reading_t *out, TickType_t wait);

const char *ultrasonic_name(ultrasonic_id_t id);