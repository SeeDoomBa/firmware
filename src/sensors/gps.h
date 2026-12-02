// gps.h - Seeed L76K GNSS module (Quectel L76K) on UART0, FreeRTOS task.
//
// Wiring (Pico 2 W):
//   L76K 3V3 -> 3V3(OUT)         L76K GND -> GND
//   L76K D7 (module TX) -> GP1   L76K D6 (module RX) -> GP0
//   L76K D0 (WAKEUP) and D2 (RESET, active low) -> 3V3, or to GPIOs (see below)
//
// The task:
//   1. finds the module's baud rate (9600 factory default or GPS_BAUD),
//   2. switches it to GPS_BAUD and configures it with $PCAS commands
//      (GGA + RMC only, GPS_RATE_HZ fixes per second),
//   3. parses GGA + RMC of each fix epoch into one gps_fix_t and publishes it
//      in a length-1 queue (read with gps_get_latest()).
// If no valid sentence arrives for GPS_SILENCE_MS (module reset or power-
// cycled back to 9600 baud), it starts again at step 1.
//
// Configuration is not saved to the module's flash ($PCAS00 is never sent),
// so a power-cycled module comes back at factory settings and is re-detected.

#ifndef GPS_H
#define GPS_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

#include "gps_nmea.h"

// ---------------- configuration (override with -D or before including)
// ----------------
#ifndef GPS_UART
#define GPS_UART uart0
#endif
#ifndef GPS_TX_PIN
#define GPS_TX_PIN 0 // Pico TX -> module RX (D6)
#endif
#ifndef GPS_RX_PIN
#define GPS_RX_PIN 1 // Pico RX <- module TX (D7)
#endif
// Optional control pins; -1 = not wired (tied to 3V3).
#ifndef GPS_RESET_PIN
#define GPS_RESET_PIN (-1) // module D2, active low
#endif
#ifndef GPS_WAKE_PIN
#define GPS_WAKE_PIN (-1) // module D0, high = run
#endif

#ifndef GPS_BAUD
#define GPS_BAUD 115200 // 9600, 19200, 38400, 57600 or 115200
#endif
#ifndef GPS_RATE_HZ
#define GPS_RATE_HZ 5 // 1, 2, 4 or 5 (the L76K maximum)
#endif
// $PCAS04 constellation mode: 1 GPS, 2 BDS, 3 GPS+BDS, 4 GLONASS, 5
// GPS+GLONASS, 6 BDS+GLONASS, 7 GPS+BDS+GLONASS. 0 = leave the module's default
// alone.
#ifndef GPS_CONSTELLATIONS
#define GPS_CONSTELLATIONS 0
#endif

#ifndef GPS_TASK_PRIORITY
#define GPS_TASK_PRIORITY (tskIDLE_PRIORITY + 2)
#endif
#ifndef GPS_TASK_STACK_WORDS
#define GPS_TASK_STACK_WORDS 1024
#endif
#ifndef GPS_SILENCE_MS
#define GPS_SILENCE_MS 3000 // no valid sentence for this long -> re-detect
#endif

// ---------------- output ----------------

typedef enum {
  GPS_STATE_STARTING = 0, // task not running yet
  GPS_STATE_SEARCHING, // no valid NMEA at any baud rate (wiring / power / reset
                       // pins?)
  GPS_STATE_RUNNING,   // receiving and parsing sentences
} gps_state_t;

typedef struct {
  uint32_t seq; // increments for every published epoch
  uint64_t
      timestamp_us; // time_us_64() when the first byte of this epoch arrived

  // Use the position only if `valid` is true.
  bool valid;        // RMC status 'A' and GGA fix quality > 0
  double lat_deg;    // + north
  double lon_deg;    // + east
  float alt_msl_m;   // NAN if unknown
  float geoid_sep_m; // NAN if unknown
  float speed_mps;   // NAN if unknown
  float course_deg;  // true, 0..360; NAN if unknown (often empty when standing
                     // still)
  float hdop;        // NAN if unknown
  uint8_t fix_quality; // GGA: 0 none, 1 GPS, 2 DGPS, 6 dead reckoning
  uint8_t num_sats;    // satellites used in the fix
  char mode; // RMC mode: 'A' autonomous, 'D' differential, 'N' none, 0 unknown

  bool has_gga; // false if this epoch's GGA was missing
  bool time_valid;
  bool date_valid;
  uint8_t hour, min, sec; // UTC
  uint16_t ms;
  uint8_t day, month;
  uint16_t year;
} gps_fix_t;

typedef struct {
  gps_state_t state;
  uint32_t baud;          // current UART baud rate
  nmea_antenna_t antenna; // from $GPTXT, if the module reports it
  uint32_t bytes;         // bytes received
  uint32_t sentences_ok;  // checksum-valid sentences
  uint32_t checksum_errors;
  uint32_t uart_errors;    // framing / parity / break
  uint32_t overruns;       // UART FIFO or ring buffer overflow (lost bytes)
  uint32_t epochs;         // published fixes (== last seq)
  uint32_t epochs_partial; // RMC without matching GGA
  uint32_t redetects;      // times the baud search was rerun
} gps_stats_t;

typedef enum {
  GPS_RESTART_HOT = 0,  // keep everything
  GPS_RESTART_WARM = 1, // clear ephemeris
  GPS_RESTART_COLD = 2, // clear all aiding data (keeps config)
} gps_restart_t;

// Creates the task and sets up the UART. Call once, before or after
// vTaskStartScheduler(). Returns false if the task could not be created.
bool gps_start(void);

// Latest fix (non-blocking). Returns false if none has been published yet.
// Compare `seq` with your previous copy to see whether it's new.
bool gps_get_latest(gps_fix_t *out);

// Snapshot of the counters and state.
void gps_get_stats(gps_stats_t *out);

// Asks the GPS task to send $PCAS10 (handled within one task cycle).
void gps_request_restart(gps_restart_t type);

// Optional: called from the GPS task with every checksum-valid sentence
// (no CR/LF). Keep it short; for debugging. NULL to disable.
typedef void (*gps_sentence_cb_t)(const char *sentence);
void gps_set_sentence_callback(gps_sentence_cb_t cb);

#endif