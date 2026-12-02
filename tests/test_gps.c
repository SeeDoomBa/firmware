// test_gps.c - test firmware for the L76K GPS driver (gps.c).
//
// Prints a status block once a second over USB serial:
//   link state, baud, byte/sentence/error counters, measured fix rate,
//   antenna status, and the latest fix (position, sats, HDOP, speed, UTC).
//
// Keys (type in the serial monitor):
//   r  toggle raw mode (echo every valid NMEA sentence)
//   h  hot restart     w  warm restart     c  cold restart (measure TTFF)
//
// Build:  cmake --build build --target test_gps   -> flash build/test_gps.uf2

#include <math.h>
#include <stdio.h>

#include "pico/stdlib.h"

#include "FreeRTOS.h"
#include "task.h"

#include "gps.h"

static volatile bool s_raw = false;

static void raw_cb(const char *sentence) { printf("  %s\n", sentence); }

static const char *state_str(gps_state_t s) {
  switch (s) {
  case GPS_STATE_STARTING:
    return "starting";
  case GPS_STATE_SEARCHING:
    return "SEARCHING (no NMEA at any baud: check wiring, power, D0/D2 high)";
  case GPS_STATE_RUNNING:
    return "running";
  }
  return "?";
}

static const char *antenna_str(nmea_antenna_t a) {
  switch (a) {
  case NMEA_ANT_OK:
    return "OK";
  case NMEA_ANT_OPEN:
    return "OPEN (antenna not connected!)";
  case NMEA_ANT_SHORT:
    return "SHORT";
  default:
    return "not reported";
  }
}

static void print_task(void *arg) {
  (void)arg;
  gps_stats_t prev = {0};
  uint32_t restart_ms = 0; // when a restart was requested, for TTFF
  bool waiting_first_fix = true;
  uint32_t boot_ms = to_ms_since_boot(get_absolute_time());

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    // ---- keyboard ----
    int ch = getchar_timeout_us(0);
    if (ch == 'r') {
      s_raw = !s_raw;
      gps_set_sentence_callback(s_raw ? raw_cb : NULL);
      printf("raw mode %s\n", s_raw ? "ON" : "OFF");
    } else if (ch == 'h' || ch == 'w' || ch == 'c') {
      gps_request_restart(ch == 'h'   ? GPS_RESTART_HOT
                          : ch == 'w' ? GPS_RESTART_WARM
                                      : GPS_RESTART_COLD);
      restart_ms = to_ms_since_boot(get_absolute_time());
      waiting_first_fix = true;
      printf("%s restart requested\n", ch == 'h'   ? "hot"
                                       : ch == 'w' ? "warm"
                                                   : "cold");
    }

    // ---- status ----
    gps_stats_t st;
    gps_get_stats(&st);
    uint32_t now_ms = to_ms_since_boot(get_absolute_time());

    printf("\n=== GPS  t=%lu s ===\n", (unsigned long)(now_ms / 1000));
    printf("state    %s\n", state_str(st.state));
    printf("baud     %lu   antenna %s\n", (unsigned long)st.baud,
           antenna_str(st.antenna));
    printf("rx       %lu B (+%lu/s)  sentences %lu  cksum_err %lu  uart_err "
           "%lu  overrun %lu\n",
           (unsigned long)st.bytes, (unsigned long)(st.bytes - prev.bytes),
           (unsigned long)st.sentences_ok, (unsigned long)st.checksum_errors,
           (unsigned long)st.uart_errors, (unsigned long)st.overruns);
    printf("epochs   %lu (+%lu/s, expect %d)  partial %lu  redetects %lu\n",
           (unsigned long)st.epochs, (unsigned long)(st.epochs - prev.epochs),
           GPS_RATE_HZ, (unsigned long)st.epochs_partial,
           (unsigned long)st.redetects);

    gps_fix_t f;
    if (!gps_get_latest(&f)) {
      printf("fix      (none published yet)\n");
    } else {
      uint32_t age_ms = (uint32_t)((time_us_64() - f.timestamp_us) / 1000);
      if (f.time_valid)
        printf("utc      %02u:%02u:%02u.%03u", f.hour, f.min, f.sec, f.ms);
      else
        printf("utc      --:--:--");
      if (f.date_valid)
        printf("  %04u-%02u-%02u", f.year, f.month, f.day);
      printf("   seq %lu  age %lu ms%s\n", (unsigned long)f.seq,
             (unsigned long)age_ms, f.has_gga ? "" : "  (no GGA)");

      printf("fix      %s  quality %u  mode %c  sats %u  hdop %.2f\n",
             f.valid ? "VALID" : "no fix", f.fix_quality, f.mode ? f.mode : '-',
             f.num_sats, (double)f.hdop);
      if (f.valid) {
        printf("pos      %.7f, %.7f   alt %.1f m MSL\n", f.lat_deg, f.lon_deg,
               (double)f.alt_msl_m);
        printf("motion   %.2f m/s", (double)f.speed_mps);
        if (!isnan(f.course_deg))
          printf("  course %.1f deg", (double)f.course_deg);
        printf("\n");

        if (waiting_first_fix) {
          uint32_t from = restart_ms ? restart_ms : boot_ms;
          printf(">>> first fix after %.1f s (%s)\n", (now_ms - from) / 1000.0,
                 restart_ms ? "since restart" : "since boot");
          waiting_first_fix = false;
        }
      } else if (f.num_sats == 0) {
        printf("         no satellites: needs open sky; cold start can take ~1 "
               "min\n");
      }
    }
    prev = st;
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
  }
}

int main(void) {
  stdio_init_all();

  if (!gps_start())
    printf("gps_start failed (out of heap?)\n");

  xTaskCreate(print_task, "print", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);
  vTaskStartScheduler();
  for (;;) {
  }
}