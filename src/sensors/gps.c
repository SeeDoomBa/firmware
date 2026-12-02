// gps.c - Seeed L76K GNSS driver task. See gps.h.
//
// Data path:
//   UART RX IRQ -> lock-free ring buffer (ISR writes head, task reads tail)
//              -> task notified on every '\n'
//   task: bytes -> lines -> checksum -> GGA/RMC/TXT parse -> epoch merge ->
//   queue
//
// The ISR also timestamps the first byte after a quiet gap (GPS_EPOCH_GAP_US):
// the L76K sends all sentences of one fix back-to-back, so that's the time the
// epoch's data started arriving. It is reported as gps_fix_t.timestamp_us.

#include "gps.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/time.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

// ---------------- compile-time checks ----------------
#if GPS_BAUD == 4800
#define GPS_BAUD_CODE 0
#elif GPS_BAUD == 9600
#define GPS_BAUD_CODE 1
#elif GPS_BAUD == 19200
#define GPS_BAUD_CODE 2
#elif GPS_BAUD == 38400
#define GPS_BAUD_CODE 3
#elif GPS_BAUD == 57600
#define GPS_BAUD_CODE 4
#elif GPS_BAUD == 115200
#define GPS_BAUD_CODE 5
#else
#error "GPS_BAUD must be 4800, 9600, 19200, 38400, 57600 or 115200"
#endif

#if GPS_RATE_HZ != 1 && GPS_RATE_HZ != 2 && GPS_RATE_HZ != 4 && GPS_RATE_HZ != 5
#error "GPS_RATE_HZ must be 1, 2, 4 or 5"
#endif
#define GPS_FIX_INTERVAL_MS (1000 / GPS_RATE_HZ)

#if GPS_RATE_HZ > 1 && GPS_BAUD < 19200
#warning "GGA+RMC at >1 Hz needs more than 9600 baud; expect lost sentences"
#endif

#ifndef GPS_EPOCH_GAP_US
#define GPS_EPOCH_GAP_US 20000 // quiet time that separates two fix epochs
#endif
#define RING_SIZE 2048        // power of two
#define DETECT_WINDOW_MS 1300 // > 1 s so a 1 Hz module sends at least once
#define KNOTS_TO_MPS 0.514444f

// ---------------- state shared with the ISR ----------------
static uint8_t s_ring[RING_SIZE];
static volatile uint32_t s_head; // written by ISR
static volatile uint32_t s_tail; // written by task
static volatile uint32_t s_isr_bytes;
static volatile uint32_t s_isr_overruns;
static volatile uint32_t s_isr_uart_errors;
static volatile uint32_t
    s_epoch_start_us32; // time_us_32() of first byte after a gap
static uint32_t s_last_byte_us32;
static TaskHandle_t s_task;

// ---------------- task state ----------------
static QueueHandle_t s_fix_q;
static gps_stats_t s_stats; // isr counters are added on read
static volatile gps_sentence_cb_t s_cb;
static volatile int s_restart_req = -1;
static uint32_t s_seq;

static char s_line[NMEA_MAX_LINE];
static int s_line_len; // 0 = waiting for '$'

// epoch merge: one GGA + one RMC with the same UTC time string -> one fix
static nmea_gga_t s_gga;
static bool s_have_gga;
static uint64_t s_gga_epoch_us;
static nmea_rmc_t s_rmc;
static bool s_have_rmc;
static uint64_t s_rmc_epoch_us;

// =====================================================================
// ISR
// =====================================================================
static void gps_uart_irq(void) {
  uart_hw_t *hw = uart_get_hw(GPS_UART);
  bool line_end = false;

  while (!(hw->fr & UART_UARTFR_RXFE_BITS)) {
    uint32_t dr = hw->dr;
    uint32_t now = time_us_32();
    if (now - s_last_byte_us32 > GPS_EPOCH_GAP_US)
      s_epoch_start_us32 = now;
    s_last_byte_us32 = now;

    if (dr & UART_UARTDR_OE_BITS)
      s_isr_overruns++; // hardware FIFO overflowed before this byte
    if (dr &
        (UART_UARTDR_BE_BITS | UART_UARTDR_PE_BITS | UART_UARTDR_FE_BITS)) {
      s_isr_uart_errors++;
      continue;
    }

    uint32_t head = s_head;
    uint32_t tail = __atomic_load_n(&s_tail, __ATOMIC_ACQUIRE);
    if (head - tail >= RING_SIZE) { // task fell behind; drop byte
      s_isr_overruns++;
      continue;
    }
    uint8_t c = (uint8_t)dr;
    s_ring[head & (RING_SIZE - 1)] = c;
    __atomic_store_n(&s_head, head + 1, __ATOMIC_RELEASE);
    s_isr_bytes++;
    if (c == '\n')
      line_end = true;
  }

  if (line_end && s_task) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

// =====================================================================
// helpers
// =====================================================================
static bool ring_get(uint8_t *c) {
  uint32_t tail = s_tail;
  if (tail == __atomic_load_n(&s_head, __ATOMIC_ACQUIRE))
    return false;
  *c = s_ring[tail & (RING_SIZE - 1)];
  __atomic_store_n(&s_tail, tail + 1, __ATOMIC_RELEASE);
  return true;
}

static void ring_flush(void) {
  __atomic_store_n(&s_tail, __atomic_load_n(&s_head, __ATOMIC_ACQUIRE),
                   __ATOMIC_RELEASE);
  s_line_len = 0;
}

// 32-bit ISR timestamp -> 64-bit (valid while it's < 71 minutes old).
static uint64_t epoch_start_us64(void) {
  uint32_t start = s_epoch_start_us32;
  uint64_t now64 = time_us_64();
  return now64 - (uint32_t)((uint32_t)now64 - start);
}

static void set_state(gps_state_t st) {
  taskENTER_CRITICAL();
  s_stats.state = st;
  taskEXIT_CRITICAL();
}

static void set_baud(uint32_t baud) {
  uart_tx_wait_blocking(GPS_UART);
  uart_set_baudrate(GPS_UART, baud);
  s_stats.baud = baud;
  vTaskDelay(pdMS_TO_TICKS(5));
  ring_flush();
}

static void send_cmd(const char *body) {
  char buf[80];
  int n = nmea_build_command(body, buf, sizeof buf);
  if (n > 0)
    uart_write_blocking(GPS_UART, (const uint8_t *)buf, (size_t)n);
  uart_tx_wait_blocking(GPS_UART);
  vTaskDelay(pdMS_TO_TICKS(50)); // let the module digest it
}

// Feeds one byte to the line assembler. Returns true when s_line holds a full
// line.
static bool line_feed(uint8_t c) {
  if (c == '$') { // a '$' always starts a new sentence
    s_line[0] = '$';
    s_line_len = 1;
    return false;
  }
  if (s_line_len == 0 || c == '\r')
    return false;
  if (c == '\n') {
    s_line[s_line_len] = '\0';
    s_line_len = 0;
    return true;
  }
  if (s_line_len >= NMEA_MAX_LINE - 1 || c < 0x20 || c > 0x7e) {
    s_line_len = 0; // too long or binary garbage: drop
    return false;
  }
  s_line[s_line_len++] = (char)c;
  return false;
}

// =====================================================================
// epoch merge + publish
// =====================================================================
static void publish(const nmea_rmc_t *r, uint64_t r_epoch, const nmea_gga_t *g,
                    uint64_t g_epoch) {
  gps_fix_t f;
  memset(&f, 0, sizeof f);
  f.seq = ++s_seq;
  f.timestamp_us = g ? (g_epoch < r_epoch ? g_epoch : r_epoch) : r_epoch;
  f.has_gga = (g != NULL);

  f.valid = r->active && r->has_pos && (!g || g->quality > 0);
  f.lat_deg = r->lat_deg;
  f.lon_deg = r->lon_deg;
  if (!r->has_pos && g && g->has_pos) {
    f.lat_deg = g->lat_deg;
    f.lon_deg = g->lon_deg;
  }
  f.speed_mps = isnan(r->speed_knots) ? NAN : r->speed_knots * KNOTS_TO_MPS;
  f.course_deg = r->course_deg;
  f.mode = r->mode;
  f.alt_msl_m = g ? g->alt_msl_m : NAN;
  f.geoid_sep_m = g ? g->geoid_sep_m : NAN;
  f.hdop = g ? g->hdop : NAN;
  f.fix_quality = g ? g->quality : 0;
  f.num_sats = g ? g->num_sats : 0;

  f.time_valid = r->t.has_time;
  f.hour = r->t.hour;
  f.min = r->t.min;
  f.sec = r->t.sec;
  f.ms = r->t.ms;
  f.date_valid = r->has_date;
  f.day = r->day;
  f.month = r->month;
  f.year = r->year;

  xQueueOverwrite(s_fix_q, &f);
  s_stats.epochs = s_seq;
  if (!g)
    s_stats.epochs_partial++;
}

static void on_gga(const nmea_gga_t *g) {
  uint64_t ep = epoch_start_us64();
  if (s_have_rmc) {
    s_have_rmc = false;
    if (!strcmp(s_rmc.t.time, g->t.time)) { // RMC came first, this completes it
      publish(&s_rmc, s_rmc_epoch_us, g, ep);
      s_have_gga = false;
      return;
    }
    publish(&s_rmc, s_rmc_epoch_us, NULL, 0); // older RMC never got its GGA
  }
  s_gga = *g; // wait for this epoch's RMC
  s_gga_epoch_us = ep;
  s_have_gga = true;
}

static void on_rmc(const nmea_rmc_t *r) {
  uint64_t ep = epoch_start_us64();
  if (s_have_rmc) // previous RMC never got a GGA
    publish(&s_rmc, s_rmc_epoch_us, NULL, 0);
  s_have_rmc = false;

  if (s_have_gga &&
      !strcmp(s_gga.t.time, r->t.time)) { // usual L76K order: GGA, then RMC
    publish(r, ep, &s_gga, s_gga_epoch_us);
    s_have_gga = false;
    return;
  }
  s_have_gga = false; // stale GGA from another epoch
  s_rmc = *r;
  s_rmc_epoch_us = ep;
  s_have_rmc = true;
}

// Returns true if the line was a checksum-valid NMEA sentence.
static bool handle_line(const char *line, bool running) {
  if (!nmea_checksum_ok(line)) {
    if (running)
      s_stats.checksum_errors++; // at a wrong baud, errors are expected
    return false;
  }
  s_stats.sentences_ok++;

  gps_sentence_cb_t cb = s_cb;
  if (cb)
    cb(line);
  if (!running)
    return true;

  switch (nmea_type(line)) {
  case NMEA_GGA: {
    nmea_gga_t g;
    if (nmea_parse_gga(line, &g))
      on_gga(&g);
    break;
  }
  case NMEA_RMC: {
    nmea_rmc_t r;
    if (nmea_parse_rmc(line, &r))
      on_rmc(&r);
    break;
  }
  case NMEA_TXT: {
    nmea_antenna_t a = nmea_parse_txt_antenna(line);
    if (a != NMEA_ANT_UNKNOWN)
      s_stats.antenna = a;
    break;
  }
  default:
    break;
  }
  return true;
}

// Waits up to `wait` for data, then processes everything buffered.
// Returns the number of valid sentences seen.
static int pump(TickType_t wait, bool running) {
  ulTaskNotifyTake(pdTRUE, wait);
  int valid = 0;
  uint8_t c;
  while (ring_get(&c))
    if (line_feed(c) && handle_line(s_line, running))
      valid++;
  return valid;
}

// Listens for up to `ms` and returns true as soon as one valid sentence
// arrives.
static bool listen_for_nmea(uint32_t ms) {
  TickType_t start = xTaskGetTickCount();
  TickType_t limit = pdMS_TO_TICKS(ms);
  while (xTaskGetTickCount() - start < limit)
    if (pump(pdMS_TO_TICKS(50), false) > 0)
      return true;
  return false;
}

static void pulse_reset(void) {
#if GPS_RESET_PIN >= 0
  gpio_put(GPS_RESET_PIN, 0);
  vTaskDelay(pdMS_TO_TICKS(20));
  gpio_put(GPS_RESET_PIN, 1);
  vTaskDelay(pdMS_TO_TICKS(300));
#endif
}

// Tries each baud rate until the module answers. Blocks until found.
static void detect_baud(void) {
  static const uint32_t rates[] = {GPS_BAUD, 9600,  115200, 38400,
                                   57600,    19200, 4800};
  set_state(GPS_STATE_SEARCHING);
  for (;;) {
    for (size_t i = 0; i < sizeof rates / sizeof rates[0]; i++) {
      if (i > 0 && rates[i] == GPS_BAUD)
        continue; // already tried first
      set_baud(rates[i]);
      if (listen_for_nmea(DETECT_WINDOW_MS))
        return;
    }
    pulse_reset(); // nothing at any rate; kick the module if we can
  }
}

static void configure_module(void) {
  char body[48];
  // Output: GGA and RMC every fix, everything else off (ANT/TXT left as is).
  //         GGA GLL GSA GSV RMC VTG ZDA ANT DHV LPS r r UTC GST r r r TIM
  send_cmd("PCAS03,1,0,0,0,1,0,0,,0,0,,,0,0,,,,0");
#if GPS_CONSTELLATIONS > 0
  snprintf(body, sizeof body, "PCAS04,%d", GPS_CONSTELLATIONS);
  send_cmd(body);
#endif
  snprintf(body, sizeof body, "PCAS02,%d", GPS_FIX_INTERVAL_MS);
  send_cmd(body);
}

// =====================================================================
// task
// =====================================================================
static void gps_hw_init(void) {
#if GPS_WAKE_PIN >= 0
  gpio_init(GPS_WAKE_PIN);
  gpio_set_dir(GPS_WAKE_PIN, GPIO_OUT);
  gpio_put(GPS_WAKE_PIN, 1);
#endif
#if GPS_RESET_PIN >= 0
  gpio_init(GPS_RESET_PIN);
  gpio_set_dir(GPS_RESET_PIN, GPIO_OUT);
  gpio_put(GPS_RESET_PIN, 1);
#endif
  pulse_reset();

  uart_init(GPS_UART, 9600);
  gpio_set_function(GPS_TX_PIN, GPIO_FUNC_UART);
  gpio_set_function(GPS_RX_PIN, GPIO_FUNC_UART);
  gpio_pull_up(GPS_RX_PIN); // idle-high if the module is unplugged
  uart_set_format(GPS_UART, 8, 1, UART_PARITY_NONE);
  uart_set_hw_flow(GPS_UART, false, false);
  uart_set_fifo_enabled(GPS_UART, true);

  int irq = (uart_get_index(GPS_UART) == 0) ? UART0_IRQ : UART1_IRQ;
  irq_set_exclusive_handler(irq, gps_uart_irq);
  irq_set_enabled(irq, true);
  uart_set_irqs_enabled(GPS_UART, true, false); // RX + RX timeout
}

static void gps_task(void *arg) {
  (void)arg;
  gps_hw_init();

  for (;;) {
    detect_baud();

    if (s_stats.baud != GPS_BAUD) {
      char body[24];
      snprintf(body, sizeof body, "PCAS01,%d", GPS_BAUD_CODE);
      send_cmd(body);
      set_baud(GPS_BAUD);
      if (!listen_for_nmea(DETECT_WINDOW_MS)) { // didn't take: start over
        s_stats.redetects++;
        continue;
      }
    }
    configure_module();
    ring_flush();
    s_have_gga = s_have_rmc = false;
    set_state(GPS_STATE_RUNNING);

    TickType_t last_valid = xTaskGetTickCount();
    while (xTaskGetTickCount() - last_valid < pdMS_TO_TICKS(GPS_SILENCE_MS)) {
      int req = s_restart_req;
      if (req >= 0) {
        char body[24];
        snprintf(body, sizeof body, "PCAS10,%d", req);
        send_cmd(body);
        s_restart_req = -1;
        last_valid = xTaskGetTickCount(); // module is quiet while restarting
      }
      if (pump(pdMS_TO_TICKS(100), true) > 0)
        last_valid = xTaskGetTickCount();
    }
    s_stats.redetects++; // silent: module reset / unplugged?
  }
}

// =====================================================================
// public API
// =====================================================================
bool gps_start(void) {
  if (s_task)
    return true;
  s_fix_q = xQueueCreate(1, sizeof(gps_fix_t));
  if (!s_fix_q)
    return false;
  s_stats.state = GPS_STATE_STARTING;
  s_stats.antenna = NMEA_ANT_UNKNOWN;
  return xTaskCreate(gps_task, "gps", GPS_TASK_STACK_WORDS, NULL,
                     GPS_TASK_PRIORITY, &s_task) == pdPASS;
}

bool gps_get_latest(gps_fix_t *out) {
  return s_fix_q && xQueuePeek(s_fix_q, out, 0) == pdTRUE;
}

void gps_get_stats(gps_stats_t *out) {
  taskENTER_CRITICAL();
  *out = s_stats;
  taskEXIT_CRITICAL();
  out->bytes = s_isr_bytes;
  out->overruns = s_isr_overruns;
  out->uart_errors = s_isr_uart_errors;
}

void gps_request_restart(gps_restart_t type) { s_restart_req = (int)type; }

void gps_set_sentence_callback(gps_sentence_cb_t cb) { s_cb = cb; }