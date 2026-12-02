// gps_nmea.h - minimal NMEA 0183 parser for the L76K (GGA, RMC, TXT).
//
// Pure C with no Pico SDK or FreeRTOS dependencies, so it can be unit-tested
// on a PC. gps.c is the only user on the target.
//
// Talker IDs are ignored ($GNGGA, $GPGGA, $BDGGA ... all parse as GGA).

#ifndef GPS_NMEA_H
#define GPS_NMEA_H

#include <stdbool.h>
#include <stdint.h>

#define NMEA_MAX_LINE 120 // standard max is 82 incl. "$" and CRLF; leave slack

typedef enum {
  NMEA_UNKNOWN = 0,
  NMEA_GGA,
  NMEA_RMC,
  NMEA_TXT,
} nmea_type_t;

typedef enum {
  NMEA_ANT_UNKNOWN = 0,
  NMEA_ANT_OK,
  NMEA_ANT_OPEN, // no antenna / cable unplugged
  NMEA_ANT_SHORT,
} nmea_antenna_t;

typedef struct {
  char time[12]; // raw "hhmmss.sss" ("" before the module knows the time)
  bool has_time;
  uint8_t hour, min, sec;
  uint16_t ms;
} nmea_time_t;

typedef struct {
  nmea_time_t t;
  bool has_pos;
  double lat_deg, lon_deg; // + north / + east
  uint8_t quality;         // 0 none, 1 GPS, 2 DGPS, 6 dead reckoning ...
  uint8_t num_sats;        // satellites used
  float hdop;              // NAN if empty
  float alt_msl_m;         // NAN if empty
  float geoid_sep_m;       // NAN if empty
} nmea_gga_t;

typedef struct {
  nmea_time_t t;
  bool active; // status 'A' (valid) vs 'V' (warning)
  bool has_pos;
  double lat_deg, lon_deg;
  float speed_knots; // NAN if empty
  float course_deg;  // true course over ground, NAN if empty
  bool has_date;
  uint8_t day, month;
  uint16_t year; // 4-digit
  char mode; // 'A' autonomous, 'D' differential, 'E' DR, 'N' none, 0 if absent
} nmea_rmc_t;

// Checks "$...*HH" framing and the XOR checksum. `line` must not contain CR/LF.
bool nmea_checksum_ok(const char *line);

// Sentence type from the 3 letters after the talker ID. Does not check the
// checksum.
nmea_type_t nmea_type(const char *line);

// Parsers. Each returns false if the sentence is malformed (the checksum is
// NOT checked here; call nmea_checksum_ok() first).
bool nmea_parse_gga(const char *line, nmea_gga_t *out);
bool nmea_parse_rmc(const char *line, nmea_rmc_t *out);
// Returns NMEA_ANT_UNKNOWN if the TXT sentence isn't an antenna status message.
nmea_antenna_t nmea_parse_txt_antenna(const char *line);

// Builds "$<body>*HH\r\n" into out. Returns length, or 0 if it doesn't fit.
int nmea_build_command(const char *body, char *out, int out_size);

#endif