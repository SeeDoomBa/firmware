// gps_nmea.c - see gps_nmea.h

#include "gps_nmea.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NMEA_MAX_FIELDS 24

// Splits a copy of `line` (from after '$' up to '*') into comma-separated
// fields. fields[0] is the address ("GNGGA"). Returns the field count, or -1 if
// malformed.
static int split_fields(const char *line, char *buf, int buf_size,
                        char *fields[NMEA_MAX_FIELDS]) {
  if (line[0] != '$')
    return -1;
  const char *star = strchr(line, '*');
  int len = star ? (int)(star - line - 1) : (int)strlen(line + 1);
  if (len <= 0 || len >= buf_size)
    return -1;
  memcpy(buf, line + 1, (size_t)len);
  buf[len] = '\0';

  int n = 0;
  char *p = buf;
  fields[n++] = p;
  while (*p) {
    if (*p == ',') {
      *p = '\0';
      if (n >= NMEA_MAX_FIELDS)
        return -1;
      fields[n++] = p + 1;
    }
    p++;
  }
  return n;
}

static int hexval(char c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  return -1;
}

bool nmea_checksum_ok(const char *line) {
  if (line[0] != '$')
    return false;
  uint8_t cs = 0;
  const char *p = line + 1;
  while (*p && *p != '*')
    cs ^= (uint8_t)*p++;
  if (*p != '*')
    return false;
  int hi = hexval(p[1]);
  if (hi < 0)
    return false; // also stops at '\0'
  int lo = hexval(p[2]);
  if (lo < 0 || p[3] != '\0')
    return false;
  return cs == (uint8_t)((hi << 4) | lo);
}

nmea_type_t nmea_type(const char *line) {
  // "$ttXXX," - proprietary sentences ($PCAS..) are 'P' + 4 chars, never match
  // below.
  if (line[0] != '$' || strlen(line) < 7 || line[6] != ',')
    return NMEA_UNKNOWN;
  const char *s = line + 3;
  if (!strncmp(s, "GGA", 3))
    return NMEA_GGA;
  if (!strncmp(s, "RMC", 3))
    return NMEA_RMC;
  if (!strncmp(s, "TXT", 3))
    return NMEA_TXT;
  return NMEA_UNKNOWN;
}

static float parse_float(const char *s) {
  if (!s || !*s)
    return NAN;
  char *end;
  float v = strtof(s, &end);
  return (end == s) ? NAN : v;
}

static bool parse_time(const char *s, nmea_time_t *t) {
  memset(t, 0, sizeof(*t));
  size_t n = strlen(s);
  if (n >= sizeof(t->time))
    return false;
  memcpy(t->time, s, n + 1);
  if (n == 0)
    return true; // no time yet: valid, just empty
  if (n < 6)
    return false;
  for (int i = 0; i < 6; i++)
    if (s[i] < '0' || s[i] > '9')
      return false;
  t->hour = (uint8_t)((s[0] - '0') * 10 + (s[1] - '0'));
  t->min = (uint8_t)((s[2] - '0') * 10 + (s[3] - '0'));
  t->sec = (uint8_t)((s[4] - '0') * 10 + (s[5] - '0'));
  t->ms = 0;
  if (s[6] == '.') {
    int scale = 100;
    for (const char *p = s + 7; *p >= '0' && *p <= '9' && scale > 0;
         p++, scale /= 10)
      t->ms = (uint16_t)(t->ms + (*p - '0') * scale);
  }
  if (t->hour > 23 || t->min > 59 || t->sec > 60)
    return false;
  t->has_time = true;
  return true;
}

// "ddmm.mmmm" / "dddmm.mmmm" + 'N'/'S'/'E'/'W' -> signed decimal degrees.
static bool parse_coord(const char *val, const char *hemi, double *out) {
  if (!*val || !*hemi)
    return false;
  char *end;
  double v = strtod(val, &end);
  if (end == val || v < 0.0)
    return false;
  double deg = floor(v / 100.0);
  double min = v - deg * 100.0;
  if (min >= 60.0)
    return false;
  double d = deg + min / 60.0;
  switch (hemi[0]) {
  case 'N':
  case 'E':
    break;
  case 'S':
  case 'W':
    d = -d;
    break;
  default:
    return false;
  }
  *out = d;
  return true;
}

bool nmea_parse_gga(const char *line, nmea_gga_t *out) {
  char buf[NMEA_MAX_LINE];
  char *f[NMEA_MAX_FIELDS];
  int n = split_fields(line, buf, sizeof buf, f);
  if (n < 15 || strlen(f[0]) != 5 || strcmp(f[0] + 2, "GGA"))
    return false;

  memset(out, 0, sizeof(*out));
  if (!parse_time(f[1], &out->t))
    return false;
  double lat, lon;
  if (parse_coord(f[2], f[3], &lat) && parse_coord(f[4], f[5], &lon)) {
    out->has_pos = true;
    out->lat_deg = lat;
    out->lon_deg = lon;
  }
  out->quality = (uint8_t)atoi(f[6]);
  out->num_sats = (uint8_t)atoi(f[7]);
  out->hdop = parse_float(f[8]);
  out->alt_msl_m = parse_float(f[9]);
  out->geoid_sep_m = parse_float(f[11]);
  return true;
}

bool nmea_parse_rmc(const char *line, nmea_rmc_t *out) {
  char buf[NMEA_MAX_LINE];
  char *f[NMEA_MAX_FIELDS];
  int n = split_fields(line, buf, sizeof buf, f);
  if (n < 12 || strlen(f[0]) != 5 || strcmp(f[0] + 2, "RMC"))
    return false;

  memset(out, 0, sizeof(*out));
  if (!parse_time(f[1], &out->t))
    return false;
  out->active = (f[2][0] == 'A');
  double lat, lon;
  if (parse_coord(f[3], f[4], &lat) && parse_coord(f[5], f[6], &lon)) {
    out->has_pos = true;
    out->lat_deg = lat;
    out->lon_deg = lon;
  }
  out->speed_knots = parse_float(f[7]);
  out->course_deg = parse_float(f[8]);
  const char *d = f[9];
  if (strlen(d) == 6) {
    out->day = (uint8_t)((d[0] - '0') * 10 + (d[1] - '0'));
    out->month = (uint8_t)((d[2] - '0') * 10 + (d[3] - '0'));
    out->year = (uint16_t)(2000 + (d[4] - '0') * 10 + (d[5] - '0'));
    out->has_date =
        out->day >= 1 && out->day <= 31 && out->month >= 1 && out->month <= 12;
  }
  out->mode = (n > 12 && f[12][0]) ? f[12][0] : 0;
  return true;
}

nmea_antenna_t nmea_parse_txt_antenna(const char *line) {
  char buf[NMEA_MAX_LINE];
  char *f[NMEA_MAX_FIELDS];
  int n = split_fields(line, buf, sizeof buf, f);
  if (n < 5 || strcmp(f[0] + 2, "TXT"))
    return NMEA_ANT_UNKNOWN;
  const char *msg = f[4];
  if (!strcmp(msg, "ANTENNA OK"))
    return NMEA_ANT_OK;
  if (!strcmp(msg, "ANTENNA OPEN"))
    return NMEA_ANT_OPEN;
  if (!strcmp(msg, "ANTENNA SHORT"))
    return NMEA_ANT_SHORT;
  return NMEA_ANT_UNKNOWN;
}

int nmea_build_command(const char *body, char *out, int out_size) {
  uint8_t cs = 0;
  for (const char *p = body; *p; p++)
    cs ^= (uint8_t)*p;
  int n = snprintf(out, (size_t)out_size, "$%s*%02X\r\n", body, cs);
  return (n > 0 && n < out_size) ? n : 0;
}