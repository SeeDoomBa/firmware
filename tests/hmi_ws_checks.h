// Protocol checks for hmi_ws.c, shared by tests/test_hmi.c (on the Pico) and
// tests/host/test_hmi_ws_host.c (on a PC). Returns the number of failures.
// Each check prints one line: "  ok   ..." or "  FAIL ...".
#ifndef HMI_WS_CHECKS_H
#define HMI_WS_CHECKS_H

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hmi_ws.h"

static int hmi_check_(int ok, const char *what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    return ok ? 0 : 1;
}

static int hmi_ws_checks(void) {
    int f = 0;
    char acc[29];
    hmi_ws_accept_key("dGhlIHNhbXBsZSBub25jZQ==", acc);            // RFC 6455 section 1.3
    f += hmi_check_(strcmp(acc, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") == 0, "handshake key (RFC 6455 vector)");

    uint8_t h[10];
    f += hmi_check_(hmi_ws_text_header(h, 5) == 2 && h[0] == 0x81 && h[1] == 5, "short frame header");
    f += hmi_check_(hmi_ws_text_header(h, 300) == 4 && h[1] == 126 && h[2] == 1 && h[3] == 44,
                    "16-bit length frame header");

    const char *msg = "{\"cmd\":\"go\"}";
    size_t ml = strlen(msg);
    uint8_t fr[64] = {0x81, (uint8_t)(0x80 | ml), 0x37, 0xfa, 0x21, 0x3d};
    for (size_t i = 0; i < ml; i++) fr[6 + i] = (uint8_t)((uint8_t)msg[i] ^ fr[2 + (i & 3)]);
    uint8_t op, *pl;
    size_t plen;
    f += hmi_check_(hmi_ws_parse(fr, 3, &op, &pl, &plen) == 0, "partial frame waits");
    int used = hmi_ws_parse(fr, 6 + ml, &op, &pl, &plen);
    f += hmi_check_(used == (int)(6 + ml) && op == 1 && plen == ml && memcmp(pl, msg, ml) == 0,
                    "masked client frame decoded");
    uint8_t unmasked[4] = {0x81, 0x02, 'h', 'i'};
    f += hmi_check_(hmi_ws_parse(unmasked, 4, &op, &pl, &plen) == -1, "unmasked client frame rejected");
    static uint8_t big[220];
    memset(big, 0, sizeof big);
    big[0] = 0x81; big[1] = 0x80 | 126; big[2] = 0; big[3] = 200;
    memset(big + 8, 'a', 200);
    f += hmi_check_(hmi_ws_parse(big, 208, &op, &pl, &plen) == 208 && plen == 200, "200-byte frame decoded");

    char v[16];
    const char *j = "{\"cmd\":\"imu\", \"key\" : \"N\"}";
    f += hmi_check_(hmi_json_str(j, strlen(j), "cmd", v, sizeof v) && strcmp(v, "imu") == 0 &&
                    hmi_json_str(j, strlen(j), "key", v, sizeof v) && strcmp(v, "N") == 0 &&
                    !hmi_json_str(j, strlen(j), "dir", v, sizeof v), "command JSON parsed");

    hmi_imu_t m = {1234, 3, 1, 1.5f, -2.25f, 90.0f, 0.5f, -1.0f, 0.01f, 0, 0.5f,
                   0.1f, 0, 9.81f, 1, 1.2f, -2.0f, 9, 0.9f, 3.5f, 2};
    char b[320];
    size_t l = hmi_fmt_imu(b, sizeof b, &m);
    f += hmi_check_(l > 0 && strcmp(b, "{\"imu\":[1234,3,1,1.500,-2.250,90.00,0.50,-1.00,0.0100,0.0000,"
                                       "0.5000,0.100,0.000,9.810,1,1.20,-2.00,9,0.9,3.500,2]}") == 0,
                    "imu frame text (float printf)");
    m.x = NAN;
    hmi_fmt_imu(b, sizeof b, &m);
    f += hmi_check_(strstr(b, "nan") == NULL, "NaN never reaches the JSON");
    return f;
}

#endif
