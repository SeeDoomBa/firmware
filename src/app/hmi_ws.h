// hmi_ws: tiny HTTP + WebSocket server for the Seedoomba HMI page.
//
// Plain BSD socket calls, so the same file runs on the Pico (lwIP sockets,
// LWIP_SOCKET=1, NO_SYS=0) and on a PC (-DHMI_HOST) for testing.
//   GET /    -> the embedded HMI page (Connection: close)
//   GET /ws  -> WebSocket (RFC 6455): text frames only, robot -> HMI status JSON,
//               HMI -> robot command JSON ({"cmd":"go"}, {"cmd":"imu","key":"r"} ...)
// Not thread safe: one task owns the server (hmi task, core 0).
#ifndef HMI_WS_H
#define HMI_WS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef HMI_MAX_CLIENTS
#define HMI_MAX_CLIENTS 4          // HTTP + WebSocket connections at once
#endif
#ifndef HMI_RX_BUF
#define HMI_RX_BUF 768             // request header / one incoming frame
#endif
#ifndef HMI_HTTP_TIMEOUT_MS
#define HMI_HTTP_TIMEOUT_MS 5000   // half-open HTTP request -> closed
#endif

typedef void (*hmi_cmd_fn)(const char *json, size_t len, void *ctx);

typedef struct {
    int      fd;                   // -1 = free
    uint8_t  state;                // internal
    uint16_t n;                    // bytes in rx
    uint32_t since_ms;
    uint8_t  rx[HMI_RX_BUF];
} hmi_client_t;

typedef struct {
    int            listen_fd;
    hmi_client_t   c[HMI_MAX_CLIENTS];
    const uint8_t *page;
    size_t         page_len;
    hmi_cmd_fn     on_cmd;
    void          *ctx;
    uint32_t       frames_sent, frames_dropped, cmds_rx, ws_opened, pages_served;
} hmi_srv_t;

// Listen on port (80 on the robot). false if the socket can't be opened.
bool hmi_srv_open(hmi_srv_t *s, uint16_t port, const uint8_t *page, size_t page_len,
                  hmi_cmd_fn on_cmd, void *ctx);
// Wait up to timeout_ms for network activity and handle it (accept, HTTP,
// WebSocket frames). Call in a loop.
void hmi_srv_poll(hmi_srv_t *s, uint32_t timeout_ms);
// Send one text frame to every open WebSocket. Never blocks: a client whose
// send buffer is full misses this frame. Returns the number of clients reached.
int hmi_srv_broadcast(hmi_srv_t *s, const char *text, size_t len);
int hmi_srv_ws_count(const hmi_srv_t *s);
uint32_t hmi_now_ms(void);

// ---- pure helpers (host-tested) ----
void   hmi_ws_accept_key(const char *client_key, char out[29]);     // base64(SHA1(key+GUID))
size_t hmi_ws_text_header(uint8_t hdr[10], size_t payload_len);     // server frame header
// Parse one client frame from buf. Returns bytes consumed (0 = need more,
// -1 = protocol error). Unmasks in place; *payload points into buf.
int    hmi_ws_parse(uint8_t *buf, size_t n, uint8_t *opcode,
                    uint8_t **payload, size_t *plen);
// Copy the string value of "key" from a flat JSON object. false if absent.
bool   hmi_json_str(const char *json, size_t len, const char *key, char *out, size_t outn);

// The 21 fields of test_fusion's F line, same units:
// angles deg, gyro rad/s, accel m/s², x/y/gps_e/gps_n m (x east, y north).
typedef struct {
    uint32_t t_ms;
    int      status, cal;            // status 0..3, cal 0 first / 1 ok / 2 recal
    float    x, y, yaw, roll, pitch;
    float    gx, gy, gz, ax, ay, az;
    int      gps;                    // 1 = valid fix with a position in the frame
    float    gps_e, gps_n;
    unsigned sats;
    float    hdop, odom;
    uint32_t gaps;
} hmi_imu_t;
// {"imu":[t_ms,status,...,gaps]} — the HMI accepts this array form.
size_t hmi_fmt_imu(char *buf, size_t n, const hmi_imu_t *m);

#endif
