#include "hmi_ws.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef HMI_HOST
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#define s_socket     socket
#define s_bind       bind
#define s_listen     listen
#define s_accept     accept
#define s_select     select
#define s_recv       recv
#define s_send       send
#define s_setsockopt setsockopt
#define s_close      close
uint32_t hmi_now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000u + t.tv_nsec / 1000000u);
}
#else
#include <errno.h>
#include "lwip/sockets.h"
#include "pico/time.h"
#define s_socket     lwip_socket
#define s_bind       lwip_bind
#define s_listen     lwip_listen
#define s_accept     lwip_accept
#define s_select     lwip_select
#define s_recv       lwip_recv
#define s_send       lwip_send
#define s_setsockopt lwip_setsockopt
#define s_close      lwip_close
uint32_t hmi_now_ms(void) { return to_ms_since_boot(get_absolute_time()); }
#endif

enum { ST_FREE = 0, ST_HTTP, ST_WS };

/* ======================================================================
   SHA-1 (only for the 20-byte WebSocket handshake hash) + base64
   ====================================================================== */
static uint32_t rol(uint32_t v, int n) { return (v << n) | (v >> (32 - n)); }

static void sha1(const uint8_t *msg, size_t len, uint8_t out[20]) {
    uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};
    size_t total = ((len + 8) / 64 + 1) * 64;
    for (size_t off = 0; off < total; off += 64) {
        uint8_t blk[64];
        for (size_t i = 0; i < 64; i++) {
            size_t p = off + i;
            uint64_t bits = (uint64_t)len * 8u;
            if (p < len)                blk[i] = msg[p];
            else if (p == len)          blk[i] = 0x80;
            else if (p >= total - 8)    blk[i] = (uint8_t)(bits >> (8 * (total - 1 - p)));
            else                        blk[i] = 0;
        }
        uint32_t w[80];
        for (int i = 0; i < 16; i++)
            w[i] = (uint32_t)blk[4 * i] << 24 | (uint32_t)blk[4 * i + 1] << 16 |
                   (uint32_t)blk[4 * i + 2] << 8 | blk[4 * i + 3];
        for (int i = 16; i < 80; i++) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for (int i = 0; i < 80; i++) {
            uint32_t f, k;
            if (i < 20)      { f = (b & c) | (~b & d);           k = 0x5A827999u; }
            else if (i < 40) { f = b ^ c ^ d;                    k = 0x6ED9EBA1u; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d);  k = 0x8F1BBCDCu; }
            else             { f = b ^ c ^ d;                    k = 0xCA62C1D6u; }
            uint32_t t = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = t;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    }
    for (int i = 0; i < 5; i++) {
        out[4 * i]     = (uint8_t)(h[i] >> 24);
        out[4 * i + 1] = (uint8_t)(h[i] >> 16);
        out[4 * i + 2] = (uint8_t)(h[i] >> 8);
        out[4 * i + 3] = (uint8_t)h[i];
    }
}

void hmi_ws_accept_key(const char *client_key, char out[29]) {
    static const char guid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    char buf[128];
    size_t kl = strlen(client_key);
    if (kl > sizeof buf - sizeof guid) kl = sizeof buf - sizeof guid;
    memcpy(buf, client_key, kl);
    memcpy(buf + kl, guid, sizeof guid - 1);
    uint8_t d[20];
    sha1((const uint8_t *)buf, kl + sizeof guid - 1, d);
    static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int o = 0;
    for (int i = 0; i < 20; i += 3) {
        uint32_t v = (uint32_t)d[i] << 16 | (uint32_t)(i + 1 < 20 ? d[i + 1] : 0) << 8 |
                     (i + 2 < 20 ? d[i + 2] : 0);
        out[o++] = b64[(v >> 18) & 63];
        out[o++] = b64[(v >> 12) & 63];
        out[o++] = i + 1 < 20 ? b64[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < 20 ? b64[v & 63] : '=';
    }
    out[o] = 0;                                  // 28 chars
}

/* ======================================================================
   WebSocket frames
   ====================================================================== */
size_t hmi_ws_text_header(uint8_t hdr[10], size_t len) {
    hdr[0] = 0x81;                               // FIN + text
    if (len < 126) { hdr[1] = (uint8_t)len; return 2; }
    hdr[1] = 126; hdr[2] = (uint8_t)(len >> 8); hdr[3] = (uint8_t)len;
    return 4;                                    // status frames stay < 64 KB
}

int hmi_ws_parse(uint8_t *buf, size_t n, uint8_t *opcode, uint8_t **payload, size_t *plen) {
    if (n < 2) return 0;
    if (!(buf[0] & 0x80)) return -1;             // fragmented: not used by browsers for short text
    if (!(buf[1] & 0x80)) return -1;             // client frames must be masked
    size_t len = buf[1] & 0x7F, h = 2;
    if (len == 127) return -1;
    if (len == 126) {
        if (n < 4) return 0;
        len = (size_t)buf[2] << 8 | buf[3];
        h = 4;
    }
    if (h + 4 + len > HMI_RX_BUF) return -1;     // bigger than any command
    if (n < h + 4 + len) return 0;
    uint8_t *mask = buf + h, *p = buf + h + 4;
    for (size_t i = 0; i < len; i++) p[i] ^= mask[i & 3];
    *opcode = buf[0] & 0x0F;
    *payload = p;
    *plen = len;
    return (int)(h + 4 + len);
}

/* ======================================================================
   tiny JSON helpers
   ====================================================================== */
bool hmi_json_str(const char *j, size_t len, const char *key, char *out, size_t outn) {
    char pat[40];
    int pl = snprintf(pat, sizeof pat, "\"%s\"", key);
    if (pl <= 0 || (size_t)pl >= sizeof pat || outn == 0) return false;
    for (size_t i = 0; i + (size_t)pl <= len; i++) {
        if (memcmp(j + i, pat, (size_t)pl) != 0) continue;
        size_t k = i + (size_t)pl;
        while (k < len && (j[k] == ' ' || j[k] == ':')) k++;
        if (k >= len || j[k] != '"') return false;
        k++;
        size_t o = 0;
        while (k < len && j[k] != '"' && o + 1 < outn) out[o++] = j[k++];
        out[o] = 0;
        return k < len && j[k] == '"';
    }
    return false;
}

static double fin(float v) { return isfinite(v) ? (double)v : 0.0; }   // JSON has no NaN

size_t hmi_fmt_imu(char *b, size_t n, const hmi_imu_t *m) {
    int r = snprintf(b, n,
        "{\"imu\":[%lu,%d,%d,%.3f,%.3f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,"
        "%d,%.2f,%.2f,%u,%.1f,%.3f,%lu]}",
        (unsigned long)m->t_ms, m->status, m->cal, fin(m->x), fin(m->y), fin(m->yaw),
        fin(m->roll), fin(m->pitch), fin(m->gx), fin(m->gy), fin(m->gz), fin(m->ax),
        fin(m->ay), fin(m->az), m->gps, fin(m->gps_e), fin(m->gps_n), m->sats,
        fin(m->hdop), fin(m->odom), (unsigned long)m->gaps);
    return (r < 0 || (size_t)r >= n) ? 0 : (size_t)r;
}

/* ======================================================================
   sockets
   ====================================================================== */
static bool send_all(int fd, const void *data, size_t len) {
    const uint8_t *p = data;
    while (len) {
        int r = (int)s_send(fd, p, len, 0);
        if (r <= 0) return false;
        p += r;
        len -= (size_t)r;
    }
    return true;
}

static void drop(hmi_client_t *c) {
    if (c->fd >= 0) s_close(c->fd);
    c->fd = -1;
    c->state = ST_FREE;
    c->n = 0;
}

bool hmi_srv_open(hmi_srv_t *s, uint16_t port, const uint8_t *page, size_t page_len,
                  hmi_cmd_fn on_cmd, void *ctx) {
    memset(s, 0, sizeof *s);
    for (int i = 0; i < HMI_MAX_CLIENTS; i++) s->c[i].fd = -1;
    s->page = page; s->page_len = page_len; s->on_cmd = on_cmd; s->ctx = ctx;
    s->listen_fd = s_socket(AF_INET, SOCK_STREAM, 0);
    if (s->listen_fd < 0) return false;
    int one = 1;
    s_setsockopt(s->listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (s_bind(s->listen_fd, (struct sockaddr *)&a, sizeof a) < 0 ||
        s_listen(s->listen_fd, 4) < 0) {
        s_close(s->listen_fd);
        s->listen_fd = -1;
        return false;
    }
    return true;
}

static bool header_has(const char *req, const char *name, const char *want, char *val, size_t vn) {
    // case-insensitive header lookup; copies the value if val != NULL
    size_t nl = strlen(name);
    for (const char *p = req; (p = strchr(p, '\n')) != NULL;) {
        p++;
        size_t i = 0;
        while (i < nl && p[i] && (p[i] | 0x20) == (name[i] | 0x20)) i++;
        if (i != nl || p[i] != ':') continue;
        const char *v = p + i + 1;
        while (*v == ' ') v++;
        size_t l = strcspn(v, "\r\n");
        if (val) {
            if (l >= vn) l = vn - 1;
            memcpy(val, v, l);
            val[l] = 0;
        }
        if (!want) return true;
        for (const char *q = v; q + strlen(want) <= v + l; q++) {   // token contained, any case
            size_t k = 0;
            while (want[k] && (q[k] | 0x20) == (want[k] | 0x20)) k++;
            if (!want[k]) return true;
        }
        return false;
    }
    return false;
}

static void handle_http(hmi_srv_t *s, hmi_client_t *c) {
    c->rx[c->n < HMI_RX_BUF ? c->n : HMI_RX_BUF - 1] = 0;
    char *req = (char *)c->rx;
    if (!strstr(req, "\r\n\r\n")) {
        if (c->n >= HMI_RX_BUF - 1) drop(c);      // header too big
        return;
    }
    char path[64] = "";
    sscanf(req, "GET %63s", path);
    char key[64];
    if (strcmp(path, "/ws") == 0 && header_has(req, "Upgrade", "websocket", NULL, 0) &&
        header_has(req, "Sec-WebSocket-Key", NULL, key, sizeof key)) {
        char acc[29], resp[200];
        hmi_ws_accept_key(key, acc);
        int l = snprintf(resp, sizeof resp,
                         "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                         "Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", acc);
        if (!send_all(c->fd, resp, (size_t)l)) { drop(c); return; }
        c->state = ST_WS;
        c->n = 0;
        s->ws_opened++;
        printf("hmi: WebSocket opened (%d open)\n", hmi_srv_ws_count(s));
#ifndef HMI_HOST
        int one = 1;
        s_setsockopt(c->fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
#endif
        return;
    }
    char hdr[200];
    if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
        int l = snprintf(hdr, sizeof hdr,
                         "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                         "Content-Length: %u\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
                         (unsigned)s->page_len);
        uint32_t t0 = hmi_now_ms();
        if (send_all(c->fd, hdr, (size_t)l) && send_all(c->fd, s->page, s->page_len)) {
            s->pages_served++;
            printf("hmi: GET %s -> page sent (%u bytes, %lu ms)\n", path, (unsigned)s->page_len,
                   (unsigned long)(hmi_now_ms() - t0));
        } else {
            printf("hmi: GET %s -> page send FAILED after %lu ms (client too slow or gone)\n", path,
                   (unsigned long)(hmi_now_ms() - t0));
        }
    } else {
        printf("hmi: GET %s -> 404\n", path);
        static const char nf[] = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
        send_all(c->fd, nf, sizeof nf - 1);
    }
    drop(c);
}

static void handle_ws(hmi_srv_t *s, hmi_client_t *c) {
    for (;;) {
        uint8_t op, *pl;
        size_t len;
        int used = hmi_ws_parse(c->rx, c->n, &op, &pl, &len);
        if (used == 0) return;
        if (used < 0) { drop(c); return; }
        if (op == 0x1) {                                         // text: a command
            s->cmds_rx++;
            if (s->on_cmd) s->on_cmd((const char *)pl, len, s->ctx);
        } else if (op == 0x8) {                                  // close
            static const uint8_t bye[2] = {0x88, 0};
            s_send(c->fd, bye, 2, 0);
            drop(c);
            return;
        } else if (op == 0x9 && len <= 125) {                    // ping -> pong
            uint8_t h[2] = {0x8A, (uint8_t)len};
            if (!send_all(c->fd, h, 2) || !send_all(c->fd, pl, len)) { drop(c); return; }
        }
        memmove(c->rx, c->rx + used, c->n - (size_t)used);
        c->n = (uint16_t)(c->n - (size_t)used);
    }
}

void hmi_srv_poll(hmi_srv_t *s, uint32_t timeout_ms) {
    if (s->listen_fd < 0) return;
    fd_set rd;
    FD_ZERO(&rd);
    FD_SET(s->listen_fd, &rd);
    int maxfd = s->listen_fd;
    for (int i = 0; i < HMI_MAX_CLIENTS; i++)
        if (s->c[i].fd >= 0) {
            FD_SET(s->c[i].fd, &rd);
            if (s->c[i].fd > maxfd) maxfd = s->c[i].fd;
        }
    struct timeval tv = {(long)(timeout_ms / 1000u), (long)(timeout_ms % 1000u) * 1000};
    int r = s_select(maxfd + 1, &rd, NULL, NULL, &tv);
    uint32_t now = hmi_now_ms();
    for (int i = 0; i < HMI_MAX_CLIENTS; i++)                    // stale HTTP requests
        if (s->c[i].state == ST_HTTP && now - s->c[i].since_ms > HMI_HTTP_TIMEOUT_MS) drop(&s->c[i]);
    if (r <= 0) return;

    if (FD_ISSET(s->listen_fd, &rd)) {
        int fd = s_accept(s->listen_fd, NULL, NULL);
        if (fd >= 0) {
            hmi_client_t *slot = NULL;
            for (int i = 0; i < HMI_MAX_CLIENTS && !slot; i++)
                if (s->c[i].fd < 0) slot = &s->c[i];
            if (!slot) {                                         // full: free an idle HTTP one, else refuse
                for (int i = 0; i < HMI_MAX_CLIENTS && !slot; i++)
                    if (s->c[i].state == ST_HTTP) { drop(&s->c[i]); slot = &s->c[i]; }
            }
            if (!slot) {
                s_close(fd);
            } else {
                struct timeval st = {5, 0};                      // page send can't hang the task
                s_setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &st, sizeof st);
                slot->fd = fd; slot->state = ST_HTTP; slot->n = 0; slot->since_ms = now;
            }
        }
    }
    for (int i = 0; i < HMI_MAX_CLIENTS; i++) {
        hmi_client_t *c = &s->c[i];
        if (c->fd < 0 || !FD_ISSET(c->fd, &rd)) continue;
        int got = (int)s_recv(c->fd, c->rx + c->n, (size_t)(HMI_RX_BUF - 1 - c->n), 0);
        if (got <= 0) { drop(c); continue; }
        c->n = (uint16_t)(c->n + got);
        if (c->state == ST_HTTP) handle_http(s, c);
        else handle_ws(s, c);
    }
}

int hmi_srv_broadcast(hmi_srv_t *s, const char *text, size_t len) {
    uint8_t frame[10 + 512];
    if (len > sizeof frame - 10) return 0;
    size_t h = hmi_ws_text_header(frame, len);
    memcpy(frame + h, text, len);
    int sent = 0;
    for (int i = 0; i < HMI_MAX_CLIENTS; i++) {
        hmi_client_t *c = &s->c[i];
        if (c->state != ST_WS) continue;
        int r = (int)s_send(c->fd, frame, h + len, MSG_DONTWAIT);
        if (r == (int)(h + len)) { sent++; s->frames_sent++; }
        else if (r <= 0 && (errno == EWOULDBLOCK || errno == EAGAIN)) s->frames_dropped++;
        else drop(c);                    // error or half a frame on the wire: stream is broken
    }
    return sent;
}

int hmi_srv_ws_count(const hmi_srv_t *s) {
    int n = 0;
    for (int i = 0; i < HMI_MAX_CLIENTS; i++) n += s->c[i].state == ST_WS;
    return n;
}
