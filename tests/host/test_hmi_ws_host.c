// Host test for hmi_ws.c (same file as on the Pico, built with -DHMI_HOST).
//   unit:   ./test_hmi_ws_host
//   serve:  ./test_hmi_ws_host 8088   (serves the embedded page + fake fusion at 20 Hz)
// Build:
//   python3 -c "d=open('../../web/seedoomba_hmi.html','rb').read();print('const unsigned char hmi_page[]={'+','.join(map(str,d))+'};const unsigned int hmi_page_len=%d;'%len(d))" > hmi_page.c
//   gcc -std=c11 -D_DEFAULT_SOURCE -DHMI_HOST -Wall -Wextra -Werror -Wdouble-promotion
//       -I../../src/app test_hmi_ws_host.c ../../src/app/hmi_ws.c hmi_page.c -lm
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hmi_ws.h"

extern const unsigned char hmi_page[];
extern const unsigned int hmi_page_len;

#include "../hmi_ws_checks.h"

/* ---- serve mode: fake fusion, commands change its state ---- */
static int heading_set, cal_requests;
static float yaw = 37.0f;
static void on_cmd(const char *json, size_t len, void *ctx) {
    (void)ctx;
    char cmd[24], key[4] = "";
    if (!hmi_json_str(json, len, "cmd", cmd, sizeof cmd)) return;
    hmi_json_str(json, len, "key", key, sizeof key);
    printf("CMD %s %s\n", cmd, key);
    fflush(stdout);
    if (!strcmp(cmd, "imu") && key[0] == 'N') { heading_set = 1; yaw = 90.0f; }
    if (!strcmp(cmd, "imu") && key[0] == 'r') cal_requests++;
}

int main(int argc, char **argv) {
    int fails = hmi_ws_checks();
    printf("%s (%d failures)\n", fails ? "UNIT FAIL" : "UNIT OK", fails);
    if (argc < 2) return fails != 0;
    static hmi_srv_t s;
    if (!hmi_srv_open(&s, (uint16_t)atoi(argv[1]), hmi_page, hmi_page_len, on_cmd, NULL)) {
        perror("open");
        return 1;
    }
    printf("serving %u-byte page on :%s\n", hmi_page_len, argv[1]);
    fflush(stdout);
    uint32_t next = hmi_now_ms(), t0 = next;
    float x = 0, y = 0;
    char json[320];
    for (;;) {
        int32_t w = (int32_t)(next - hmi_now_ms());
        hmi_srv_poll(&s, w > 0 ? (uint32_t)w : 0);
        if ((int32_t)(hmi_now_ms() - next) < 0) continue;
        next += 50;
        float t = (float)(hmi_now_ms() - t0) / 1000.0f;
        if (heading_set) { x += 0.006f * cosf(yaw / 57.3f); y += 0.006f * sinf(yaw / 57.3f); yaw += 0.3f; }
        hmi_imu_t m = {hmi_now_ms() - t0, heading_set ? 3 : 2, cal_requests ? 2 : 1, x, y, yaw,
                       2.0f * sinf(t), -1.0f, 0.01f, -0.02f, heading_set ? 0.09f : 0.0f,
                       0.05f, -0.03f, 9.81f, 1, x + 0.4f * sinf(3 * t), y + 0.4f * cosf(2 * t),
                       9, 1.1f, sqrtf(x * x + y * y), 0};
        size_t l = hmi_fmt_imu(json, sizeof json, &m);
        hmi_srv_broadcast(&s, json, l);
    }
}
