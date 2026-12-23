// hmi_server: Wi-Fi access point + the HMI web page + live status over WebSocket.
//
// Task "hmi", pinned to core 0 (HMI_CORE_MASK) with the CYW43 driver and lwIP,
// so radio and network work never delays the robot tasks on core 1.
//   Wi-Fi AP  : SSID HMI_AP_SSID, WPA2 password HMI_AP_PASSWORD, robot at 192.168.4.1
//   Browser   : http://192.168.4.1/  (page connects itself to ws://192.168.4.1/ws)
//   Streams   : fusion + GPS at HMI_IMU_HZ as {"imu":[...21 F-line fields...]},
//               and the mission status (charts, vals, flags, errors, warnings)
//               at HMI_STATUS_HZ from hmi_mission_status(), and printf
//               output as {"log":"..."} (hmi_log.h).
//   Accepts   : {"cmd":"imu","key":"r|n|N|E"}, {"cmd":"abort"};
//               anything else goes to hmi_mission_command() (weak, prints only).
//
// This task is the ONLY one that may call cyw43_arch_* (arch is not thread safe):
// no LED heartbeat task alongside it in main.
#ifndef HMI_SERVER_H
#define HMI_SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include "FreeRTOS.h"

#ifndef HMI_AP_SSID
#define HMI_AP_SSID "Seedoomba"
#endif
#ifndef HMI_AP_PASSWORD
#define HMI_AP_PASSWORD "seedoomba1"      // WPA2 needs >= 8 characters
#endif
#ifndef HMI_AP_CHANNEL
#define HMI_AP_CHANNEL 6                  // 1, 6 or 11 (driver default 3 overlaps 1 and 6)
#endif
#ifndef HMI_WIFI_POWERSAVE_OFF
#define HMI_WIFI_POWERSAVE_OFF 1          // 0 = leave the driver's default power save
#endif
#ifndef HMI_DEBUG
#define HMI_DEBUG 0                       // 1 = print each Wi-Fi start-up step
#endif
#ifndef HMI_WAIT_USB_MS
#define HMI_WAIT_USB_MS 0                 // >0: wait this long for a serial monitor before Wi-Fi
#endif
#ifndef HMI_PORT
#define HMI_PORT 80
#endif
#ifndef HMI_IMU_HZ
#define HMI_IMU_HZ 20                     // same rate as test_fusion's F lines
#endif
#ifndef HMI_STATUS_HZ
#define HMI_STATUS_HZ 5                   // mission status frames (divides HMI_IMU_HZ)
#endif
#ifndef HMI_LOG_FRAMES_PER_TICK
#define HMI_LOG_FRAMES_PER_TICK 4         // printf frames per 50 ms (~40 kB/s at most)
#endif
#ifndef HMI_CORE_MASK
#define HMI_CORE_MASK ((UBaseType_t)1u << 0)   // core 0 (1 = core 0, 2 = core 1)
#endif
#ifndef HMI_ABORT_STOPS_MOTORS
#define HMI_ABORT_STOPS_MOTORS 1          // 0 in test firmware without a motor task
#endif
#ifndef HMI_STACK_WORDS
#define HMI_STACK_WORDS 2048
#endif

// Call before vTaskStartScheduler(), after fusion_start() / gps_start().
// The task brings up Wi-Fi itself once the scheduler runs.
void hmi_start(UBaseType_t priority);

typedef struct {
    bool     wifi_up;
    int      ws_clients;
    int      wifi_stations;   // devices joined to the AP
    unsigned long frames_sent, frames_dropped, cmds_rx, pages_served;
} hmi_status_t;
void hmi_get_status(hmi_status_t *out);

// Commands the HMI sends that this file doesn't handle itself (go, found,
// cleared, rechargedReset, mode, drive, spike, servo, tare, calibrate,
// semiAck). Default: printed and ignored. The mission defines it.
// Runs in the hmi task on core 0: only set flags / event bits from here.
void hmi_mission_command(const char *cmd, const char *json, size_t len);

// Status for the page, HMI_STATUS_HZ times a second while a browser is
// connected. Called with part = 0, 1, 2 ... until it returns 0; each call
// writes one JSON frame (at most 512 bytes, the WebSocket send limit) and
// returns its length. Default: nothing. The mission defines it.
// Runs in the hmi task on core 0.
size_t hmi_mission_status(int part, char *buf, size_t cap);

#endif
