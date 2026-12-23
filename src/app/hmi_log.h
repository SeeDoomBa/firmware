// hmi_log: printf output to the HMI page ("Serial" tab).
//
// A second stdio driver next to USB: everything printf writes is also copied
// into a RAM ring buffer (HMI_LOG_BUF_BYTES). The hmi task sends it to the
// browsers as {"log":"..."} frames. USB serial is unchanged.
//
// Writing never waits: when the buffer is full, new text is dropped and the
// page shows "[N bytes lost]". The buffer is only emptied while a browser is
// connected, so the first browser gets the last HMI_LOG_BUF_BYTES of output,
// start-up messages included.
//
// Bytes >= 0x80 are sent as '?': a frame must be valid UTF-8, and a
// multi-byte character could be split between two frames.
#ifndef HMI_LOG_H
#define HMI_LOG_H

#include <stdbool.h>
#include <stddef.h>

#ifndef HMI_LOG_BUF_BYTES
#define HMI_LOG_BUF_BYTES 8192 // power of two
#endif

// Register the stdio driver. Call once, after stdio_init_all(). hmi_start()
// does it.
void hmi_log_init(void);

// hmi task only. Writes the next {"log":"..."} frame (at most cap bytes)
// without removing the text from the buffer, and returns its length (0 when
// there is nothing to send). *taken is what hmi_log_commit() must remove once
// the frame went out.
size_t hmi_log_frame(char *buf, size_t cap, size_t *taken);
void hmi_log_commit(size_t taken);

#endif
