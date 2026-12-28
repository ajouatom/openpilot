#pragma once

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#define CW_SHIM_ABI_VERSION 7

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cw_subscription cw_subscription;

// The handle and its poll calls belong to the creating thread.
cw_subscription *cw_open(const char *name, uint64_t event_type);
// Called once in the dedicated collector before attaching any readers.
int cw_prepare_collector(void);
// Opens the vehicle's own queues to cw_attach for the rest of this process.
// Returns -1 and changes nothing unless this is a device with its usual prefix.
int cw_select_device_queue(void);
// Existing publisher only, in the private test namespace unless the device
// queue was selected. SIGUSR2 must be handled or ignored.
cw_subscription *cw_attach(const char *name, uint64_t event_type);
// The same for one more reader of a queue that cw_attach may hold elsewhere. Any
// declared service: the caller holds the list of what other programs may read.
cw_subscription *cw_attach_feed(const char *name, uint64_t event_type);
// Positive byte count, 0 on timeout, -1 on transport failure, -2 if too large.
int cw_read(cw_subscription *sub, uint32_t timeout_ms, uint8_t *bytes, size_t capacity,
            uint64_t *received_ns, bool *alive);
void cw_close(cw_subscription *sub);

#ifdef __cplusplus
}
#endif
