#pragma once

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#define CW_SHIM_ABI_VERSION 2

#ifdef __cplusplus
extern "C" {
#endif

typedef struct cw_subscription cw_subscription;

// The handle and its poll calls belong to the creating thread.
cw_subscription *cw_open(const char *name, uint64_t event_type);
// Existing PC test publisher only. The collector must handle or ignore SIGUSR2.
cw_subscription *cw_attach(const char *name, uint64_t event_type);
// Positive byte count, 0 on timeout, -1 on transport failure, -2 if too large.
int cw_read(cw_subscription *sub, uint32_t timeout_ms, uint8_t *bytes, size_t capacity,
            uint64_t *received_ns, bool *alive);
void cw_close(cw_subscription *sub);

#ifdef __cplusplus
}
#endif
