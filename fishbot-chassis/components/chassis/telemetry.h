/**
 * \file telemetry.h
 * \brief FB1 diagnostic records for the CPU0 reader. No control inputs.
 *
 * All encoders borrow immutable header and value objects for one call.
 * Use a distinct, caller-owned output buffer of capacity bytes. Success
 * returns the byte count including LF, excluding the terminating NUL.
 * A null argument, invalid field width, zero boot ID or short buffer
 * returns zero and leaves the output untouched. No retained state or I/O.
 */
#ifndef FISHBOT_TELEMETRY_H
#define FISHBOT_TELEMETRY_H

#include "events.h"
#include "fishbot/snapshot.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Five prefix bytes, at most 316 Base64 characters, LF and NUL. */
enum { FB_TELEMETRY_CAPACITY = 323 };

/** \brief Independent diagnostic boot ID, wrapping sequence, monotonic us. */
typedef struct {
    uint64_t boot_id;
    uint32_t frame_seq;
    uint64_t tx_us;
} fb_telemetry_header_t;

/**
 * \brief Device digest (all zero if unknown) and borrowed ASCII C strings.
 * git, config, fw, sdk and board fit 40, 64, 12, 24 and 12 bytes respectively
 * before NUL. period_us is in microseconds. Observe has mode zero.
 */
typedef struct {
    uint8_t device_id[16];
    const char* git;
    const char* config;
    const char* fw;
    const char* sdk;
    const char* board;
    uint32_t period_us;
    uint8_t mode;
    bool commissioned;
} fb_telemetry_identity_t;

/** \brief Encode identity. Empty or nonprintable strings are rejected. */
size_t fb_telemetry_identity(char* out, size_t capacity,
                             const fb_telemetry_header_t* header,
                             const fb_telemetry_identity_t* value);

/**
 * \brief Encode a single snapshot with its corresponding read result.
 * fresh describes the control copy only. Sensor quality is independent.
 * Speeds use binary32 m/s. Missing quantities use canonical quiet NaN.
 */
size_t fb_telemetry_sample(char* out, size_t capacity,
                           const fb_telemetry_header_t* header,
                           const fb_snapshot_t* value, bool fresh);

/** \brief Encode cumulative statistics and the latched first fault. */
size_t fb_telemetry_health(char* out, size_t capacity,
                           const fb_telemetry_header_t* header,
                           const fb_diag_health_t* value);

/** \brief Encode a copied event with its source clock and sequence. */
size_t fb_telemetry_event(char* out, size_t capacity,
                          const fb_telemetry_header_t* header,
                          const fb_diag_event_t* value);

#ifdef __cplusplus
}
#endif
#endif
