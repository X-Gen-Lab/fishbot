/**
 * \file events.h
 * \brief Private diagnostic values. No SDK handles or command tokens.
 */
#ifndef FISHBOT_EVENTS_H
#define FISHBOT_EVENTS_H

#include "fishbot/snapshot.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    FB_EVENT_OFF_FAILURE = 1,
    FB_EVENT_OFF_RECOVERY = 2,
    FB_EVENT_CONTROL = 3,
    FB_EVENT_IMU = 4,
    FB_EVENT_SONAR = 5,
    FB_EVENT_BATTERY = 6,
    FB_EVENT_LED = 7,
    FB_EVENT_CAPACITY = 32
};

/** \brief Current control failure flags, independent of a latched reason. */
enum { FB_EVENT_TIMING_FAILED = 1u, FB_EVENT_OFF_FAILED = 2u };

/**
 * \brief Boot totals. Time in us, stack watermarks and heap sizes in bytes.
 * first_* stores one immutable control failure even when its event drops.
 * The diagnostic scheduler supplies samples_dropped after taking the copy.
 */
typedef struct {
    uint32_t cycle, missed, worst_us;
    uint64_t observations;
    uint32_t p50_us, p95_us, p99_us, overrun;
    uint32_t wake_us, span_us, compute_us, commit_peak_us, copy_us;
    uint32_t off_failures, driver_off_failures, timing_faults, faults;
    uint32_t events_dropped, samples_dropped, queue_peak;
    uint32_t stack, service_stack, diag_stack, heap_min, largest;
    uint32_t first_cycle, first_wakes;
    uint64_t first_release, first_start, first_end, first_prior, first_done;
    int32_t cause, cleanup, watchdog;
    uint32_t first_counts[4];
    uint8_t first_valid, first_reason, first_fault;
} fb_diag_health_t;

/**
 * \brief FIFO record. All times are monotonic us, absent fields are zero.
 * Off failures hold a physical socket mask and first SDK error. A recovery
 * links the last failure in its own retry domain. Control uses raw socket
 * mask, state, reason and current failure bits in error. Its source_seq
 * and source_us are wakes and scheduled release. Sensor records carry the
 * source quality, stamp and sequence even if a read did not advance them.
 */
typedef struct {
    uint64_t at_us, related_us, source_us;
    uint32_t event_seq, cycle;
    uint8_t source, phase, mask, status;
    int32_t error;
    uint32_t related_seq;
    uint32_t raw_counts[4], source_seq;
    int16_t accel_raw[3], gyro_raw[3];
    int32_t adc_raw, adc_mv;
    uint32_t echo_us;
    uint8_t echo_reason;
} fb_diag_event_t;

/* Only snapshot.c calls these helpers, always under its publication lock.
 * All borrowed input is copied by value. Full queues drop the new event. */

/** \brief Append an off callback. Cycle zero denotes startup. */
void fb_events_off(uint64_t at_us, uint32_t cycle, uint8_t phase, uint8_t mask,
                   int32_t error);

/** \brief Compare the previous publication and this completed transaction. */
void fb_events_control(const fb_snapshot_t* previous,
                       const fb_snapshot_t* current);

/** \brief Capture changes at the service publication point, in us. */
void fb_events_sensors(const fb_readings_t* values, uint64_t at_us);

/** \brief Write queue high-water mark and saturated drop count only. */
void fb_events_stats(fb_diag_health_t* out);

/** \brief Copy and consume one event. False leaves out unchanged. */
bool fb_events_take(fb_diag_event_t* out);

#ifdef __cplusplus
}
#endif
#endif
