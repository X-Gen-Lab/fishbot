/**
 * \file snapshot.h
 * \brief Immutable control and sensor observations, copied by value.
 */
#ifndef FISHBOT_SNAPSHOT_H
#define FISHBOT_SNAPSHOT_H

#include "fishbot/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FB_STARTING,
    FB_DRIVE_READY,
    FB_WORKER_READY,
    FB_READY,
    FB_DRIVE_FAILED,
    FB_WORKER_FAILED,
    FB_TIMER_FAILED,
    FB_WDT_FAILED
} fb_boot_t;

/**
 * \brief Read-only facts. All timestamps are monotonic microseconds.
 *
 * sample_us marks control publication, previous the last accepted encoder
 * sample. Counts are modulo 2^32 and speeds in m/s. Indices and bit masks
 * are M1..M4 until commissioned. failed_wheel is one-based, zero if unknown.
 * applied_ticks and drive failure masks always use physical socket order.
 * disabled records the last software off acknowledgment only. There is no
 * independent physical off signal on this product.
 *
 * Never infer permission from these diagnostics. Read the sensor status
 * and timestamps independently of the control cycle.
 */
typedef struct {
    fb_boot_t boot;
    fb_drive_state_t state;
    fb_drive_reason_t reason;
    uint64_t sample_us, previous, deadline;
    uint64_t session, idle_token, arm_epoch, request_id, last_seq;
    uint32_t cycle, worst_us, missed, faults, counts[4];
    unsigned channel_mask, failed_wheel, write_mask, valid;
    unsigned fault_write_mask, off_failed_mask, write_failed_mask;
    int16_t applied_ticks[4];
    uint32_t off_failures, timing_faults, driver_off_failures;
    bool off_requested, disabled, physical_off_confirmed;
    bool off_failed, timing_failed, commissioned, permitted;
    bool odom_valid, imu_fused;
    fb_planar_t pose, twist;
    double measured[4], pose_cov[9], twist_cov[9];
    fb_readings_t sensors;
} fb_snapshot_t;

#ifdef __cplusplus
}
#endif
#endif
