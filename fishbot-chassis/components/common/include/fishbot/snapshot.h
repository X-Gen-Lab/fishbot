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
 * release is the scheduled time, start/end bound the actual encoder read
 * and sample_us marks control publication. wakes is the notification count.
 * commit_us is the controller output duration (including in-step retries),
 * usable only with commit_valid. Later publication retries are separate.
 *
 * raw_counts and raw_valid record just this read in M1..M4 order, before
 * mapping. A clear bit means absent, never a measured zero. This historical
 * mask survives a stale read. counts and previous refer to the last accepted
 * encoder endpoint. Counts are modulo 2^32 and speeds in m/s. Indices and
 * masks are M1..M4 until commissioned. failed_wheel is one-based, 0 unknown.
 * applied_ticks and drive failure masks always use physical socket order.
 * disabled records the last software off acknowledgment only. There is no
 * independent physical off signal on this product.
 * after_grant marks a permitted local ARMED sample whose encoder endpoint
 * strictly follows the current grant. It never extends the grant deadline.
 * arm_deferred marks a local IDLE endpoint too close to token rotation to
 * echo in a new ARM request. No token or grant is issued by this flag.
 *
 * Never infer permission from these diagnostics. Read the sensor status
 * and timestamps independently of the control cycle.
 */
typedef struct {
    fb_boot_t boot;
    fb_drive_state_t state;
    fb_drive_reason_t reason;
    uint64_t release, start, end;
    uint64_t sample_us, previous, deadline;
    uint64_t session, idle_token, arm_epoch, request_id, last_seq;
    uint32_t raw_counts[4], wakes, commit_us;
    unsigned raw_valid;
    uint32_t cycle, worst_us, missed, faults, counts[4];
    unsigned channel_mask, failed_wheel, write_mask, valid;
    unsigned fault_write_mask, off_failed_mask, write_failed_mask;
    int16_t applied_ticks[4];
    uint32_t off_failures, timing_faults, driver_off_failures;
    bool off_requested, disabled, physical_off_confirmed;
    bool off_failed, timing_failed, commissioned, local_control, permitted;
    bool odom_valid, imu_fused, commit_valid, after_grant, arm_deferred;
    fb_planar_t pose, twist;
    double measured[4], pose_cov[9], twist_cov[9];
    fb_readings_t sensors;
} fb_snapshot_t;

#ifdef __cplusplus
}
#endif
#endif
