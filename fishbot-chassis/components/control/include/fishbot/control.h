/**
 * \file            control.h
 * \brief           Single-worker command, feedback and output contract.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_CONTROL_H
#define FISHBOT_CONTROL_H
#include "fishbot/motion.h"
#include "fishbot/types.h"
#ifdef __cplusplus
extern "C" {
#endif

enum { FB_MAX_TTL_US = 250000, FB_IDLE_TOKEN_US = 2000000 };

typedef struct {
    fb_geometry_t g;
    fb_limits_t limits;
    int imu_axis; /* signed 1..3 for body up, 0 if not calibrated */
    double gyro_bias_radps;
    int motor_sign[4], encoder_sign[4];
    double kp, ki, max_duty, max_feedback_mps;
    unsigned
        channel_mask; /* 1 for the isolated M1 fixture or 15 for the chassis */
    bool commissioned;
    double deadband; /* zero unless supported by actuator evidence */
    double min_gain_mps, min_tau_s,
        max_tau_s; /* optional drive response envelope */
    /* Local velocity feedforward, duty, duty per m/s and breakaway duty. */
    double serial_friction_duty, serial_speed_gain, serial_start_duty;
    /* Local trim at full speed error, duty and duty/s. Zero disables each. */
    double serial_trim_duty, serial_trim_per_s;
    /* Symmetric crawl dither amplitude in duty units. Zero disables it. */
    double serial_dither_duty;
} fb_calibration_t;

typedef struct {
    uint64_t session, token, seq, received, deadline;
    fb_planar_t velocity;
    uint32_t source_age_us; /* Includes any uncertainty at receipt. */
} fb_request_t;
typedef struct {
    uint64_t session; /* 0 when link or clock is unavailable */
    bool revoke, emergency, has_enable, has_drive;
    fb_request_t enable, drive; /* token is idle_token or arm_epoch */
} fb_mailbox_t;
typedef struct {
    void* ctx;
    uint64_t (*clock_us)(void*);
    bool (*cancelled)(void*);
    /* Synchronous acceptance of a signed fraction, never physical proof. */
    bool (*write)(void*, unsigned wheel, double signed_duty);
    bool (*off)(void*);
} fb_actuator_t;
/** \brief Per-wheel crawl history. Reset together on off or direction change.
 */
typedef struct {
    uint32_t gap_us;   /* since a new net count in demand direction */
    uint32_t prior_us; /* interval before a single tentative edge */
    uint32_t back;     /* counts below last high-water mark */
} fb_crawl_t;

typedef struct {
    fb_estimate_t estimate;
    fb_calibration_t cfg;
    fb_planner_t planner;
    double target[4];
    fb_drive_state_t state;
    fb_drive_reason_t reason;
    uint64_t session, generation, idle_token, arm_epoch, request_id, last_seq;
    uint64_t checked_us, seen_enable;
    uint64_t last_receipt, armed_since, deadline, previous, prev_release,
        stop_since, idle_since, quiet_since;
    uint32_t counts[4], cycle, worst_us, faults, stall_us[4];
    uint32_t commit_us; /* Output phase including off retries in this step. */
    bool commit_valid;  /* False on clock rewind. */
    bool baseline, disabled, odom_valid;
    bool local_control; /* Startup policy only. ARM is still required. */
    bool off_failed, timing_failed, overrun; /* sticky within one release */
    uint32_t off_failures, timing_faults;
    unsigned fault_write_mask;
    uint64_t quiet_from[4], applied_at[4];
    double stall_distance[4], supported_mps[4];
    int direction[4];
    uint32_t quiet_us[4], reversing_us[4];
    uint32_t launch_us[4];
    fb_crawl_t crawl[4];
    int32_t launch_counts[4]; /* signed net progress, saturates at 3 edges */
    unsigned failed_wheel, write_mask;
    double measured[4], integral[4], duty[4];
    fb_planar_t pose, twist, cmd;
} fb_controller_t;

/**
 * \brief           Update one planar pose with encoder and optional gyro data.
 * \param[in,out]   c: Worker-owned estimate, geometry and calibration.
 * \param[in]       sample: Borrowed feedback with a monotonic end time.
 * \param[in]       delta: Four direction-corrected counts, logical order.
 * \param[in]       dt_us: Time between accepted samples, in microseconds.
 * \return          False leaves the previous estimate unchanged. A missing
 *                  or uncalibrated gyro falls back to wheel-only motion.
 */
bool fb_estimate_step(fb_controller_t* c, const fb_feedback_t* sample,
                      const int32_t delta[4], uint32_t dt_us);

/**
 * \brief           Bound remaining command lifetime at reception.
 * \param[in,out]   r: Request storage. Failure clears its deadline.
 * \param[in]       issued: Sender epoch time in microseconds.
 * \param[in]       epoch_now: Synchronized receiver time in microseconds.
 * \param[in]       ttl_ms: Sender lifetime, capped at 250 ms.
 * \param[in]       uncertainty_us: Extra age deducted before acceptance.
 * \param[in]       received: Local monotonic receipt time in microseconds.
 * \return          False rejects stale, future or overflowing deadlines.
 */
bool fb_command_window(fb_request_t* r, uint64_t issued, uint64_t epoch_now,
                       uint32_t ttl_ms, uint32_t uncertainty_us,
                       uint64_t received);

/**
 * \brief           Initialize private worker state or latch a config fault.
 * \param[out]      c: Exclusive controller, retained by the caller.
 * \param[in]       cfg: Static calibration copied during startup.
 * \param[in]       boot_id: Zero for Observe. A commissioned owner must
 *                  supply a nonzero ID never reused across controller
 *                  resets in the same command domain.
 */
void fb_control_init(fb_controller_t* c, const fb_calibration_t* cfg,
                     uint32_t boot_id);

/**
 * \brief           Initialize local serial control at rest.
 * \param[out]      c: Exclusive controller, retained by the local worker.
 * \param[in]       cfg: Borrowed profile copied with commissioning intact.
 * \param[in]       boot_id: Nonzero ID never reused across worker resets.
 * \note            Invalid configuration or zero ID latches FB_BAD_CONFIG.
 *                  A fresh zero ARM and a subsequent DRIVE with a higher
 *                  sequence number are required before any motion.
 */
void fb_control_init_local(fb_controller_t* c, const fb_calibration_t* cfg,
                           uint32_t boot_id);

/**
 * \brief           Retune the PI between steps on the exclusive worker.
 * \param[in,out]   c: Live controller. No remote write access.
 * \param[in]       kp: Proportional duty per m/s.
 * \param[in]       ki: Integral duty per metre.
 * \return          False preserves both gains if matching the current output
 *                  would exceed integrator headroom or a gain is invalid.
 */
bool fb_control_retune(fb_controller_t* c, double kp, double ki);

/**
 * \brief           Recheck the control deadline at the publication boundary.
 * \param[in,out]   c: Exclusive worker state following this release.
 * \param[in]       s: Same immutable feedback as the control step.
 * \param[in]       now: Current monotonic microseconds.
 * \return          False requests immediate off outside all snapshot locks.
 *                  On failure the estimate is invalidated and grants expire.
 */
bool fb_control_checkpoint(fb_controller_t* c, const fb_feedback_t* s,
                           uint64_t now);

/**
 * \brief           Reset drive state and record the shutdown outcome.
 * \param[in,out]   c: Controller after denial, withdrawal or fault.
 * \param[in]       a: Synchronous worker port. No locks may be held.
 */
void fb_control_off(fb_controller_t* c, const fb_actuator_t* a);

/**
 * \brief           Run one release on the control worker, without blocking.
 * \param[in,out]   c: Exclusive persistent controller, never shared.
 * \param[in]       s: Immutable sample, timestamps in monotonic us.
 * \param[in]       m: Borrowed commands for this cycle only.
 * \param[in]       a: Synchronous callbacks with borrowed context.
 * \note            Failures request off and preserve first fault.
 *                  All parameters are required and non-overlapping.
 */
void fb_control_step(fb_controller_t* c, const fb_feedback_t* s,
                     const fb_mailbox_t* m, const fb_actuator_t* a);
#ifdef __cplusplus
}
#endif
#endif
