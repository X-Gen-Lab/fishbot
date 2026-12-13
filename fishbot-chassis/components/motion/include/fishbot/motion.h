/**
 * \file            motion.h
 * \brief           Four-wheel kinematics and measured pose integration.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_MOTION_H
#define FISHBOT_MOTION_H

#include "fishbot/types.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { FB_DIFFERENTIAL, FB_MECANUM_X } fb_chassis_type_t;
typedef struct {
    fb_chassis_type_t type;
    double track_m;
    double wheelbase_m;
    double max_mps;
    double meters_per_count[4];
} fb_geometry_t;

/** \brief           Per-wheel rate limits on the 100 Hz release grid. */
enum { FB_PERIOD_US = 10000, FB_SMOOTH_MAX = 32 };
typedef struct {
    double linear_mps, yaw_radps, accel_mps2, decel_mps2, jerk_mps3;
} fb_limits_t;

typedef struct {
    double history[FB_SMOOTH_MAX][4], ramp[4];
    unsigned head, width;
} fb_planner_t;

/**
 * \brief           Start a trajectory from rest, clearing all history.
 * \param[out]      p: Exclusive storage, cleared even on failure.
 * \param[in]       limits: Finite positive SI bounds for this trajectory.
 * \return          False when limits cannot fit the fixed smoothing window.
 */
bool fb_plan_init(fb_planner_t* p, const fb_limits_t* limits);

/**
 * \brief           Advance a synchronized wheel trajectory by one release.
 * \param[in,out]   p: Exclusive initialized state. Reset after withdrawal.
 * \param[in]       g: Fixed wheel geometry, borrowed for this step.
 * \param[in]       limits: Immutable limits used at initialization.
 * \param[in]       cmd: Desired body velocity in m/s and rad/s.
 * \param[out]      target: Four m/s references, cleared on rejection.
 * \return          False for invalid input. Never use for emergency stopping.
 */
bool fb_plan_step(fb_planner_t* p, const fb_geometry_t* g,
                  const fb_limits_t* limits, fb_planar_t cmd, double target[4]);

/**
 * \brief           Limit a body command uniformly across all four wheels.
 * \param[in]       g: Immutable geometry. No arguments may alias.
 * \param[in]       cmd: Body velocity in m/s and rad/s.
 * \param[in]       received_us: Monotonic receipt time.
 * \param[in]       now_us: Observation in the same time domain.
 * \param[in]       ttl_us: Strict age bound in microseconds.
 * \param[out]      out: FL, FR, RL, RR targets in m/s, zero on error.
 * \return          False on expiry, invalid geometry or unsupported motion.
 */
bool fb_motion_targets(const fb_geometry_t* g, fb_planar_t cmd,
                       uint64_t received_us, uint64_t now_us, uint64_t ttl_us,
                       double out[4]);

/**
 * \brief           Integrate an SI body velocity using midpoint yaw.
 * \param[in,out]   pose: Owned pose in metres and radians.
 * \param[in]       v: Body velocity in m/s and rad/s.
 * \param[in]       dt_us: Positive sample duration in microseconds.
 * \return          False preserves the pose on invalid input or overflow.
 */
bool fb_motion_integrate(fb_planar_t* pose, fb_planar_t v, uint32_t dt_us);

/**
 * \brief           Integrate one complete synchronous encoder sample.
 * \param[in]       g: Borrowed geometry with metres per tick.
 * \param[in]       delta: Four signed ticks, already direction corrected.
 * \param[in]       dt_us: Positive elapsed time in microseconds.
 * \param[out]      measured: Wheel velocities in m/s, FL, FR, RL, RR.
 * \param[out]      twist: Body velocities in m/s and rad/s.
 * \param[in,out]   pose: Independent pose in metres and radians.
 * \return          False preserves all outputs. No arguments may alias.
 */
bool fb_motion_observe(const fb_geometry_t* g, const int32_t delta[4],
                       uint32_t dt_us, double measured[4], fb_planar_t* twist,
                       fb_planar_t* pose);
#ifdef __cplusplus
}
#endif

#endif
