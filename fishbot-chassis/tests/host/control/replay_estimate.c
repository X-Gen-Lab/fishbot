/**
 * \file            replay_estimate.c
 * \brief           Replay decoded FB1 endpoints with the production estimator.
 */

#include "profile.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>

/** \brief Run one recorded interval and retain unwrapped heading in radians. */
static bool advance(fb_controller_t* c, const fb_feedback_t* sample,
                    const int32_t delta[4], uint32_t dt, double* angle) {
    if (!fb_estimate_step(c, sample, delta, dt))
        return false;
    *angle += c->twist.yaw * dt * 1e-6;
    return isfinite(*angle);
}

/** \brief Consume only the normalized numeric stream from fusion_replay.py. */
int main(void) {
    fb_controller_t wheel = {.cfg = s_board_profile};
    fb_controller_t mixed = {.cfg = s_board_profile};
    int axis;
    double bias;
    if (scanf("%d %lf", &axis, &bias) != 2 || !axis || axis < -3 || axis > 3 ||
        !(fabs(bias) <= 1.))
        return 1;
    wheel.cfg.imu_axis = 0;
    mixed.cfg.imu_axis = axis;
    mixed.cfg.gyro_bias_radps = bias;
    printf("%s %s\n", FB_CONFIG_SHA256, FB_SOURCE_COMMIT);
    double angle = 0, fused = 0;
    fb_feedback_t old = {0};
    unsigned intervals = 0;
    for (;;) {
        fb_feedback_t s = {0};
        int fields = scanf("%" SCNu64 " %" SCNu32 " %" SCNu32 " %" SCNu32
                           " %" SCNu32 " %" SCNu64 " %" SCNu32 " %lf",
                           &s.end, &s.count[0], &s.count[1], &s.count[2],
                           &s.count[3], &s.imu_us, &s.imu_seq, &s.yaw_radps);
        if (fields == EOF)
            break;
        if (fields != 8 || s.end <= old.end)
            return 1;
        if (!old.end) {
            old = s;
            if (s.imu_us && s.imu_us <= s.end &&
                s.end - s.imu_us < FB_IMU_AGE_US &&
                fabs(s.yaw_radps - bias) <= 35) {
                mixed.estimate.imu_us = s.imu_us;
                mixed.estimate.imu_seq = s.imu_seq;
            }
            continue;
        }
        if (s.end - old.end > 110000)
            return 1;
        uint32_t dt = (uint32_t)(s.end - old.end);
        int32_t delta[4];
        for (int i = 0; i < 4; ++i) {
            uint32_t raw = s.count[i] - old.count[i];
            int64_t n = raw <= INT32_MAX ? (int64_t)raw : raw - 4294967296LL;
            if (n == INT32_MIN || fabs(n * wheel.cfg.g.meters_per_count[i]) >
                                      wheel.cfg.max_feedback_mps * dt * 1e-6)
                return 1;
            delta[i] = (int32_t)n * wheel.cfg.encoder_sign[i];
        }
        if (!advance(&wheel, &s, delta, dt, &angle) ||
            !advance(&mixed, &s, delta, dt, &fused))
            return 1;
        printf("%d %.17g %.17g %.17g %.17g %.17g %.17g\n",
               mixed.estimate.imu_fused, wheel.pose.x, wheel.pose.y, angle,
               mixed.pose.x, mixed.pose.y, fused);
        ++intervals;
        old = s;
    }
    return !intervals || ferror(stdin) || fflush(stdout) != 0;
}
