/**
 * \file            estimate_test.c
 * \brief           Validate planar noise propagation and sample ownership.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/** \brief           Require positive principal minors after each update. */
static void covariance(const double p[9]) {
    assert(p[1] == p[3] && p[2] == p[6] && p[5] == p[7]);
    assert(p[0] > 0 && p[0] * p[4] > p[1] * p[3]);
    double det = p[0] * (p[4] * p[8] - p[5] * p[7]) -
                 p[1] * (p[3] * p[8] - p[5] * p[6]) +
                 p[2] * (p[3] * p[7] - p[4] * p[6]);
    assert(isfinite(det) && det > 0);
}

/** \brief           Check reuse, wrap, age, axis, bias, fallback and recovery.
 */
int main(void) {
    fb_controller_t mixed = {0};
    mixed.cfg.g = (fb_geometry_t){
        FB_MECANUM_X, .36, .216, .18, {.0002, .0001, .0001, .0001}};
    assert(
        fb_estimate_step(&mixed, &(fb_feedback_t){0}, (int32_t[4]){0}, 10000));
    assert(fabs(mixed.estimate.twist_cov[1] + 3.125e-6) < 1e-15);
    assert(fabs(mixed.estimate.twist_cov[2] + 3.125e-6 / .288) < 1e-15);
    assert(fabs(mixed.estimate.pose_cov[5] - 3.125e-10 / .288) < 1e-15);
    covariance(mixed.estimate.twist_cov);
    covariance(mixed.estimate.pose_cov);
    fb_controller_t c = {0};
    c.cfg.g = (fb_geometry_t){
        FB_DIFFERENTIAL, .4, .2, .3, {.0001, .0001, .0001, .0001}};
    int32_t delta[4] = {10, 10, 10, 10};
    fb_feedback_t s = {.end = 100000,
                       .imu_us = 99900,
                       .imu_seq = UINT32_MAX,
                       .yaw_radps = .21};
    assert(fb_estimate_step(&c, &s, delta, 10000));
    assert(!c.estimate.imu_fused && c.pose.yaw == 0);
    double wheel = c.estimate.twist_cov[8];
    assert(fabs(wheel - (.0009 + .01 * .01 / (24 * .2 * .2))) < 1e-12);
    c.cfg.imu_axis = 3;
    c.cfg.gyro_bias_radps = .01;
    assert(fb_estimate_step(&c, &s, delta, 10000));
    assert(c.estimate.imu_fused);
    assert(fabs(c.twist.yaw - .2 * wheel / (wheel + .000225)) < 1e-12);
    assert(c.estimate.twist_cov[8] < wheel);
    ++s.imu_us;
    assert(fb_estimate_step(&c, &s, delta, 10000));
    assert(!c.estimate.imu_fused && !c.twist.yaw);
    s.imu_seq = 0;
    s.yaw_radps = .01;
    assert(fb_estimate_step(&c, &s, delta, 10000));
    assert(c.estimate.imu_fused && !c.twist.yaw);
    s.end = 200000;
    s.imu_us = 150000;
    ++s.imu_seq;
    assert(fb_estimate_step(&c, &s, delta, 10000) && !c.estimate.imu_fused);
    ++s.imu_us;
    assert(fb_estimate_step(&c, &s, delta, 10000) && c.estimate.imu_fused);
    ++s.imu_seq;
    s.imu_us = s.end + 1;
    assert(fb_estimate_step(&c, &s, delta, 10000) && !c.estimate.imu_fused);
    s.imu_us = s.end;
    s.yaw_radps = NAN;
    assert(fb_estimate_step(&c, &s, delta, 10000) && !c.estimate.imu_fused);
    s.yaw_radps = .41;
    delta[1] = delta[3] = 26;
    for (int i = 0; i < 10000; ++i) {
        ++s.imu_seq;
        s.end += 10000;
        s.imu_us = s.end;
        assert(fb_estimate_step(&c, &s, delta, 10000));
        assert(c.estimate.imu_fused && fabs(c.twist.yaw - .4) < 1e-10);
        covariance(c.estimate.pose_cov);
        covariance(c.estimate.twist_cov);
    }
    fb_controller_t saved = c;
    assert(!fb_estimate_step(&c, &s, delta, 0));
    assert(!memcmp(&c, &saved, sizeof c));
    puts("PASS bias, age, sequence wrap, recovery and 10000 covariance steps");
    return 0;
}
