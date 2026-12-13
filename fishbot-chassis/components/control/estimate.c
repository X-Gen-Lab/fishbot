/**
 * \file            estimate.c
 * \brief           Planar dead reckoning with calibrated rate observations.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/control.h"
#include <math.h>
#include <string.h>

/** \brief           Propagate F P F' + G Q G' for midpoint integration. */
static bool propagate(fb_estimate_t* e, fb_planar_t start, fb_planar_t end,
                      fb_planar_t v, double dt) {
    const double dx = end.x - start.x, dy = end.y - start.y;
    const double yaw = start.yaw + .5 * v.yaw * dt;
    const double a = cos(yaw) * dt, b = sin(yaw) * dt;
    const double g[3][3] = {
        {a, -b, -.5 * dy * dt}, {b, a, .5 * dx * dt}, {0, 0, dt}};
    const double f[3] = {-dy, dx, 0};
    const double* p = e->pose_cov;
    double next[9];
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            double value = p[3 * i + j] + f[i] * p[6 + j] +
                           f[j] * p[3 * i + 2] + f[i] * f[j] * p[8];
            for (int k = 0; k < 3; ++k)
                for (int n = 0; n < 3; ++n)
                    value += g[i][k] * g[j][n] * e->twist_cov[3 * k + n];
            if (!isfinite(value) || (i == j && value < 0))
                return false;
            next[3 * i + j] = next[3 * j + i] = value;
        }
    }
    memcpy(e->pose_cov, next, sizeof next);
    return true;
}

bool fb_estimate_step(fb_controller_t* c, const fb_feedback_t* s,
                      const int32_t delta[4], uint32_t dt_us) {
    fb_estimate_t e = c->estimate;
    fb_planar_t pose = c->pose, v;
    double measured[4];
    const fb_geometry_t* g = &c->cfg.g;
    if (!fb_motion_observe(g, delta, dt_us, measured, &v, &pose))
        return false;

    /* Independent endpoint quantization gives 1/6 tick squared. The
     * remaining noise floors are software model assumptions in SI units. */
    double dt = dt_us * 1e-6;
    double k =
        .5 * (g->track_m + (g->type == FB_MECANUM_X ? g->wheelbase_m : 0));
    double* q = e.twist_cov;
    memset(q, 0, sizeof e.twist_cov);
    q[0] = .01 * .01;
    q[4] = .02 * .02;
    q[8] = .03 * .03;
    for (int wheel = 0; wheel < 4; ++wheel) {
        double step = g->meters_per_count[wheel] / dt;
        double lateral = (wheel == 1 || wheel == 2) ? 1 : -1;
        double column[] = {1, g->type == FB_MECANUM_X ? lateral : 0,
                           (wheel % 2 ? 1 : -1) / k};
        for (int i = 0; i < 3; ++i) {
            for (int j = i; j < 3; ++j) {
                q[3 * i + j] += step * step * column[i] * column[j] / 96;
                q[3 * j + i] = q[3 * i + j];
            }
        }
    }
    double wheel = q[8];
    e.imu_fused = false;
    double rate = s->yaw_radps - c->cfg.gyro_bias_radps;
    uint32_t gap = s->imu_seq - e.imu_seq;
    if (c->cfg.imu_axis && s->imu_us > e.imu_us && s->imu_us <= s->end &&
        s->end - s->imu_us < FB_IMU_AGE_US &&
        (!e.imu_us || (gap && gap <= INT32_MAX)) && fabs(rate) <= 35) {
        const double gyro = .015 * .015;
        double weight = wheel / (wheel + gyro);
        v.yaw += weight * (rate - v.yaw);
        q[6] = q[2] = q[2] * (1 - weight);
        q[7] = q[5] = q[5] * (1 - weight);
        q[8] = gyro * weight;
        e.imu_us = s->imu_us;
        e.imu_seq = s->imu_seq;
        e.imu_fused = true;
        pose = c->pose;
        if (!fb_motion_integrate(&pose, v, dt_us))
            return false;
    }
    if (!propagate(&e, c->pose, pose, v, dt))
        return false;
    c->estimate = e;
    c->pose = pose;
    c->twist = v;
    memcpy(c->measured, measured, sizeof measured);
    return true;
}
