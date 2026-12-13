/**
 * \file            test_motion.c
 * \brief           Check both kinematic models against reference cases.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <math.h>
#include <stdio.h>

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            fprintf(stderr, "FAIL at line %d: %s\n", __LINE__, #condition);    \
            return 1;                                                          \
        }                                                                      \
    } while (0)

/** \brief           Compare analytic and observed values within tolerance. */
static bool near(double a, double b) {
    return fabs(a - b) < 1e-9;
}

/** \brief           Compare all four wheel targets. */
static bool wheels(const double w[4], double a, double b, double c, double d) {
    return near(w[0], a) && near(w[1], b) && near(w[2], c) && near(w[3], d);
}

/** \brief           Check both kinematic models against reference cases. */
int main(void) {
    /* 为了构造可手算的测试向量，取每计数 0.1 mm。与实板标定分离。 */
    fb_geometry_t g = {
        FB_DIFFERENTIAL, 0.36, 0.0, 0.40, {0.0001, 0.0001, 0.0001, 0.0001}};
    const fb_planar_t forward = {0.1, 0, 0}, left = {0, 0.1, 0},
                      ccw = {0, 0, 1};
    const uint64_t t = UINT64_C(5000000000), ttl = 250000;
    double set[4], w[4];
    fb_planar_t v = {0}, p = {0};

    CHECK(fb_motion_targets(&g, forward, t, t, ttl, set));
    CHECK(wheels(set, .1, .1, .1, .1));
    CHECK(fb_motion_targets(&g, ccw, t, t, ttl, set));
    CHECK(wheels(set, -.18, .18, -.18, .18));
    CHECK(!fb_motion_targets(&g, left, t, t, ttl, set));
    CHECK(wheels(set, 0, 0, 0, 0));
    CHECK(fb_motion_targets(&g, (fb_planar_t){.05, 0, .1}, t, t, ttl, set));
    CHECK(wheels(set, .032, .068, .032, .068));
    puts("PASS differential forward / yaw / lateral rejection / arc");

    g.type = FB_MECANUM_X;
    g.track_m = .177;
    g.wheelbase_m = .216;
    CHECK(fb_motion_targets(&g, left, t, t, ttl, set));
    CHECK(wheels(set, -.1, .1, .1, -.1));
    CHECK(fb_motion_targets(&g, ccw, t, t, ttl, set));
    CHECK(wheels(set, -.1965, .1965, -.1965, .1965));
    CHECK(fb_motion_targets(&g, (fb_planar_t){.4, .2, 0}, t, t, ttl, set));
    CHECK(wheels(set, .4 / 3, .4, .4, .4 / 3));
    puts("PASS mecanum lateral / yaw / uniform desaturation");

    CHECK(fb_motion_targets(&g, forward, t, t + ttl - 1, ttl, set));
    CHECK(!fb_motion_targets(&g, forward, t, t + ttl, ttl, set));
    CHECK(wheels(set, 0, 0, 0, 0));
    CHECK(!fb_motion_targets(&g, forward, t + 1, t, ttl, set));
    CHECK(!fb_motion_targets(&g, (fb_planar_t){0, NAN, 0}, t, t, ttl, set));
    CHECK(
        !fb_motion_targets(&g, (fb_planar_t){0, 0, INFINITY}, t, t, ttl, set));
    CHECK(!fb_motion_targets(&g, forward, t, t, 0, set));
    CHECK(wheels(set, 0, 0, 0, 0));
    CHECK(fb_motion_targets(&g, forward, t + ttl, t + ttl, ttl, set));
    puts("PASS TTL boundary / future timestamp / non-finite input / fresh "
         "input");

    CHECK(fb_motion_observe(&g, (int32_t[]){1, 2, 3, 4}, 10000, w, &v, &p));
    CHECK(wheels(w, .01, .02, .03, .04));
    CHECK(near(v.x, .025) && near(v.y, 0) && near(v.yaw, .02 / (4 * .1965)));
    p = (fb_planar_t){0};
    CHECK(fb_motion_observe(&g, (int32_t[]){10, 10, 10, 10}, 10000, w, &v, &p));
    CHECK(near(v.x, .1) && near(p.x, .001) && near(p.y, 0));
    CHECK(fb_motion_observe(&g, (int32_t[]){11, 11, 11, 11}, 11000, w, &v, &p));
    CHECK(near(v.x, .1) && near(p.x, .0021));
    CHECK(!fb_motion_observe(&g, (int32_t[]){1, 2, 3, 4}, 0, w, &v, &p));
    CHECK(near(p.x, .0021) && wheels(w, .1, .1, .1, .1));
    puts("PASS independent ticks / 10 ms integration / jitter / invalid dt");

    p = (fb_planar_t){0, 0, acos(-1.0) / 2};
    CHECK(
        fb_motion_observe(&g, (int32_t[]){-10, 10, 10, -10}, 10000, w, &v, &p));
    CHECK(near(v.y, .1) && near(p.x, -.001) && near(p.y, 0));
    p = (fb_planar_t){0, 0, acos(-1.0) - .001};
    CHECK(
        fb_motion_observe(&g, (int32_t[]){-10, 10, -10, 10}, 10000, w, &v, &p));
    CHECK(p.yaw < -3.13 && p.yaw >= -acos(-1.0));
    g.meters_per_count[2] = 0;
    CHECK(
        !fb_motion_observe(&g, (int32_t[]){10, 10, 10, 10}, 10000, w, &v, &p));
    CHECK(wheels(w, -.1, .1, -.1, .1));
    g.meters_per_count[2] = .0002;
    g.type = FB_DIFFERENTIAL;
    g.track_m = .36;
    CHECK(
        fb_motion_observe(&g, (int32_t[]){-10, 10, -5, 10}, 10000, w, &v, &p));
    CHECK(near(v.x, 0) && near(v.y, 0) && near(v.yaw, .2 / .36));
    puts("PASS 90-degree lateral / angle wrap / per-wheel calibration / "
         "differential observation");
    return 0;
}
