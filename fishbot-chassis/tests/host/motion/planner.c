/**
 * \file            planner.c
 * \brief           Check the trajectory envelope under arbitrary retargeting.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/** \brief           Repeat a deterministic stream of signed inputs. */
static double random_value(uint32_t* seed) {
    *seed = *seed * 1664525u + 1013904223u;
    return (double)*seed / UINT32_MAX - .5;
}

/** \brief           Test angular, linear, acceleration and jerk constraints. */
static void properties(fb_chassis_type_t type) {
    fb_geometry_t g = {type, .36, .216, .18, {.001, .001, .001, .001}};
    fb_limits_t l = {.11, .4, .8, .8, 8};
    fb_planner_t p;
    assert(fb_plan_init(&p, &l));
    double prior[4] = {0}, acceleration[4] = {0}, w[4];
    uint32_t seed = 3759;
    fb_planar_t cmd = {.5, 0, .8};
    for (unsigned n = 0; n < 20100; ++n) {
        if (n > 100 && n % 11 == 0) {
            cmd.x = random_value(&seed);
            cmd.y = type == FB_MECANUM_X ? random_value(&seed) : 0;
            cmd.yaw = 4 * random_value(&seed);
        }
        if (n >= 20000)
            cmd = (fb_planar_t){0};
        assert(fb_plan_step(&p, &g, &l, cmd, w));
        double x = (w[0] + w[1] + w[2] + w[3]) / 4;
        double y = (-w[0] + w[1] + w[2] - w[3]) / 4;
        double arm = .18 + (type == FB_MECANUM_X ? .108 : 0);
        double yaw = (-w[0] + w[1] - w[2] + w[3]) / (4 * arm);
        assert(hypot(x, y) <= l.linear_mps + 1e-10);
        assert(fabs(yaw) <= l.yaw_radps + 1e-10);
        if (n < 100)
            assert(fabs(.5 * yaw - .8 * x) <= 1e-10 && x > 0);
        for (int i = 0; i < 4; ++i) {
            double a = (w[i] - prior[i]) * 100;
            assert(fabs(w[i]) <= .18 + 1e-10);
            assert(fabs(a) <= .8 + 1e-9);
            assert(fabs(a - acceleration[i]) * 100 <= 8 + 1e-8);
            prior[i] = w[i];
            acceleration[i] = a;
        }
    }
    for (int i = 0; i < 4; ++i)
        assert(w[i] == 0);
    assert(!fb_plan_step(&p, &g, &l, (fb_planar_t){NAN, 0, 0}, w));
    l.jerk_mps3 = .1;
    assert(!fb_plan_init(&p, &l));
}

/** \brief           A fast brake cannot leak through a filtered zero crossing.
 */
static void reversal(void) {
    fb_geometry_t g = {
        FB_DIFFERENTIAL, .36, .216, .18, {.001, .001, .001, .001}};
    for (int test = 0; test < 2; ++test) {
        fb_limits_t l = {.18, 1, test ? .4 : 1.2, test ? 1.2 : .4, 8};
        fb_planner_t p;
        assert(fb_plan_init(&p, &l));
        double v = 0, w[4];
        for (int n = 0; n < 170; ++n) {
            fb_planar_t target = {n < 65 ? -.12 : n < 75 ? 0 : .12, 0, 0};
            assert(fb_plan_step(&p, &g, &l, target, w));
            double a = (w[0] - v) * 100;
            double bound = v * a < 0 ? l.decel_mps2 : l.accel_mps2;
            assert(fabs(a) <= bound + 1e-9);
            v = w[0];
        }
        assert(fabs(v - .12) < 1e-9);
    }
}

/** \brief           Exact decimal limits and independent wheel-zero vectors. */
static void boundaries(void) {
    fb_limits_t limits = {1, 1, .1615, 1, 1.009375};
    fb_planner_t p;
    assert(fb_plan_init(&p, &limits) && p.width == 32);
    limits.accel_mps2 += 1e-12;
    assert(!fb_plan_init(&p, &limits));
    limits = (fb_limits_t){1, 1, 1, .2187, 2.187};
    assert(fb_plan_init(&p, &limits) && p.width == 20);
    limits = (fb_limits_t){1, 1, 100, 100, 20000};
    fb_geometry_t g = {.track_m = .36, .wheelbase_m = .216, .max_mps = .5};
    double w[4];
    for (int track = 1; track <= 6; ++track) {
        g.track_m = track * .12;
        for (int sign = -1; sign <= 1; sign += 2) {
            for (int side = -1; side <= 1; side += 2) {
                assert(fb_plan_init(&p, &limits));
                fb_planar_t v = {(float)(sign * track * .015), 0,
                                 side * sign * .25};
                assert(fb_plan_step(&p, &g, &limits, v, w));
                int zero = side == 1 ? 0 : 1;
                assert(w[zero] == 0 && w[zero + 2] == 0);
                assert(fabs(w[1 - zero] - sign * track * .03) <=
                       track * .015 * 0x1p-24);
                v.x += sign * 0x1p-26;
                assert(fb_plan_step(&p, &g, &limits, v, w) &&
                       w[zero] * sign > 0);
            }
        }
    }
    g.track_m = .36;
    g.type = FB_MECANUM_X;
    fb_planar_t mixed = {.05f, .014f, .125f};
    assert(fb_plan_step(&p, &g, &limits, mixed, w) && !w[0]);
    assert(fb_plan_step(&p, &g, &limits, (fb_planar_t){0x1p-50, 0, 0}, w));
    assert(w[0] == 0x1p-50);
    puts("PASS decimal widths, signed pivots and isolated tiny velocity");
}

/** \brief           Reject malformed state without emitting a partial step. */
static void invalid_step(void) {
    fb_limits_t l = {.18, 1, .8, .8, 8};
    fb_geometry_t g = {.type = FB_DIFFERENTIAL, .track_m = .36, .max_mps = .18};
    fb_planner_t p;
    fb_planar_t cmd = {.1, 0, 0};
    double target[4] = {1, 2, 3, 4};
    assert(fb_plan_init(&p, &l));
    p.history[2][3] = NAN;
    assert(!fb_plan_step(&p, &g, &l, cmd, target));
    assert(!p.head && !p.ramp[0]);
    for (unsigned i = 0; i < 4; ++i)
        assert(!target[i]);
    assert(fb_plan_init(&p, &l));
    p.ramp[2] = INFINITY;
    assert(!fb_plan_step(&p, &g, &l, cmd, target));
    assert(fb_plan_init(&p, &l));
    l.linear_mps = NAN;
    assert(!fb_plan_step(&p, &g, &l, cmd, target));
    assert(!fb_plan_init(&p, &l));
    assert(!fb_plan_step(&p, &g, &l, cmd, target));
}

/** \brief           Compare upstream base and manual limits on the same X. */
static void x_rotation(void) {
    const fb_limits_t limits[] = {{.18, 1, .8, .8, 8},
                                  {.311, 1.582697, 2.5, 2.5, 170}};
    const double yaw[] = {.18 / .1965, 1.582697};
    for (unsigned i = 0; i < 2; ++i) {
        fb_geometry_t g = {.type = FB_MECANUM_X,
                           .track_m = .177,
                           .wheelbase_m = .216,
                           .max_mps = limits[i].linear_mps};
        fb_planner_t p;
        double w[4];
        assert(fb_plan_init(&p, &limits[i]) && p.width == (i ? 3 : 20));
        for (unsigned n = 0; n < 60; ++n)
            assert(fb_plan_step(&p, &g, &limits[i], (fb_planar_t){0, 0, 2}, w));
        assert(w[0] == -w[1] && w[0] == w[2] && w[1] == w[3]);
        assert(fabs(w[1] / .1965 - yaw[i]) < 1e-12);
    }
}

/** \brief           Verify both physical wheel layouts. */
int main(void) {
    invalid_step();
    boundaries();
    reversal();
    x_rotation();
    properties(FB_DIFFERENTIAL);
    properties(FB_MECANUM_X);
    puts("PASS 40200 synchronized trajectory steps and finite stop");
    return 0;
}
