/** \file plant_test.c
 *  \brief Confirm the plant does not borrow truth from controller estimates.
 */
#include "plant.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/** \brief           Force both clipping signs in the synthetic plant only. */
static void clipping(int sign) {
#ifdef FB_SIL_BASELINE
    const double limit = .15;
#else
    const double limit = 1.;
#endif
    fb_plant_t p;
    fb_plant_init(&p, true, 7);
    fb_controller_t* c = &p.control;
    assert(c->cfg.max_duty == limit);
    /* A locked virtual shaft and test gain make clipping deterministic. */
    p.stalled = 15;
    assert(fb_control_retune(c, 10., 1.5));
    for (unsigned n = 0; n < 40; ++n) {
        fb_mailbox_t m = {.session = 1};
        fb_request_t r = {.session = 1,
                          .seq = n + 1,
                          .received = p.now,
                          .deadline = p.now + 150000};
        if (n == 12) {
            r.token = c->idle_token;
            m.enable = r;
            m.has_enable = true;
        } else if (n >= 14 && n % 4 == 2) {
            r.token = c->arm_epoch;
            r.velocity.x = sign * .18;
            m.drive = r;
            m.has_drive = true;
        }
        if (n == 39)
            m.revoke = true;
        fb_plant_step(&p, &m);
        for (unsigned i = 0; i < 4; ++i) {
            assert(fabs(c->duty[i]) <= limit && p.motor[i] == c->duty[i]);
            if (n == 38)
                assert(p.motor[i] == sign * p.motor_sign[i] * limit);
            if (n == 39)
                assert(p.motor[i] == 0 && c->disabled && !c->arm_epoch);
        }
    }
}

int main(void) {
    clipping(1);
    clipping(-1);
    fb_plant_t p, q;
    fb_plant_init(&p, false, 7);
    fb_plant_init(&q, false, 7);
    assert(p.control.state == FB_BOOT && p.control.cfg.commissioned);
    /* Identical physical wheel inputs, deliberately inconsistent controller. */
    for (unsigned i = 0; i < 4; ++i) {
        q.control.cfg.encoder_sign[i] *= -1;
        q.control.cfg.motor_sign[i] *= -1;
        q.control.cfg.g.meters_per_count[i] *= .5;
        p.motor[i] = q.motor[i] = i % 2 ? .1 : -.1;
    }
    q.control.cfg.g.type = FB_MECANUM_X;
    q.control.cfg.g.track_m = .01;
    q.control.pose.x = 110;
    fb_mailbox_t empty = {0};
    for (unsigned i = 0; i < 50; ++i) {
        fb_plant_step(&p, &empty);
        fb_plant_step(&q, &empty);
        assert(p.truth.x == q.truth.x && p.truth.y == q.truth.y &&
               p.truth.yaw == q.truth.yaw);
        assert(p.gyro == q.gyro);
        for (unsigned j = 0; j < 4; ++j)
            assert(p.sample.count[j] == q.sample.count[j]);
    }
    assert(p.truth.x > .001 && p.control.pose.x > 0 && q.control.pose.x < 110);
    puts("PASS independent plant under intentionally wrong calibration");
    return 0;
}
