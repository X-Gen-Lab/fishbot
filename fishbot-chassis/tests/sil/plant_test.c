/** \file plant_test.c
 *  \brief Confirm the plant does not borrow truth from controller estimates.
 */
#include "plant.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void) {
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
