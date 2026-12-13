/**
 * \file            loaded_test.c
 * \brief           Reverse against residual momentum, then obstruct one shaft.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "plant.h"
#include <assert.h>
#include <stdio.h>

/** \brief           Compare genuine progress with a later locked wheel. */
static void reverse(int sign, unsigned jitter, double scale) {
    fb_plant_t p;
    fb_plant_init(&p, false, 20261213);
    p.load = FB_PLANT_MAX_LOAD;
    p.jitter_us = jitter;
    fb_controller_t* c = &p.control;
    for (int i = 0; i < 4; ++i) {
        p.tau[i] *= FB_PLANT_MAX_TAU_SCALE;
        p.geometry.meters_per_count[i] *= scale;
        c->cfg.g.meters_per_count[i] *= scale;
    }
    for (unsigned n = 0; n < 1300; ++n) {
        fb_mailbox_t m = {.session = 1};
        fb_request_t r = {.session = 1,
                          .seq = n + 1,
                          .received = p.now,
                          .deadline = p.now + 150000};
        if (n == 12) {
            r.token = c->idle_token;
            m.enable = r;
            m.has_enable = true;
        }
        if (n >= 14 && n % 4 == 2) {
            r.token = c->arm_epoch;
            r.velocity.x = sign * (n >= 350 && n < 850 ? -.005 : .005);
            m.drive = r;
            m.has_drive = true;
        }
        if (n == 1200)
            p.stalled = 8;
        fb_plant_step(&p, &m);
        if (n >= 14 && n < 1200)
            assert(c->state == FB_RUN && !c->faults);
        if (n == 349 || n == 849 || n == 1199)
            assert(sign * p.speed[3] * (n == 849 ? -1 : 1) > 0);
    }
    assert(c->state == FB_FAULT && c->reason == FB_STALLED);
    assert(c->disabled && !c->arm_epoch && c->failed_wheel == 4);
}

/** \brief           Exercise both directions and three encoder resolutions. */
int main(void) {
    for (int sign = -1; sign <= 1; sign += 2)
        for (unsigned jitter = 0; jitter <= 5000; jitter += 5000)
            for (double scale = .5; scale <= 2.; scale *= 2.)
                reverse(sign, jitter, scale);
    puts("PASS loaded reversals with residual motion and locked shaft");
    return 0;
}
