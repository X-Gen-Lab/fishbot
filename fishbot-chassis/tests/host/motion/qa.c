/**
 * \file            qa.c
 * \brief           Sweep forward and inverse kinematics on a velocity grid.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#define EQ(a, b) assert(fabs((a) - (b)) < 1e-10)

/** \brief           Sweep forward and inverse kinematics on a velocity grid. */
int main(void) {
    int n = 0;
    fb_geometry_t g = {
        FB_DIFFERENTIAL, .4, .1, 1.0, {.0001, .0001, .0001, .0001}};
    double tgt[4], w[4];
    fb_planar_t state = {0}, v = {0};
    for (int m = 0; m <= 1; m++) {
        g.type = m ? FB_MECANUM_X : FB_DIFFERENTIAL;
        g.track_m = m ? .3 : .4;
        for (int i = -7; i <= 7; i++)
            for (int j = -6; j <= 6; j++)
                for (int k = -4; k <= 4; k++) {
                    if (!m && j)
                        continue;
                    fb_planar_t cmd = {.005 * i, .005 * j, .025 * k};
                    int32_t delta[4] = {i - j - k, i + j + k, i + j - k,
                                        i - j + k};
                    assert(fb_motion_targets(&g, cmd, UINT64_MAX - 32,
                                             UINT64_MAX, 33, tgt));
                    for (int t = 0; t < 4; t++)
                        EQ(tgt[t], .005 * delta[t]);
                    state = (fb_planar_t){1, 2, -acos(-1.0) / 2};
                    assert(fb_motion_observe(&g, delta, 20000, w, &v, &state));
                    EQ(v.x, cmd.x);
                    EQ(v.y, cmd.y);
                    EQ(v.yaw, cmd.yaw);
                    if (!k) {
                        EQ(state.x, 1 + .02 * cmd.y);
                        EQ(state.y, 2 - .02 * cmd.x);
                    }
                    for (int t = 0; t < 4; t++)
                        EQ(tgt[t], w[t]);
                    ++n;
                }
    }
    printf("%d signed roundtrip tests pass\n", n);
    assert(!fb_motion_targets(&g, (fb_planar_t){.1, 0, 0}, UINT64_MAX - 32,
                              UINT64_MAX, 32, tgt));
    for (int t = 0; t < 4; t++)
        EQ(tgt[t], 0.);
    for (int k = 0; k < 4; k++) {
        int32_t input[4] = {0};
        input[k] = -9;
        assert(fb_motion_observe(&g, input, 30000, w, &v, &state));
        for (int t = 0; t < 4; t++)
            EQ(w[t], t == k ? -.03 : 0.);
        EQ(v.x, -.0075);
    }
    g.max_mps = .3;
    assert(fb_motion_targets(&g, (fb_planar_t){.3, -.1, -1}, 1, 2, 3, tgt));
    EQ(tgt[0], .3);
    EQ(tgt[1], 0);
    EQ(tgt[2], .2);
    EQ(tgt[3], .1);
    g.track_m = 0;
    assert(!fb_motion_targets(&g, (fb_planar_t){.1, 0, 0}, 1, 2, 3, tgt));
    for (int t = 0; t < 4; t++)
        EQ(tgt[t], 0.);
    puts("expiry, single-wheel observation, coupled saturation and invalid "
         "track pass");
}
