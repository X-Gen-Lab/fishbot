/**
 * \file            consumer.cpp
 * \brief           Link the public C motion API from C++17.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/motion.h"
#include <cstdio>

/** \brief           Link the public C motion API from C++17. */
int main() {
    const fb_geometry_t g = {
        FB_MECANUM_X, 0.3, 0.2, 0.5, {0.001, 0.001, 0.001, 0.001}};
    const fb_planar_t left = {0.0, 0.25, 0.0};
    double set[4] = {};
    if (!fb_motion_targets(&g, left, 0, 0, 200000, set) || set[0] != -0.25 ||
        set[1] != 0.25 || set[2] != 0.25 || set[3] != -0.25)
        return 1;
    const int32_t counts[4] = {-25, 25, 25, -25};
    fb_planar_t velocity = {}, pose = {};
    double measured[4] = {};
    if (!fb_motion_observe(&g, counts, 100000, measured, &velocity, &pose) ||
        velocity.y < 0.24999 || velocity.y > 0.25001 ||
        !(pose.y > 0.02499 && pose.y < 0.02501))
        return 2;
    std::puts("PASS C++ consumer -> exported C motion API");
    return 0;
}
