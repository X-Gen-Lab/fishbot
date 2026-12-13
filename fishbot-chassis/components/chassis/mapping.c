/**
 * \file            mapping.c
 * \brief           Keep all controller state in one wheel order.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "mapping.h"
#include <stddef.h>

unsigned fb_map_socket(const fb_wheel_map_t* map, unsigned wheel) {
    return map && wheel < 4 && map->socket_of_wheel[wheel] < 4
               ? map->socket_of_wheel[wheel]
               : 4;
}

bool fb_map_calibration(const fb_wheel_map_t* map,
                        const fb_calibration_t* physical,
                        fb_calibration_t* logical) {
    if (!map || !physical || !logical || logical == physical ||
        (physical->commissioned && !map->verified)) {
        return false;
    }
    /* A single-channel fixture must never redirect M1 to another connector. */
    if (physical->channel_mask != 15 &&
        (physical->channel_mask != 1 || map->socket_of_wheel[0] != 0)) {
        return false;
    }
    unsigned seen = 0;
    for (unsigned i = 0; i < 4; ++i) {
        unsigned socket = fb_map_socket(map, i);
        if (socket >= 4 || (seen & (1U << socket)) ||
            (!physical->commissioned && socket != i)) {
            return false;
        }
        seen |= 1U << socket;
    }
    *logical = *physical;
    for (unsigned i = 0; i < 4; ++i) {
        unsigned socket = map->socket_of_wheel[i];
        logical->motor_sign[i] = physical->motor_sign[socket];
        logical->encoder_sign[i] = physical->encoder_sign[socket];
        logical->g.meters_per_count[i] = physical->g.meters_per_count[socket];
    }
    return true;
}

void fb_map_feedback(const fb_wheel_map_t* map, fb_feedback_t* sample) {
    fb_feedback_t physical = *sample;
    sample->valid = 0;
    for (unsigned i = 0; i < 4; ++i) {
        unsigned socket = fb_map_socket(map, i);
        if (socket >= 4 || physical.valid > 15) {
            sample->valid = 0;
            return;
        }
        sample->count[i] = physical.count[socket];
        if (physical.valid & (1U << socket)) {
            sample->valid |= 1U << i;
        }
    }
}
