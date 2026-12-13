/**
 * \file            mapping_test.c
 * \brief           Exhaust all four-socket maps and validity masks.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "mapping_profile.h"
#include "profile.h"
#ifdef NDEBUG
#error "FishBot tests require active assertions"
#endif
#include <assert.h>
#include <stdio.h>

/** \brief           Independently follow every connector to its logical wheel.
 */
static void exercise(fb_wheel_map_t map, const fb_calibration_t* physical) {
    fb_calibration_t logical;
    assert(fb_map_calibration(&map, physical, &logical));
    for (unsigned mask = 0; mask < 16; ++mask) {
        fb_feedback_t sample = {
            .valid = mask, .release = 90, .start = 91, .end = 92};
        unsigned expected = 0;
        for (unsigned wheel = 0; wheel < 4; ++wheel) {
            unsigned socket = fb_map_socket(&map, wheel);
            assert(socket == map.socket_of_wheel[wheel]);
            sample.count[socket] = UINT32_MAX - wheel;
            assert(logical.motor_sign[wheel] == physical->motor_sign[socket]);
            assert(logical.encoder_sign[wheel] ==
                   physical->encoder_sign[socket]);
            assert(logical.g.meters_per_count[wheel] ==
                   physical->g.meters_per_count[socket]);
            expected |= ((mask >> socket) & 1U) << wheel;
        }
        fb_map_feedback(&map, &sample);
        for (unsigned i = 0; i < 4; ++i) {
            assert(sample.count[i] == UINT32_MAX - i);
        }
        assert(sample.valid == expected);
        assert(sample.release == 90 && sample.start == 91 && sample.end == 92);
    }
    fb_calibration_t isolated = *physical;
    isolated.channel_mask = 1;
    assert(fb_map_calibration(&map, &isolated, &logical) ==
           (map.socket_of_wheel[0] == 0));
    map.verified = false;
    assert(!fb_map_calibration(&map, physical, &logical));
}

/** \brief           Generate all 256 tuples, including duplicates and gaps. */
int main(void) {
    fb_calibration_t logical, physical = s_board_profile;
    assert(!physical.commissioned && !s_board_mapping.verified);
    assert(fb_map_calibration(&s_board_mapping, &physical, &logical));
    fb_wheel_map_t map = {.verified = true};
    physical.channel_mask = 15;
    physical.commissioned = true;
    for (unsigned i = 0; i < 4; ++i) {
        physical.g.meters_per_count[i] = (i + 1) * 0.0001;
    }
    unsigned accepted = 0;
    for (unsigned code = 0; code < 256; ++code) {
        unsigned bits = 0;
        for (unsigned i = 0; i < 4; ++i) {
            map.socket_of_wheel[i] = (code >> (2 * i)) & 3U;
            bits |= 1U << map.socket_of_wheel[i];
        }
        if (bits == 15) {
            ++accepted;
            exercise(map, &physical);
        } else {
            logical.channel_mask = 42;
            assert(!fb_map_calibration(&map, &physical, &logical));
            assert(logical.channel_mask == 42);
        }
    }
    assert(accepted == 24);
    map = (fb_wheel_map_t){.socket_of_wheel = {0, 2, 1, 3}, .verified = true};
    assert(!fb_map_calibration(&map, &s_board_profile, &logical));
    assert(!fb_map_calibration(NULL, &physical, &logical));
    assert(!fb_map_calibration(&map, NULL, &logical));
    assert(!fb_map_calibration(&map, &physical, NULL));
    assert(!fb_map_calibration(&map, &physical, &physical));
    assert(fb_map_socket(&map, 4) == 4 && fb_map_socket(NULL, 1) == 4);
    physical.channel_mask = 3;
    assert(!fb_map_calibration(&map, &physical, &logical));
    physical.channel_mask = 15;
    for (unsigned i = 0; i < 4; ++i) {
        map = s_board_mapping;
        map.verified = true;
        map.socket_of_wheel[i] = UINT8_MAX;
        assert(!fb_map_calibration(&map, &physical, &logical));
        fb_feedback_t bad = {.valid = 15};
        fb_map_feedback(&map, &bad);
        assert(!bad.valid);
    }
    puts("PASS 24 wheel maps x 16 masks, 232 illegal tuples, M1 isolation");
    return 0;
}
