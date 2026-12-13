/**
 * \file            virtual_time_test.cpp
 * \brief           Distinguish simulation time from local transport age.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "virtual_time.h"
#include <cassert>
#include <cstdio>

int main() {
    fishbot::VirtualTime clock;
    fb_request_t r{};
    uint64_t end{};
    constexpr uint64_t origin = 3951458926, armed = 4200020;
    assert(!clock.window(r, origin, origin, 250, end));
    clock.sample(origin - 10000, armed - 10000);
    clock.sample(origin, armed);
    for (uint64_t delay : {1u, 9999u, 10000u, 18067u, 180000u}) {
        uint64_t now = origin + delay;
        assert(clock.window(r, origin - 1, now, 250, end));
        assert(r.received - r.source_age_us == armed - 1);
        assert(clock.window(r, origin, now, 250, end));
        assert(r.received - r.source_age_us == armed);
        assert(end == origin + 250000);
        assert(r.deadline - r.received <= end - now);
    }
    assert(clock.window(r, origin + 4395, origin + 18067, 250, end));
    assert(r.received - r.source_age_us == armed + 4395);
    assert(r.deadline - r.received == 250000 - 13672);
    assert(!clock.window(r, origin + 1, origin, 250, end));
    assert(!clock.window(r, origin, origin + 150000, 150, end));
    assert(!clock.window(r, origin, origin + 250000, 500, end));
    for (unsigned i = 1; i <= 200; ++i) {
        uint64_t now = origin + i * 9000;
        clock.sample(now, armed + i * 10000);
        if (i >= 25) {
            assert(!clock.window(r, now - 225000, now, 250, end));
            assert(clock.window(r, now - 224999, now, 250, end));
            assert(r.source_age_us == 249999 && r.deadline == r.received + 1);
        }
    }
    std::puts("PASS virtual input epoch, delayed step and both TTL limits");
}
