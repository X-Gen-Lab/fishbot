/**
 * \file            virtual_time.h
 * \brief           Project local input timestamps into fixed simulation steps.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#ifndef FISHBOT_VIRTUAL_TIME_H
#define FISHBOT_VIRTUAL_TIME_H
#include "fishbot/control.h"
#include <algorithm>

namespace fishbot {
/** \brief           Keep the local start of each admissible model step. */
class VirtualTime {
    static constexpr unsigned slots = FB_MAX_TTL_US / FB_PERIOD_US + 1;
    uint64_t starts_[slots]{};
    unsigned next_{};
    uint64_t model_{};

    /** \brief           Map both ends of an interval with the same rule. */
    uint64_t project(uint64_t local) const {
        for (unsigned i = 0; i < slots; ++i) {
            auto start = starts_[(next_ + slots - 1 - i) % slots];
            if (start && start <= local) {
                auto offset =
                    std::min<uint64_t>(local - start, FB_PERIOD_US - 1);
                return model_ - i * FB_PERIOD_US + offset;
            }
        }
        return 0;
    }

  public:
    /** \brief           Record one completed 10 ms step, in microseconds. */
    void sample(uint64_t local, uint64_t model) {
        starts_[next_] = local;
        next_ = (next_ + 1) % slots;
        model_ = model;
    }

    /** \brief           Check real and model age without extending either. */
    bool window(fb_request_t& r, uint64_t issued, uint64_t now, uint32_t ttl,
                uint64_t& expires) const {
        fb_request_t real{};
        const auto at = project(now);
        if (!at || !fb_command_window(&real, issued, now, ttl, 0, now) ||
            !fb_command_window(&r, project(issued), at, ttl, 0, at))
            return false;
        expires = real.deadline;
        r.deadline = at + std::min(r.deadline - at, expires - now);
        return true;
    }
};
} /* namespace fishbot */
#endif
