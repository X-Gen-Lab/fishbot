/**
 * \file            control.c
 * \brief           Single-worker command, feedback and output contract.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/control.h"
#include <math.h>
#include <string.h>

enum {
    FB_SERIAL_STALL_TICKS = FB_DUTY_TICKS * 30 / 100,
    FB_SERIAL_STALL_US = 3000000
};

bool fb_command_window(fb_request_t* r, uint64_t issued, uint64_t epoch_now,
                       uint32_t ttl_ms, uint32_t uncertainty_us,
                       uint64_t received) {
    uint64_t budget = ttl_ms < 250 ? ttl_ms * 1000u : FB_MAX_TTL_US;
    r->received = received;
    r->deadline = 0;
    r->source_age_us = 0;
    if (!issued || epoch_now < issued || budget <= uncertainty_us)
        return false;
    budget -= uncertainty_us;
    uint64_t age = epoch_now - issued;
    if (age >= budget || UINT64_MAX - received < budget - age)
        return false;
    r->source_age_us = (uint32_t)age + uncertainty_us;
    r->deadline = received + (budget - age);
    return true;
}

/** \brief           Validate geometry, polarity and closed-loop limits. */
static bool configured(const fb_calibration_t* g) {
    double speeds[4];
    if (g->imu_axis < -3 || g->imu_axis > 3 ||
        !(fabs(g->gyro_bias_radps) <= 1) ||
        !fb_motion_targets(&g->g, (fb_planar_t){0}, 0, 0, 1, speeds) ||
        !(g->kp > 0 && g->kp < 100 && g->ki >= 0 && g->ki < 1000 &&
          g->max_duty > 0 && g->max_duty <= 1 && g->deadband >= 0 &&
          g->deadband < g->max_duty && g->serial_friction_duty >= 0 &&
          g->serial_friction_duty <= g->serial_start_duty &&
          g->serial_start_duty <= 1 && g->serial_speed_gain >= 0 &&
          g->serial_speed_gain < 100 && g->serial_trim_duty >= 0 &&
          g->serial_trim_duty <= .1 && g->serial_trim_per_s >= 0 &&
          g->serial_trim_per_s <= 2 && g->serial_dither_duty >= 0 &&
          g->serial_dither_duty <= .15 &&
          ((g->min_gain_mps == 0 && g->min_tau_s == 0 && g->max_tau_s == 0) ||
           (g->min_gain_mps > 0 && isfinite(g->min_gain_mps) &&
            g->min_tau_s > 0 && g->min_tau_s <= g->max_tau_s &&
            isfinite(g->max_tau_s))) &&
          g->max_feedback_mps > g->g.max_mps && g->max_feedback_mps < 100) ||
        (g->channel_mask != 1 && g->channel_mask != 15))
        return false;
    for (int i = 0; i < 4; ++i) {
        if ((g->motor_sign[i] != 1 && g->motor_sign[i] != -1) ||
            (g->encoder_sign[i] != 1 && g->encoder_sign[i] != -1) ||
            !(g->g.meters_per_count[i] > 0 && g->g.meters_per_count[i] < 1))
            return false;
    }
    return true;
}

/** \brief           Copy calibration and bind the startup command policy. */
static void initialize(fb_controller_t* c, const fb_calibration_t* cfg,
                       uint32_t boot_id, bool local) {
    memset(c, 0, sizeof *c);
    c->cfg = *cfg;
    c->generation = (uint64_t)boot_id << 32;
    if (((cfg->commissioned || local) && !boot_id) || !configured(cfg) ||
        !fb_plan_init(&c->planner, &cfg->limits)) {
        c->reason = FB_BAD_CONFIG;
        c->state = FB_FAULT;
        c->faults = 1;
        return;
    }
    c->local_control = local;
}

void fb_control_init(fb_controller_t* c, const fb_calibration_t* cfg,
                     uint32_t boot_id) {
    initialize(c, cfg, boot_id, false);
}

void fb_control_init_local(fb_controller_t* c, const fb_calibration_t* cfg,
                           uint32_t boot_id) {
    initialize(c, cfg, boot_id, true);
}

/** \brief           Eligibility alone does not grant a motion lease. */
static bool accepts_commands(const fb_controller_t* c) {
    return c->local_control || c->cfg.commissioned;
}

/** \brief           Preserve the first latched cause and clear permission. */
static void halt(fb_controller_t* c, fb_drive_reason_t reason, uint64_t now,
                 bool fault) {
    if (c->state == FB_FAULT)
        return;
    if (fault || c->state != FB_STOP) {
        c->state = fault ? FB_FAULT : FB_STOP;
        c->reason = reason;
        c->stop_since = now;
        c->quiet_since = 0;
        if (fault) {
            c->fault_write_mask = c->write_mask;
            ++c->faults;
        }
    }
    c->arm_epoch = c->idle_token = c->deadline = 0;
    c->cmd = (fb_planar_t){0};
    memset(c->target, 0, sizeof c->target);
    if (c->planner.width && c->planner.width <= FB_SMOOTH_MAX)
        fb_plan_init(&c->planner, &c->cfg.limits);
}

static void timing_fault(fb_controller_t* c, uint64_t now);

/** \brief           Issue a fresh token only for an eligible session. */
static void idle(fb_controller_t* c, uint64_t now) {
    bool eligible = c->session && accepts_commands(c);
    if (eligible && (uint32_t)c->generation == UINT32_MAX) {
        timing_fault(c, now);
        return;
    }
    c->state = FB_IDLE;
    c->idle_since = now;
    c->idle_token = eligible ? ++c->generation : 0;
}

/** \brief           Require proof issued entirely inside this epoch. */
static bool fresh(const fb_request_t* r, const fb_controller_t* c,
                  uint64_t token, uint64_t now) {
    uint64_t since = c->state == FB_IDLE ? c->idle_since : c->armed_since;
    return r->received > since && r->received - since > r->source_age_us &&
           token && r->session == c->session && r->token == token && r->seq &&
           r->received <= now && now < r->deadline &&
           r->source_age_us < FB_MAX_TTL_US &&
           r->deadline - r->received <= FB_MAX_TTL_US - r->source_age_us;
}

/** \brief           Identify one unambiguous channel, or retain unknown. */
static unsigned channel(unsigned mask) {
    for (unsigned i = 0; i < 4; ++i)
        if (mask == (1u << i))
            return i + 1;
    return 0;
}

/** \brief Track directional progress between accepted encoder samples.
 *  If a single new count bounces back, restore the preceding wait once.
 *  Keep this history separate from the confirmed high-duty fault timer.
 */
static void crawl_edge(fb_crawl_t* wheel, int64_t forward, uint32_t dt) {
    int64_t back = (int64_t)wheel->back - forward;
    uint32_t elapsed = wheel->gap_us + dt;
    if (back < 0) {
        wheel->prior_us = back == -1 ? elapsed : 0;
        elapsed = 0;
    } else if (back > 0) {
        elapsed += wheel->prior_us;
        wheel->prior_us = 0;
    }
    wheel->gap_us = elapsed > 500000 ? 500000 : elapsed;
    wheel->back = back <= 0           ? 0
                  : back > UINT32_MAX ? UINT32_MAX
                                      : (uint32_t)back;
}

/** \brief           Unwrap modulo counters before converting to SI units. */
static bool observe(fb_controller_t* c, const fb_feedback_t* s, uint32_t dt) {
    int32_t delta[4];
    unsigned invalid = 0;
    bool quiet = true;
    for (int i = 0; i < 4; ++i) {
        uint32_t diff = s->count[i] - c->counts[i];
        int64_t n =
            diff <= INT32_MAX ? (int64_t)diff : (int64_t)diff - 4294967296LL;
        double distance = (double)n * c->cfg.g.meters_per_count[i];
        if (n == INT32_MIN ||
            fabs(distance) > c->cfg.max_feedback_mps * dt * 1e-6) {
            invalid |= 1u << i;
            continue;
        }
        delta[i] = (int32_t)n * c->cfg.encoder_sign[i];
        if (n != 0)
            quiet = false;
        /* No part of the sample spanning the zero write is evidence.
         * A changed count moves the baseline to the end of this sample. */
        if (c->duty[i])
            c->quiet_from[i] = 0;
        else if (n || !c->quiet_from[i])
            c->quiet_from[i] = s->end;
        uint64_t quiet_time = c->quiet_from[i] ? s->end - c->quiet_from[i] : 0;
        c->quiet_us[i] =
            quiet_time > UINT32_MAX ? UINT32_MAX : (uint32_t)quiet_time;
    }
    if (invalid) {
        c->failed_wheel = channel(invalid);
        return false;
    }
    if (!fb_estimate_step(c, s, delta, dt))
        return false;
    if (c->local_control && c->state == FB_RUN) {
        for (unsigned i = 0; i < 4; ++i) {
            int64_t forward = (int64_t)c->direction[i] * delta[i];
            crawl_edge(&c->crawl[i], forward, dt);
            if (c->launch_counts[i] >= 3)
                continue;
            int64_t n = c->launch_counts[i] + forward;
            c->launch_counts[i] = n >= 3          ? 3
                                  : n < INT32_MIN ? INT32_MIN
                                                  : (int32_t)n;
        }
    }
    if (!quiet)
        c->quiet_since = 0;
    else if (!c->quiet_since)
        c->quiet_since = s->end;
    return true;
}

/** \brief           Require disabled output and a quiet encoder interval. */
static bool stopped(const fb_controller_t* c, uint64_t now) {
    return c->disabled && c->quiet_since && now - c->quiet_since >= 100000;
}

/** \brief           Consume one mailbox snapshot without accessing drivers. */
static void supervise(fb_controller_t* c, const fb_mailbox_t* m, uint64_t now) {
    bool changed = m->session != c->session;
    if (changed) {
        c->session = m->session;
        c->request_id = c->seen_enable = 0;
        c->last_seq = 0;
    }
    if (c->state == FB_BOOT) {
        idle(c, now);
        return;
    }
    if (c->state == FB_STOP) {
        if (stopped(c, now)) {
            if (!m->revoke)
                idle(c, now);
        } else if (now - c->stop_since >= 1000000) {
            halt(c, FB_STOP_TIMEOUT, now, true);
        }
        return;
    }
    if (m->revoke || changed || (!m->session && c->state != FB_IDLE)) {
        halt(c, m->revoke ? FB_REVOKED : FB_DISCONNECTED, now, false);
        return;
    }
    if (c->state == FB_IDLE) {
        if (now - c->idle_since >= FB_IDLE_TOKEN_US)
            idle(c, now);
        const fb_request_t* r = &m->enable;
        if (!m->has_enable || !c->idle_token || r->session != c->session ||
            r->token != c->idle_token || r->seq <= c->seen_enable)
            return;
        /* Consume even a rejected request. Silence or time passing cannot
         * turn a replay into a new application for permission. */
        c->seen_enable = r->seq;
        if (stopped(c, now) && accepts_commands(c) &&
            fresh(r, c, c->idle_token, now) && c->checked_us < r->deadline &&
            !r->velocity.x && !r->velocity.y && !r->velocity.yaw) {
            if ((uint32_t)c->generation == UINT32_MAX) {
                timing_fault(c, now);
                return;
            }
            /* A request naming the not-yet-issued grant is not a valid
             * pipelined command. Reject the pair before issuing it. */
            if (m->has_drive && m->drive.token == c->generation + 1)
                return;
            c->request_id = r->seq;
            c->idle_token = 0;
            c->arm_epoch = ++c->generation;
            c->deadline = r->deadline;
            c->state = FB_ARMED;
            c->last_receipt = c->armed_since = c->checked_us;
            c->reason = FB_OKAY;
            c->last_seq = c->local_control ? r->seq : 0;
        }
        return; /* an enable never moves a wheel in the same cycle */
    }
    if (!accepts_commands(c) || !c->arm_epoch) {
        halt(c, FB_BAD_CONFIG, now, true);
        return;
    }
    if (now >= c->deadline) {
        halt(c, FB_EXPIRED, now, false);
        return;
    }
    if (m->has_drive) {
        const fb_request_t* r = &m->drive;
        if (!fresh(r, c, c->arm_epoch, now) || r->received < c->last_receipt ||
            r->seq <= c->last_seq) {
            halt(c, FB_BAD_COMMAND, now, false);
            return;
        }
        c->last_receipt = r->received;
        c->last_seq = r->seq;
        c->cmd = r->velocity;
        c->deadline = r->deadline;
        c->state = FB_RUN;
    }
}

/** \brief Signed friction and velocity request, excluding the PI correction. */
static double feedforward(const fb_controller_t* c, double target) {
    if (!c->local_control || !target)
        return 0;
    return copysign(c->cfg.serial_friction_duty, target) +
           target * c->cfg.serial_speed_gain;
}

/** \brief Avoid the full launch ramp on a sustained crawl. Check the
 *  unsmoothed ramp too, so a normal launch cannot start in crawl mode.
 */
static bool crawl(const fb_controller_t* c, unsigned i, double target) {
    return c->local_control && c->cfg.serial_start_duty &&
           (c->cfg.serial_trim_duty || c->cfg.serial_trim_per_s) &&
           fabs(target) < .020 && fabs(c->planner.ramp[i]) < .020;
}

/** \brief Schedule per wheel in m/s. A full-scale error adds the configured
 *  duty and duty/s. Bound quantization gain at creep and recovery time at
 *  cruise. Above crawl, wait for actual net motion before increasing gains.
 */
static bool tracking(const fb_controller_t* c, unsigned i, double target,
                     double* kp, double* ki) {
    const fb_calibration_t* g = &c->cfg;
    bool slow = crawl(c, i, target);
    if (slow || (c->local_control && c->launch_counts[i] >= 3 &&
                 c->direction[i] * target > 0 && c->target[i] * target > 0)) {
        *kp += g->serial_trim_duty / fmax(.003, fabs(target));
        *ki += g->serial_trim_per_s / fmax(.003, fmin(.060, fabs(target)));
    }
    return slow;
}

bool fb_control_retune(fb_controller_t* c, double kp, double ki) {
    if (c->state == FB_FAULT || !(kp > 0 && kp < 100 && ki >= 0 && ki < 1000))
        return false;
    if (c->cfg.kp == kp && c->cfg.ki == ki)
        return true;
    double next[4] = {0};
    for (int i = 0; i < 4; ++i) {
        if (c->state == FB_RUN && (c->cfg.channel_mask & (1u << i)) &&
            c->target[i] != 0 && !c->reversing_us[i]) {
            double p = kp, rate = ki;
            if (tracking(c, i, c->target[i], &p, &rate)) {
                /* Keep the unmodulated center. The written duty includes
                 * dither, which must not become a permanent PI offset. */
                double error = c->target[i] - c->measured[i];
                double limit = fmin(c->cfg.max_duty, c->cfg.serial_start_duty);
                double trim = fmin(limit, c->cfg.serial_friction_duty);
                next[i] = c->integral[i] + (c->cfg.kp - kp) * error;
                if (!(fabs(next[i]) <= trim))
                    return false;
                continue;
            }
            next[i] = c->duty[i] * c->cfg.motor_sign[i] -
                      feedforward(c, c->target[i]) -
                      p * (c->target[i] - c->measured[i]);
            if (!(fabs(next[i]) <= c->cfg.max_duty))
                return false;
        }
    }
    memcpy(c->integral, next, sizeof next);
    c->cfg.kp = kp;
    c->cfg.ki = ki;
    return true;
}

/** \brief           Distinguish the port quantum from motor deadband. */
static bool effective(const fb_controller_t* c, double duty) {
    return fabs(duty) * FB_DUTY_TICKS >= 1 && fabs(duty) > c->cfg.deadband;
}

/** \brief Match the bridge's truncation, including negative commands. */
static bool above_serial_threshold(double duty) {
    return (unsigned)(fabs(duty) * FB_DUTY_TICKS) > FB_SERIAL_STALL_TICKS;
}

/** \brief           Integrate the old command through a sample or write. */
static void accrue(fb_controller_t* c, int i, uint64_t now) {
    uint64_t span = now - c->applied_at[i];
    bool driven = c->local_control ? above_serial_threshold(c->duty[i])
                                   : effective(c, c->duty[i]);
    c->applied_at[i] = now;
    if (driven)
        c->stall_us[i] = span > UINT32_MAX - c->stall_us[i]
                             ? UINT32_MAX
                             : c->stall_us[i] + (uint32_t)span;
    if (c->local_control)
        return;
    double dt = span * 1e-6;
    double speed = fabs(c->target[i]);
    if (c->cfg.min_gain_mps > 0) {
        /* No access to actual shaft speed, load or an injected stall.
         * Under the calibrated load and inertia envelope, use
         * x/(1+x) <= 1-exp(-x) <= x (rise and decay respectively). */
        double goal =
            driven ? c->cfg.min_gain_mps * (fabs(c->duty[i]) - c->cfg.deadband)
                   : 0;
        double start = c->supported_mps[i];
        double ratio = goal >= start ? dt / (c->cfg.max_tau_s + dt)
                                     : fmin(1., dt / c->cfg.min_tau_s);
        double end = start + (goal - start) * ratio;
        c->supported_mps[i] = end;
        /* For long decays the linear bound reaches zero early. */
        double average =
            goal < start && dt > c->cfg.min_tau_s ? goal : (start + end) * .5;
        speed = fmin(speed, fmax(0., average));
    }
    if (driven)
        c->stall_distance[i] += speed * dt;
}

/** \brief           Consume each encoder observation only at sample time. */
static void progress(fb_controller_t* c, int i, uint64_t now) {
    accrue(c, i, now);
    if (c->quiet_us[i] >= 50000 || c->direction[i] * c->measured[i] > 0) {
        c->stall_us[i] = 0;
        c->stall_distance[i] = 0;
        if (c->quiet_us[i] >= 50000 && c->supported_mps[i] > 0)
            c->supported_mps[i] = 0;
    }
}

/** \brief Ramp through breakaway only until net travel proves a start.
 *  Never relaunch a running wheel on lost feedback. The same threshold
 *  applies during the ramp and subsequent velocity regulation.
 */
static double launch(fb_controller_t* c, unsigned i, uint32_t dt, int sign,
                     double request) {
    const fb_calibration_t* g = &c->cfg;
    if (!c->local_control || !g->serial_start_duty)
        return request;
    if (c->launch_counts[i] >= 3 || c->launch_us[i] >= 200000)
        return request;
    c->launch_us[i] += dt;
    if (request * sign <= 0)
        return request;
    double ramp = fmin(1., c->launch_us[i] * 1e-5);
    return sign * fmin(g->max_duty, ramp * g->serial_start_duty);
}

/** \brief Reduce stick-slip after a missed edge. Allow at least one nominal
 *  count and four releases before adding temporary friction compensation.
 *  This term never changes the integral. The stall timer still observes
 *  the final confirmed output, including compensation and dither.
 */
static double crawl_bias(const fb_controller_t* c, unsigned i, double target,
                         double mag) {
    double age = c->crawl[i].gap_us * 1e-6;
    double speed = fabs(target);
    double step = c->cfg.g.meters_per_count[i];
    bool ahead = speed * .04 < step && target * c->integral[i] < 0;
    /* Cut power on the first forward sample, including a return from
     * backlash. After a multi-count jump allow three ticks of coast. */
    if (ahead && (target * c->measured[i] > 0 ||
                  (!c->crawl[i].prior_us && c->crawl[i].gap_us <= 30000)))
        return 0;
    if (age <= .04 || age * speed <= step)
        return mag;
    double delay = age - fmax(.04, step / speed);
    double bias = fmin(1., delay * 10.) * c->cfg.serial_friction_duty;
    /* A rebound followed by a return to the same count is still a gap.
     * Bound time spent waiting for a negative bias to unwind. */
    double ramp = fmin(1., fmax(0., fmin(delay, age - .13) / .08));
    double assisted = fmax(mag + bias, ramp * c->cfg.serial_start_duty);
    /* Below one count per four periods the PI may still be paying off
     * an earlier burst. A returning edge needs no extra kick. Limit a
     * rollback to the friction center, without erasing the elapsed gap. */
    if (ahead && c->crawl[i].gap_us < 250000) {
        double friction = c->cfg.serial_friction_duty;
        if (c->measured[i])
            return fmin(assisted, friction);
        /* Approach breakaway on alternate ticks. Retain a small preload
         * between pulses so the wheel does not have to take up the same
         * backlash each time. A silent encoder still reaches full assist. */
        if (c->crawl[i].gap_us < 220000 && c->cfg.serial_dither_duty) {
            double onset = fmin(1., delay / .06);
            if (!(c->cycle & 1u)) {
                double hold = onset * .8 * friction;
                return fmin(fmax(mag, hold), friction);
            }
            double extra = fmax(0., c->cfg.serial_start_duty - friction -
                                        c->cfg.serial_dither_duty);
            double pulse = onset * friction +
                           fmin(1., fmax(0., (delay - .06) / .08)) * extra;
            return fmax(mag, pulse);
        }
    }
    return assisted;
}

/** \brief Alternate short drive and relief intervals at crawl speed.
 *  Taper near zero and the limit. On sparse counts a second full pulse
 *  can arrive before feedback from the first. Limit that next interval
 *  using only this wheel's last confirmed write, never its PI state.
 */
static double crawl_output(const fb_controller_t* c, unsigned i, double speed,
                           double mag, double limit) {
    double center = fmax(0., fmin(limit, mag));
    double blend = fmin(1., fmax(0., (.020 - speed) * 100.));
    double offset =
        fmin(c->cfg.serial_dither_duty * blend, fmin(center, limit - center));
    double output = center + (c->cycle & 1u ? offset : -offset);
    if (c->cfg.serial_dither_duty &&
        speed * .04 < c->cfg.g.meters_per_count[i] && !c->measured[i] &&
        c->crawl[i].gap_us < 250000 && fabs(c->duty[i]) >= limit) {
        double relief =
            c->cfg.serial_friction_duty + .5 * c->cfg.serial_dither_duty;
        output = fmin(output, relief);
    }
    return output;
}

/** \brief           Stage PI state until every channel commits. */
static bool compute(fb_controller_t* c, uint32_t dt, uint64_t now,
                    double target[4], double integral[4], double duty[4]) {
    const fb_calibration_t* g = &c->cfg;
    for (int i = 0; i < 4; ++i) {
        progress(c, i, now);
        /* Test the confirmed interval, never the next requested output. */
        if (c->local_control && c->stall_us[i] > FB_SERIAL_STALL_US) {
            c->failed_wheel = (unsigned)i + 1;
            halt(c, FB_STALLED, now, true);
            return false;
        }
    }
    if (!fb_plan_step(&c->planner, &g->g, &g->limits, c->cmd, target)) {
        halt(c, FB_BAD_COMMAND, now, false);
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        int sign = (target[i] > 0) - (target[i] < 0);
        /* A new demand direction owns its own breakaway evidence. Keep
         * the confirmed direction and stall timer until the next write. */
        if (c->local_control &&
            (c->target[i] * sign <= 0 || c->direction[i] != sign)) {
            c->launch_us[i] = 0;
            c->launch_counts[i] = 0;
            c->crawl[i] = (fb_crawl_t){0};
        }
        if (!(g->channel_mask & (1u << i)) || !sign) {
            c->reversing_us[i] = 0;
            continue;
        }
        if (c->direction[i] && sign != c->direction[i] &&
            c->quiet_us[i] < 50000) {
            c->reversing_us[i] += dt;
            if (c->reversing_us[i] >= 1000000) {
                c->failed_wheel = (unsigned)i + 1;
                halt(c, FB_STOP_TIMEOUT, now, true);
                return false;
            }
            continue;
        }
        c->reversing_us[i] = 0;
        double kp = g->kp, ki = g->ki;
        bool slow = tracking(c, i, target[i], &kp, &ki);
        double e = target[i] - c->measured[i];
        double p = feedforward(c, target[i]) + kp * e;
        /* At creep integrate the distance owed by the preceding interval.
         * Do not charge a new target for coasting before its first write. */
        double error = e;
        if (slow)
            error = c->direction[i] == sign && c->target[i] * sign > 0
                        ? c->target[i] - c->measured[i]
                        : 0;
        double next = c->integral[i] + ki * error * (dt * 1e-6);
        if (!isfinite(p + next)) {
            halt(c, FB_BAD_MATH, now, true);
            return false;
        }
        double limit =
            slow ? fmin(g->max_duty, g->serial_start_duty) : g->max_duty;
        if ((p + next > limit && error > 0) || (p + next < -limit && error < 0))
            next = c->integral[i];
        integral[i] = fmax(-limit, fmin(limit, next));
        if (slow) {
            /* Preserve a wheel's negative friction correction across edges.
             * A wheel ahead of its target can coast, never reverse. */
            double trim = fmin(limit, g->serial_friction_duty);
            integral[i] = fmax(-trim, fmin(trim, next));
            double mag = crawl_bias(c, i, target[i], sign * (p + integral[i]));
            duty[i] = g->motor_sign[i] * sign *
                      crawl_output(c, i, fabs(target[i]), mag, limit);
            c->launch_us[i] = 200000;
            continue;
        }
        c->crawl[i] = (fb_crawl_t){0};
        double request = fmax(-limit, fmin(limit, p + integral[i]));
        duty[i] = g->motor_sign[i] * launch(c, i, dt, sign, request);
        /* A speed overshoot can reduce torque to zero, never reverse the
         * bridge. */
        if (duty[i] * g->motor_sign[i] * sign < 0) {
            duty[i] = 0;
            /* Below one count per sample, a single edge is not a
             * sustained overspeed. Retain only same-direction bias. */
            if (fabs(target[i]) * (dt * 1e-6) >= g->g.meters_per_count[i] ||
                integral[i] * sign < 0)
                integral[i] = 0;
        }
        /* The next shutdown can complete as late as the next release
         * plus one transaction. Work with differences, even near wrap. */
        uint64_t reserve = 2 * FB_PERIOD_US - (now - c->prev_release);
        if (!c->local_control && effective(c, duty[i]) &&
            c->stall_us[i] >= 300000 - reserve &&
            c->stall_distance[i] >= g->g.meters_per_count[i]) {
            c->failed_wheel = (unsigned)i + 1;
            halt(c, FB_STALLED, now, true);
            return false;
        }
    }
    return true;
}

/** \brief           Preserve the transaction's first timing violation. */
static void timing_fault(fb_controller_t* c, uint64_t now) {
    if (!c->timing_failed && c->timing_faults != UINT32_MAX)
        ++c->timing_faults;
    c->timing_failed = true;
    c->odom_valid = false;
    halt(c, FB_TIMING, now, true);
}

/** \brief           Track monotonic time independently of lease policy. */
static void observe_time(fb_controller_t* c, const fb_feedback_t* s,
                         uint64_t now) {
    bool rewind = now < c->checked_us || now < s->release;
    if (rewind)
        c->commit_valid = false;
    uint64_t elapsed = now < s->release ? 0 : now - s->release;
    if (elapsed > c->worst_us)
        c->worst_us = elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
    if (now > c->checked_us)
        c->checked_us = now;
    c->overrun |= elapsed >= FB_PERIOD_US;
    if (rewind || c->overrun)
        timing_fault(c, now);
}

bool fb_control_checkpoint(fb_controller_t* c, const fb_feedback_t* s,
                           uint64_t now) {
    observe_time(c, s, now);
    if ((c->state == FB_RUN || c->state == FB_ARMED) && now >= c->deadline) {
        c->odom_valid = false;
        halt(c, FB_EXPIRED, now, false);
        return false;
    }
    return !c->timing_failed;
}

/** \brief           Recheck cancellation and timing around each write. */
static bool guard(fb_controller_t* c, const fb_feedback_t* s,
                  const fb_actuator_t* a) {
    bool cancel = a->cancelled(a->ctx);
    if (!fb_control_checkpoint(c, s, a->clock_us(a->ctx)))
        return false;
    if (cancel)
        halt(c, FB_REVOKED, c->checked_us, false);
    return c->state == FB_RUN;
}

void fb_control_step(fb_controller_t* c, const fb_feedback_t* s,
                     const fb_mailbox_t* m, const fb_actuator_t* a) {
    double target[4], integral[4] = {0}, duty[4] = {0};
    bool already_late, committing = false;
    uint64_t commit_start = 0;
    uint64_t now = s->end;
    uint64_t dt = now >= c->previous ? now - c->previous : 0;
    if (c->cycle != UINT32_MAX)
        ++c->cycle;
    c->commit_valid = true;
    c->commit_us = 0;
    c->write_mask = 0;
    c->off_failed = c->timing_failed = c->overrun = false;
    c->odom_valid = false;
    if (m->emergency)
        halt(c, FB_ESTOP, now, true);
    observe_time(c, s, s->start);
    if (s->missed || now < s->start || now - s->start > 1000 ||
        (c->baseline && c->state != FB_FAULT &&
         (dt < 5000 || dt > 15000 || s->release <= c->prev_release ||
          s->release - c->prev_release != FB_PERIOD_US)))
        timing_fault(c, now);
    observe_time(c, s, now);
    if (c->state == FB_FAULT)
        goto off;
    if (s->valid != 15 || (c->baseline && !observe(c, s, (uint32_t)dt))) {
        if (s->valid != 15)
            c->failed_wheel = channel(15u ^ s->valid);
        halt(c, FB_BAD_SAMPLE, now, true);
        goto off;
    }
    c->odom_valid = c->baseline;
    c->baseline = true;
    memcpy(c->counts, s->count, sizeof c->counts);
    c->previous = now;
    c->prev_release = s->release;
    if (c->state == FB_IDLE && m->has_enable) {
        bool cancel = a->cancelled(a->ctx);
        if (!fb_control_checkpoint(c, s, a->clock_us(a->ctx)))
            goto off;
        if (cancel) {
            halt(c, FB_REVOKED, c->checked_us, false);
            goto off;
        }
    }
    uint64_t prior_deadline = c->deadline;
    supervise(c, m, now);
    if (c->state != FB_RUN ||
        !compute(c, (uint32_t)dt, now, target, integral, duty))
        goto off;
    if (!guard(c, s, a))
        goto off;
    /* A replacement cannot bridge an expiry during computation. */
    if (c->checked_us >= prior_deadline) {
        halt(c, FB_EXPIRED, c->checked_us, false);
        goto off;
    }
    committing = true;
    commit_start = c->checked_us;
    for (unsigned i = 0; i < 4; ++i) {
        if (!a->write(a->ctx, i, duty[i])) {
            c->failed_wheel = i + 1;
            halt(c, FB_WRITE_FAILED, now, true);
            fb_control_checkpoint(c, s, a->clock_us(a->ctx));
            goto off;
        }
        c->write_mask |= 1u << i;
        if (!guard(c, s, a))
            goto off;
        /* The previous target and duty own the entire hold, including
         * the interval between feedback and this write acknowledgement. */
        accrue(c, i, c->checked_us);
        if (c->local_control && !above_serial_threshold(duty[i]))
            c->stall_us[i] = 0;
        if (duty[i]) {
            int sign = target[i] > 0 ? 1 : -1;
            if (c->cfg.min_gain_mps > 0 && c->direction[i] &&
                sign != c->direction[i]) {
                /* During unpowered decay the speed magnitude decreases.
                 * Less than one count over the quiet interval bounds the
                 * remaining opposing speed by distance / time. */
                c->supported_mps[i] =
                    -c->cfg.g.meters_per_count[i] * 1e6 / c->quiet_us[i];
            }
            c->direction[i] = sign;
        }
    }
    memcpy(c->target, target, sizeof target);
    memcpy(c->duty, duty, sizeof duty);
    memcpy(c->integral, integral, sizeof integral);
    c->disabled = false;
    if (guard(c, s, a))
        goto measured;
off:
    already_late = c->timing_failed;
    if (!committing) {
        observe_time(c, s, a->clock_us(a->ctx));
        commit_start = c->checked_us;
    }
    fb_control_off(c, a);
    if (c->state == FB_ARMED && a->cancelled(a->ctx))
        halt(c, FB_REVOKED, c->checked_us, false);
    if (!fb_control_checkpoint(c, s, a->clock_us(a->ctx)) && !already_late) {
        fb_control_off(c, a);
        fb_control_checkpoint(c, s, a->clock_us(a->ctx));
    }
measured:
    if (c->commit_valid) {
        uint64_t duration = c->checked_us - commit_start;
        c->commit_us = duration > UINT32_MAX ? UINT32_MAX : (uint32_t)duration;
    }
}

void fb_control_off(fb_controller_t* c, const fb_actuator_t* a) {
    memset(c->launch_us, 0, sizeof c->launch_us);
    memset(c->crawl, 0, sizeof c->crawl);
    memset(c->launch_counts, 0, sizeof c->launch_counts);
    memset(c->integral, 0, sizeof c->integral);
    memset(c->duty, 0, sizeof c->duty);
    memset(c->stall_us, 0, sizeof c->stall_us);
    memset(c->reversing_us, 0, sizeof c->reversing_us);
    c->disabled = a->off(a->ctx);
    memset(c->stall_distance, 0, sizeof c->stall_distance);
    memset(c->supported_mps, 0, sizeof c->supported_mps);
    if (!c->disabled) {
        c->off_failed = true;
        if (c->off_failures != UINT32_MAX)
            ++c->off_failures;
        halt(c, FB_OFF_FAILED, c->checked_us, true);
    }
}
