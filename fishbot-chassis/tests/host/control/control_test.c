/**
 * \file            control_test.c
 * \brief           Exercise command age, output gates and feedback limits.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/control.h"
#include "fishbot/sensing.h"
#include "profile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    fb_controller_t c;
    fb_mailbox_t m;
    fb_feedback_t f;
    double requested[4];
    unsigned fail_at, writes, revoke_at, off_count;
    uint64_t time, cost, first_cost;
    bool refuse_off, first_off_fail, cancel_pending, cancel_on_off;
    uint64_t off_cost;
    unsigned calls, rewind;
} fb_rig_t;

static uint32_t s_boot_id;
static const fb_calibration_t s_standard = {
    .g = {FB_DIFFERENTIAL, .36, .216, .5, {.0001, .0001, .0001, .0001}},
    /* One-sample test limits isolate the original PI and reversal vectors. */
    .limits = {1, 10, 100, 100, 20000},
    .motor_sign = {-1, 1, -1, 1},
    .encoder_sign = {1, -1, 1, -1},
    .kp = 1,
    .ki = 3,
    .max_duty = .25,
    .max_feedback_mps = 1.5,
    .channel_mask = 15,
    .commissioned = true};

/** \brief           Read the synthetic clock. */
static uint64_t tick(void* v) {
    fb_rig_t* r = v;
    if (r->rewind)
        return r->time + (++r->calls == r->rewind ? 1 : 500);
    return r->time;
}

/** \brief           Cancel at a specific actuator boundary. */
static bool revoked(void* v) {
    fb_rig_t* r = v;
    return r->cancel_pending || (r->revoke_at && r->revoke_at == r->writes);
}

/** \brief           Charge simulated time and verify bounded duty. */
static bool write_wheel(void* v, unsigned i, double duty) {
    fb_rig_t* r = v;
    assert(i == r->writes && isfinite(duty) && fabs(duty) <= r->c.cfg.max_duty);
    r->requested[i] = duty;
    r->time += !i && r->first_cost ? r->first_cost : r->cost;
    return ++r->writes != r->fail_at;
}

/** \brief           Record the shutdown request and optional failure. */
static bool off(void* v) {
    fb_rig_t* r = v;
    ++r->off_count;
    r->cancel_pending |= r->cancel_on_off;
    r->time += r->off_cost;
    bool fail = r->first_off_fail;
    r->first_off_fail = false;
    return !r->refuse_off && !fail;
}

/** \brief           Run one cycle and verify inactive PI state. */
static void step(fb_rig_t* r) {
    fb_actuator_t a = {r, tick, revoked, write_wheel, off};
    r->writes = 0;
    r->time = r->f.end;
    fb_control_step(&r->c, &r->f, &r->m, &a);
    r->m.has_enable = r->m.has_drive = r->m.revoke = false;
    r->f.release += FB_PERIOD_US;
    r->f.start += FB_PERIOD_US;
    r->f.end += FB_PERIOD_US;
    if (r->c.state != FB_RUN) {
        for (unsigned i = 0; i < 4; ++i)
            assert(!r->c.duty[i] && !r->c.integral[i]);
        assert(!r->c.arm_epoch || r->c.state == FB_ARMED);
    }
}

/** \brief           Advance the synthetic control clock. */
static void wait_steps(fb_rig_t* r, int n) {
    while (n-- > 0)
        step(r);
}

/** \brief           Set up an isolated mailbox and sampling clock. */
static void reset_rig(fb_rig_t* r) {
    *r = (fb_rig_t){
        .m.session = 42,
        .f = {
            .valid = 15, .release = 1000000, .start = 1000100, .end = 1000200}};
}

/** \brief           Establish a fresh counter baseline and quiet interval. */
static void start_profile(fb_rig_t* r, const fb_calibration_t* g) {
    reset_rig(r);
    fb_control_init(&r->c, g, g->commissioned ? ++s_boot_id : 0);
    wait_steps(r, 12);
    assert(r->c.state == FB_IDLE && r->c.disabled);
}

/** \brief           Select the standard synthetic profile and permission. */
static void start(fb_rig_t* r, bool commissioned) {
    fb_calibration_t g = s_standard;
    g.commissioned = commissioned;
    start_profile(r, &g);
}

/** \brief           Build a request in the active session. */
static fb_request_t make(fb_rig_t* r, uint64_t key, double vx) {
    return (fb_request_t){r->m.session,
                          key,
                          r->c.last_seq + 1,
                          r->f.end,
                          r->f.end + FB_MAX_TTL_US,
                          {vx, 0, 0},
                          0};
}

/** \brief           Enable only after the zero-velocity handshake. */
static void arm_profile(fb_rig_t* r, const fb_calibration_t* g) {
    start_profile(r, g);
    r->m.enable = make(r, r->c.idle_token, 0);
    r->m.has_enable = true;
    step(r);
    assert(r->c.state == FB_ARMED && !r->c.idle_token && r->c.arm_epoch);
}

/** \brief           Arm the standard synthetic profile. */
static void arm(fb_rig_t* r) {
    arm_profile(r, &s_standard);
}

/** \brief           Stage one velocity request in the current epoch. */
static void send(fb_rig_t* r, double vx) {
    r->m.drive = make(r, r->c.arm_epoch, vx);
    r->m.has_drive = true;
}

/** \brief           The local command domain never changes calibration. */
static void start_local(fb_rig_t* r) {
    reset_rig(r);
    fb_control_init_local(&r->c, &s_board_profile, ++s_boot_id);
    assert(r->c.state == FB_BOOT && r->c.local_control);
    assert(!r->c.cfg.commissioned && !r->c.arm_epoch);
    wait_steps(r, 12);
    assert(r->c.state == FB_IDLE && r->c.disabled && !r->writes);
    assert(r->c.idle_token && (r->c.idle_token >> 32) == s_boot_id);
}

/** \brief           ARM alone must leave all four outputs off. */
static void arm_local(fb_rig_t* r) {
    start_local(r);
    r->m.enable = make(r, r->c.idle_token, 0);
    r->m.has_enable = true;
    step(r);
    assert(r->c.state == FB_ARMED && r->c.arm_epoch && !r->c.idle_token);
    assert(r->c.disabled && !r->writes && !r->c.cfg.commissioned);
}

/** \brief           Distinguish explicit local control from Observe. */
static void local_grant(void) {
    fb_rig_t r;
    reset_rig(&r);
    fb_control_init_local(&r.c, &s_board_profile, 0);
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_BAD_CONFIG);
    assert(!r.c.idle_token && !r.c.arm_epoch && r.c.disabled && !r.writes);
    fb_control_init(&r.c, &s_board_profile, ++s_boot_id);
    wait_steps(&r, 12);
    assert(!r.c.local_control && !r.c.cfg.commissioned && !r.c.idle_token);

    start_local(&r);
    r.m.drive = make(&r, r.c.idle_token, .1);
    r.m.has_drive = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.writes);
    for (unsigned n = 0; n < 5; ++n) {
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.enable.seq = n + 1;
        if (n == 0)
            r.m.enable.velocity.x = .1;
        if (n == 1)
            ++r.m.enable.session;
        if (n == 2)
            ++r.m.enable.token;
        if (n == 3)
            r.m.enable.deadline = r.f.end;
        if (n == 4)
            ++r.f.count[0];
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_IDLE && r.c.disabled && !r.writes);
    }
    wait_steps(&r, 11);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.arm_epoch && !r.writes);

    for (unsigned n = 0; n < 4; ++n) {
        arm_local(&r);
        send(&r, .1);
        if (n == 0)
            r.m.drive.seq = r.m.enable.seq;
        if (n == 1)
            ++r.m.drive.session;
        if (n == 2)
            r.m.drive.token = r.m.enable.token;
        if (n == 3) {
            /* An echo from the exact ARM boundary predates the grant. */
            r.m.drive.source_age_us = FB_PERIOD_US;
            r.m.drive.deadline -= FB_PERIOD_US;
        }
        step(&r);
        assert(r.c.state == FB_STOP && r.c.reason == FB_BAD_COMMAND);
        assert(r.c.disabled && !r.c.arm_epoch && !r.writes);
    }

    arm_local(&r);
    fb_request_t old = r.m.enable;
    send(&r, .1);
    r.m.drive.source_age_us = FB_PERIOD_US - 1;
    r.m.drive.deadline -= r.m.drive.source_age_us;
    step(&r);
    assert(r.c.state == FB_RUN && r.writes == 4 && !r.c.disabled);
    assert(!r.c.cfg.commissioned && !s_board_profile.commissioned);
    for (unsigned i = 0; i < 4; ++i)
        assert(r.requested[i] * s_board_profile.motor_sign[i] > 0);
    r.m.has_drive = true;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_BAD_COMMAND);
    assert(r.c.disabled && !r.c.arm_epoch && !r.writes);
    start_local(&r);
    r.m.enable = old;
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.arm_epoch && !r.writes);
    puts("PASS local boot, session, zero ARM, fresh drive and replay checks");
}

/** \brief           Losing a local lease must never restart a motor. */
static void local_stops(void) {
    fb_rig_t r;
    const fb_drive_reason_t reasons[] = {FB_REVOKED, FB_DISCONNECTED,
                                         FB_EXPIRED, FB_BAD_COMMAND};
    for (unsigned n = 0; n < sizeof reasons / sizeof reasons[0]; ++n) {
        arm_local(&r);
        send(&r, .1);
        r.m.drive.deadline = r.f.end + (n == 3 ? 2 : 1) * FB_PERIOD_US;
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
        if (n == 0)
            r.m.revoke = true;
        if (n == 1)
            r.m.session = 0;
        if (n == 3) {
            send(&r, .1);
            r.m.drive.deadline = r.f.end;
        }
        step(&r);
        assert(r.c.state == FB_STOP && r.c.reason == reasons[n]);
        assert(r.c.disabled && !r.c.arm_epoch && !r.writes);
        wait_steps(&r, 12);
        r.m.has_drive = true;
        step(&r);
        assert(r.c.state == FB_IDLE && r.c.disabled && !r.writes);
    }
    arm_local(&r);
    for (unsigned n = 0; n <= 320 && r.c.state != FB_FAULT; ++n) {
        send(&r, .1);
        step(&r);
    }
    assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
    assert(!r.c.arm_epoch && r.c.disabled && !r.writes);
    r.m.has_enable = r.m.has_drive = true;
    ++r.m.session;
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED && !r.writes);
    puts("PASS local revoke, disconnect, expiry, stale input and stall latch");
}

/** \brief           A local launch must still stop on silent encoders. */
static void local_launch(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n < 40; ++n) {
            send(&r, 0);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            for (unsigned i = 0; i < 4; ++i)
                assert(!r.requested[i] && !r.c.stall_us[i]);
        }
        double peak[4] = {0};
        uint64_t first = 0;
        for (unsigned n = 0; n < 330; ++n) {
            send(&r, sign * .05);
            step(&r);
            if (r.c.state == FB_FAULT)
                break;
            assert(r.c.state == FB_RUN && r.writes == 4);
            if (!first && (unsigned)(fabs(r.requested[0]) * 500) > 150)
                first = r.time;
            for (unsigned i = 0; i < 4; ++i) {
                double mag = r.requested[i] * sign * r.c.cfg.motor_sign[i];
                assert(mag > 0 && mag <= r.c.cfg.max_duty);
                if (n < 30)
                    assert(mag <= .4);
                if (n >= 20 && n < 30)
                    assert(mag < peak[i]); /* No boost beyond 200 ms. */
                if (n < 20)
                    peak[i] = fmax(peak[i], mag);
            }
        }
        for (unsigned i = 0; i < 4; ++i)
            assert(peak[i] >= .3);
        assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
        assert(first && r.time - first == 3000000 + FB_PERIOD_US);
        assert(!r.c.timing_faults);
        assert(r.c.disabled && !r.c.arm_epoch && !r.writes);
        wait_steps(&r, 12);
        assert(r.c.state == FB_FAULT && r.c.faults == 1 && !r.writes);
    }
    puts("PASS local zero, signed launch and no-feedback deadline");
}

/** \brief           End launch on three net counts, together or split. */
static void local_breakaway(void) {
    static const int s_delta[][4] = {{3, 2, 1, -1}, {0, 1, 2, 3}, {0, 0, 0, 1}};
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n < 12; ++n) {
            send(&r, sign * .05);
            step(&r);
        }
        double peak[4];
        memcpy(peak, r.requested, sizeof peak);
        int net[4] = {0};
        for (unsigned n = 0; n < sizeof s_delta / sizeof *s_delta; ++n) {
            for (unsigned i = 0; i < 4; ++i) {
                net[i] += s_delta[n][i];
                r.f.count[i] += sign * r.c.cfg.encoder_sign[i] * s_delta[n][i];
            }
            send(&r, sign * .05);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            for (unsigned i = 0; i < 4; ++i) {
                assert(sign * r.requested[i] * r.c.cfg.motor_sign[i] > 0);
                if (net[i] >= 3)
                    assert(fabs(r.requested[i]) < fabs(peak[i]));
                else
                    assert(r.requested[i] == peak[i]);
            }
        }
    }
    puts("PASS local launch handoff on signed net counts");
}

/** \brief           Progress on three wheels cannot clear a fourth's timer. */
static void local_progress(void) {
    for (unsigned lost = 0; lost < 4; ++lost) {
        fb_rig_t r;
        int sign = lost % 2 ? -1 : 1;
        arm_local(&r);
        uint64_t first = 0;
        for (unsigned n = 0; n < 450; ++n) {
            /* A delayed start, then 6 or 7 counts per 10 ms near 50 mm/s. */
            for (unsigned i = 0; i < 4; ++i)
                if (n >= 12 && (n < 120 || i != lost))
                    r.f.count[i] +=
                        sign * (6 + (int)(n % 2)) * r.c.cfg.encoder_sign[i];
            send(&r, sign * .05);
            step(&r);
            if (n >= 120 && r.c.state == FB_FAULT)
                break;
            assert(r.c.state == FB_RUN && r.writes == 4);
            if (n >= 120 && !first &&
                (unsigned)(fabs(r.requested[lost]) * 500) > 150)
                first = r.time;
            if (n >= 12 && n < 120)
                for (unsigned i = 0; i < 4; ++i)
                    assert(!r.c.stall_us[i] && sign * r.c.measured[i] > 0);
        }
        assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
        assert(r.c.failed_wheel == lost + 1 && r.c.disabled && !r.writes);
        assert(first && r.time - first == 3000000 + FB_PERIOD_US);
        assert(!r.c.timing_faults);
    }
    puts("PASS local delayed start, sustained counts and single-wheel loss");
}

/** \brief One count per seven or eight releases at nominal 1 mm/s. */
static void local_crawl(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n < 200; ++n) {
            /* 10,000 nm per release and 76,159 nm per count. */
            if (n && n * 10000 / 76159 != (n - 1) * 10000 / 76159)
                for (unsigned i = 0; i < 4; ++i)
                    r.f.count[i] += sign * r.c.cfg.encoder_sign[i];
            send(&r, sign * .001);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            for (unsigned i = 0; i < 4; ++i) {
                double mag = sign * r.c.cfg.motor_sign[i] * r.requested[i];
                assert(mag >= 0 && mag <= r.c.cfg.serial_start_duty);
                assert(!r.c.stall_us[i] && sign * r.c.measured[i] >= 0);
            }
        }
    }
    puts("PASS local bidirectional 1 mm/s quantized feedback");
}

/** \brief Separate breakaway pulses only until the net gap reaches 250 ms. */
static void local_crawl_pulses(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        const fb_calibration_t* g = &r.c.cfg;
        double relief = g->serial_friction_duty + .5 * g->serial_dither_duty;
        unsigned reduced = 0;
        for (unsigned n = 0; n <= 30; ++n) {
            double previous = fabs(r.c.duty[0]);
            send(&r, sign * .001);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            double mag = sign * g->motor_sign[0] * r.requested[0];
            assert(mag >= 0 && mag <= g->serial_start_duty);
            if (r.c.crawl[0].gap_us >= 250000)
                assert(mag == g->serial_start_duty);
            else if (previous == g->serial_start_duty) {
                assert(mag <= relief);
                if (mag == relief)
                    ++reduced;
            }
        }
        assert(reduced && r.c.crawl[0].gap_us == 300000);
    }
    puts("PASS local crawl relief and bounded return to continuous output");
}

/** \brief Dither must not keep clearing the high-duty timer on a jam. */
static void local_crawl_loss(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        uint64_t high = 0;
        for (unsigned n = 0; n < 360; ++n) {
            send(&r, sign * .001);
            step(&r);
            if (r.c.state == FB_FAULT)
                break;
            assert(r.c.state == FB_RUN && r.writes == 4);
            double mag = sign * r.c.cfg.motor_sign[0] * r.requested[0];
            assert(mag >= 0 && mag <= r.c.cfg.serial_start_duty);
            if ((unsigned)(mag * 500) <= 150)
                high = 0;
            else if (!high)
                high = r.time;
        }
        assert(high && r.time - high == 3000000 + FB_PERIOD_US);
        assert(r.c.reason == FB_STALLED && r.c.state == FB_FAULT);
        assert(!r.writes && r.c.disabled && !r.c.arm_epoch);
    }
    puts("PASS local crawl sustained high output without feedback");
}

/** \brief A returning edge is not net motion. Only the lagging wheel
 *  receives a sustained correction and a new high clears it immediately.
 */
static void local_crawl_backlash(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n <= 22; ++n) {
            if (n > 0)
                r.f.count[0] +=
                    (n % 2 ? -sign : sign) * r.c.cfg.encoder_sign[0];
            if (n && n % 8 == 0)
                for (unsigned i = 1; i < 4; ++i)
                    r.f.count[i] += sign * r.c.cfg.encoder_sign[i];
            send(&r, sign * .001);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            assert(r.c.crawl[0].gap_us == n * FB_PERIOD_US);
            assert(r.c.crawl[0].back == n % 2);
        }
        assert(fabs(r.requested[0]) == r.c.cfg.serial_start_duty);
        assert(r.c.crawl[1].gap_us == 6 * FB_PERIOD_US);
        r.f.count[0] += sign * r.c.cfg.encoder_sign[0];
        send(&r, sign * .001);
        step(&r);
        assert(!r.c.crawl[0].gap_us && !r.c.crawl[0].back);
        assert(fabs(r.requested[0]) < r.c.cfg.serial_start_duty);
        for (unsigned n = 0; n < 3; ++n) {
            int edge = n % 2 ? 1 : -1;
            r.f.count[0] += edge * sign * r.c.cfg.encoder_sign[0];
            send(&r, sign * .001);
            step(&r);
            assert(r.c.crawl[0].gap_us == (24 + n) * FB_PERIOD_US);
            assert(!r.c.crawl[0].prior_us);
        }
    }
    puts("PASS crawl net progress across backlash and counter wrap");
}

/** \brief A wheel ahead of demand need not relaunch on a one-count
 *  rollback. Exercise both dither phases, then a genuine loss of edges.
 */
static void local_crawl_recoil(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        for (unsigned gap = 18; gap <= 19; ++gap) {
            fb_rig_t r;
            arm_local(&r);
            int dir = sign * r.c.cfg.encoder_sign[0];
            for (unsigned n = 0; n <= 24; ++n) {
                if (n == 1)
                    r.f.count[1] += 5 * sign * r.c.cfg.encoder_sign[1];
                if (n == 1 || n == 2)
                    r.f.count[0] += (n == 1 ? 6 : 5) * dir;
                if (n == 3 || n == gap + 3)
                    r.f.count[0] += dir;
                if (n == gap + 2)
                    r.f.count[0] -= dir;
                send(&r, sign * .001);
                step(&r);
                assert(r.c.state == FB_RUN && r.writes == 4);
                if (n >= 2 && n <= 4)
                    assert(!r.requested[1]);
                if (n == 5)
                    assert(sign * r.requested[1] * r.c.cfg.motor_sign[1] > 0);
                if (n == 2 || n == 3 || n == gap + 3)
                    assert(!r.requested[0]);
                if (n >= 17 && n <= 19) {
                    double mag = fabs(r.requested[0]);
                    double friction = r.c.cfg.serial_friction_duty;
                    assert(sign * r.c.integral[0] < 0);
                    if (r.c.cycle & 1u)
                        assert(mag >= friction + r.c.cfg.serial_dither_duty);
                    else {
                        assert(mag >=
                               .8 * friction - r.c.cfg.serial_dither_duty);
                        assert(mag <= friction);
                    }
                }
                if (n == gap + 2 || n == gap + 3) {
                    double peak = r.c.cfg.serial_friction_duty +
                                  r.c.cfg.serial_dither_duty;
                    assert(sign * r.c.integral[0] < 0);
                    assert(r.c.crawl[0].gap_us == (n - 2) * FB_PERIOD_US);
                    assert(fabs(r.requested[0]) <= peak);
                    if (n == gap + 3)
                        assert(fabs(r.requested[0]) < .1);
                }
            }
            assert(fabs(r.requested[0]) == r.c.cfg.serial_start_duty);
        }
    }
    puts("PASS local crawl recoil, recovery and both modulation phases");
}

/** \brief Independent wheel correction, coast, reverse and re-arm. */
static void local_trim(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n < 12; ++n) {
            if (n)
                for (unsigned i = 1; i < 4; ++i)
                    r.f.count[i] += sign * r.c.cfg.encoder_sign[i];
            send(&r, sign * .005);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
        }
        double before = fabs(r.requested[0]);
        double bias = sign * r.c.integral[0];
        assert(bias > 0 && before <= r.c.cfg.serial_start_duty);
        assert(r.c.crawl[0].gap_us == 11 * FB_PERIOD_US);
        for (unsigned i = 1; i < 4; ++i) {
            assert(!r.c.crawl[i].gap_us);
            assert(before > fabs(r.requested[i]));
            assert(sign * r.c.integral[i] < 0);
        }
        r.f.count[0] += sign * r.c.cfg.encoder_sign[0];
        send(&r, sign * .005);
        step(&r);
        assert(fabs(r.requested[0]) < before && sign * r.c.integral[0] < bias);
        assert(!r.c.crawl[0].gap_us);

        /* One late edge postpones just that wheel's reverse. */
        bool reversed = false, waited = false;
        for (unsigned n = 0; n < 18; ++n) {
            if (n == 4)
                r.f.count[0] += sign * r.c.cfg.encoder_sign[0];
            send(&r, -sign * .005);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            if (r.c.reversing_us[0]) {
                assert(!r.requested[0] && !r.c.integral[0]);
                waited |= r.c.direction[1] == -sign;
            }
            if (r.c.direction[0] == -sign) {
                assert(r.c.quiet_us[0] >= 50000 && !r.c.integral[0]);
                assert(sign * r.c.cfg.motor_sign[0] * r.requested[0] < 0);
                reversed = true;
                break;
            }
        }
        assert(waited && reversed);
        send(&r, -sign * .005);
        step(&r);
        assert(sign * r.c.integral[0] < 0);
        r.m.revoke = true;
        step(&r);
        assert(r.c.state == FB_STOP && !r.writes && r.c.disabled);
        for (unsigned i = 0; i < 4; ++i)
            assert(!r.c.crawl[i].gap_us);
        wait_steps(&r, 12);
        assert(r.c.state == FB_IDLE && !r.c.arm_epoch);
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_ARMED && !r.writes);
        send(&r, sign * .005);
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
        for (unsigned i = 0; i < 4; ++i) {
            assert(!r.c.integral[i]);
            assert(sign * r.c.cfg.motor_sign[i] * r.requested[i] > 0);
        }
    }
    puts("PASS independent crawl trim, edge response, reversal and re-arm");
}

/** \brief Retuning at either dither phase must preserve the PI center. */
static void local_crawl_retune(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n < 6; ++n) {
            send(&r, sign * .005);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            if (n < 4)
                continue;
            double before[4];
            memcpy(before, r.c.integral, sizeof before);
            double kp = r.c.cfg.kp, ki = r.c.cfg.ki;
            /* This would fit the bridge limit but exceed the crawl trim. */
            assert(!fb_control_retune(&r.c, 70., ki + 1));
            assert(r.c.cfg.kp == kp && r.c.cfg.ki == ki);
            assert(!memcmp(before, r.c.integral, sizeof before));
            assert(fb_control_retune(&r.c, kp, ki + 1));
            assert(!memcmp(before, r.c.integral, sizeof before));
            assert(fb_control_retune(&r.c, kp + .2, ki));
            for (unsigned i = 0; i < 4; ++i) {
                double e = r.c.target[i] - r.c.measured[i];
                assert(fabs(r.c.integral[i] - (before[i] - .2 * e)) < 1e-12);
            }
        }
    }
    puts("PASS local crawl retune at both phases and trim headroom");
}

/** \brief A crawl reversal cannot inherit three edges or retry a launch. */
static void local_crawl_history(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm_local(&r);
        for (unsigned n = 0; n < 6; ++n) {
            if (n == 4)
                for (unsigned i = 0; i < 4; ++i)
                    r.f.count[i] += 3 * sign * r.c.cfg.encoder_sign[i];
            send(&r, sign * .05);
            step(&r);
        }
        for (unsigned i = 0; i < 4; ++i)
            assert(r.c.launch_counts[i] == 3 && r.c.direction[i] == sign);
        for (unsigned n = 0; n < 15; ++n) {
            send(&r, -sign * .005);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
        }
        for (unsigned i = 0; i < 4; ++i) {
            assert(r.c.direction[i] == -sign);
            assert(!r.c.launch_counts[i]);
        }
        /* No edges since reversal. Increasing the same signed demand
         * must not start a second breakaway ramp. */
        for (unsigned n = 0; n < 5; ++n) {
            send(&r, -sign * .05);
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            for (unsigned i = 0; i < 4; ++i) {
                assert(!r.c.launch_counts[i] && r.c.launch_us[i] >= 200000);
                assert(-sign * r.c.cfg.motor_sign[i] * r.requested[i] > .15);
            }
        }
        for (unsigned n = 0; n < 8; ++n) {
            if (!n)
                for (unsigned i = 0; i < 4; ++i)
                    r.f.count[i] -= 3 * sign * r.c.cfg.encoder_sign[i];
            send(&r, 0);
            step(&r);
        }
        for (unsigned i = 0; i < 4; ++i) {
            assert(!r.c.target[i] && !r.requested[i] && !r.c.integral[i]);
            assert(!r.c.launch_us[i] && !r.c.launch_counts[i]);
            assert(r.c.direction[i] == -sign);
        }
    }
    puts("PASS local reversal, crawl handoff and zero demand history");
}

/** \brief Reject invalid gain schedules even without the generator. */
static void local_trim_limits(void) {
    const double limits[] = {.1, 2., .15};
    for (unsigned i = 0; i < sizeof limits / sizeof *limits; ++i) {
        double maximum = limits[i];
        double values[] = {
            0., maximum, -.001, nextafter(maximum, INFINITY), INFINITY, NAN};
        for (unsigned n = 0; n < sizeof values / sizeof *values; ++n) {
            fb_calibration_t g = s_board_profile;
            if (i == 2)
                g.serial_dither_duty = values[n];
            else if (i == 1)
                g.serial_trim_per_s = values[n];
            else
                g.serial_trim_duty = values[n];
            fb_controller_t c;
            fb_control_init_local(&c, &g, ++s_boot_id);
            if (n < 2)
                assert(c.state == FB_BOOT);
            else
                assert(c.state == FB_FAULT && c.reason == FB_BAD_CONFIG);
        }
    }
    puts("PASS serial trim boundaries and non-finite rejection");
}

/** \brief Isolate the serial threshold with a one-step unity controller. */
static void local_stall_boundary(void) {
    fb_calibration_t g = s_standard;
    g.commissioned = false;
    g.ki = 0;
    g.max_duty = 151. / 500;
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        reset_rig(&r);
        fb_control_init_local(&r.c, &g, ++s_boot_id);
        wait_steps(&r, 12);
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_ARMED && !r.writes);
        for (unsigned n = 0; n < 320; ++n) {
            /* Even a request just above 30% can still write only 150 ticks. */
            send(&r, sign * (n % 2 ? .3019 : .30));
            step(&r);
            assert(r.c.state == FB_RUN && r.writes == 4);
            for (unsigned i = 0; i < 4; ++i) {
                assert((unsigned)(fabs(r.requested[i]) * 500) == 150);
                assert(!r.c.stall_us[i]);
            }
        }
        send(&r, sign * .35);
        step(&r);
        r.f.count[0] += sign * g.encoder_sign[0];
        r.f.count[1] -= sign * g.encoder_sign[1];
        send(&r, sign * .35);
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
        assert(!r.c.stall_us[0]);
        for (unsigned i = 1; i < 4; ++i)
            assert(r.c.stall_us[i] == FB_PERIOD_US);
        send(&r, sign * .30);
        step(&r);
        for (unsigned pass = 0; pass < 2; ++pass) {
            uint64_t first = r.f.end;
            for (unsigned n = 0; n <= (pass ? 300u : 299u); ++n) {
                send(&r, sign * .35);
                step(&r);
                assert(r.c.state == FB_RUN && r.writes == 4);
                for (unsigned i = 0; i < 4; ++i) {
                    assert((unsigned)(fabs(r.requested[i]) * 500) == 151);
                    assert(r.c.stall_us[i] == r.time - first);
                }
            }
            if (!pass) {
                /* Interrupt at equality, then require a whole new interval. */
                send(&r, sign * .30);
                step(&r);
                assert(r.c.state == FB_RUN && r.writes == 4);
                for (unsigned i = 0; i < 4; ++i)
                    assert((unsigned)(fabs(r.requested[i]) * 500) == 150);
            }
            assert(r.time - first == 3000000);
        }
        send(&r, sign * .35);
        step(&r);
        assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
        assert(r.c.disabled && !r.writes && !r.c.arm_epoch);
    }
    puts("PASS local 150/151 ticks, interrupted hold and strict 3 s limit");
}

/** \brief           Enforce the configured cap and normal revoke on launch. */
static void local_launch_limits(void) {
    fb_calibration_t g = s_board_profile;
    fb_rig_t r;
    g.max_duty = .15;
    reset_rig(&r);
    fb_control_init_local(&r.c, &g, ++s_boot_id);
    wait_steps(&r, 12);
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_ARMED && r.c.disabled && !r.writes);
    for (unsigned n = 0; n < 20; ++n) {
        send(&r, .05);
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
    }
    for (unsigned i = 0; i < 4; ++i)
        assert(r.requested[i] == .15 * g.motor_sign[i]);
    r.m.revoke = true;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_REVOKED);
    assert(r.c.disabled && !r.c.arm_epoch && !r.writes);
    wait_steps(&r, 12);
    assert(r.c.state == FB_IDLE && r.c.disabled && !r.writes);

    /* The same profile outside the local domain retains plain PI. */
    g.commissioned = true;
    arm_profile(&r, &g);
    for (unsigned n = 0; n < 20; ++n) {
        send(&r, .05);
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
        for (unsigned i = 0; i < 4; ++i)
            assert(fabs(r.requested[i]) < .1);
    }
    puts("PASS local launch clamp, release and separation from plain PI");
}

/** \brief           Check command age, overflow and expiry equality. */
static void windows(void) {
    fb_request_t r = {0};
    for (uint64_t age = 249999; age <= 250001; ++age) {
        bool ok = fb_command_window(&r, 100, 100 + age, 500, 0, 900);
        assert(ok == (age == 249999));
        if (ok)
            assert(r.deadline == 901);
    }
    assert(!fb_command_window(&r, 101, 100, 250, 0, 23));
    assert(!fb_command_window(&r, 100, 100, 250, 250000, 23));
    assert(!fb_command_window(&r, 100, 100, 0, 0, 23));
    assert(!fb_command_window(&r, 100, 100, 250, 0, UINT64_MAX));
    assert(fb_command_window(&r, 100, 5100, 10, 4000, 23000) &&
           r.deadline == 24000);
    assert(fb_command_window(&r, 1, 250000, 250, 0, UINT64_MAX - 1) &&
           r.deadline == UINT64_MAX);
    puts("PASS T03 source age, uncertainty, overflow and exact TTL boundary");
}

/** \brief           A producer may neither stretch a lease nor inherit one. */
static void authorization(void) {
    fb_rig_t r;
    arm(&r);
    send(&r, .1);
    r.m.drive.source_age_us = 1;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_BAD_COMMAND && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.source_age_us = 1;
    --r.m.drive.deadline;
    step(&r);
    assert(r.c.state == FB_RUN);
    r.c.cfg.commissioned = false;
    step(&r);
    assert(!r.writes && r.c.state == FB_FAULT && r.c.reason == FB_BAD_CONFIG);
    assert(!r.c.arm_epoch && r.c.disabled);
    arm(&r);
    send(&r, .1);
    step(&r);
    assert(r.c.arm_epoch && !r.c.disabled);
    fb_control_init(&r.c, &s_standard, ++s_boot_id);
    assert(!r.c.arm_epoch && !r.c.idle_token && r.c.state == FB_BOOT);
    r.m.has_drive = true;
    step(&r);
    assert(!r.writes && r.c.disabled && r.c.state == FB_IDLE);
    start(&r, true);
    r.c.generation = UINT64_MAX;
    r.m.has_enable = true;
    r.m.enable = make(&r, r.c.idle_token, 0);
    step(&r);
    assert(r.c.reason == FB_TIMING && r.c.disabled && !r.c.arm_epoch);
    assert(r.c.state == FB_FAULT && !r.writes);
    puts("PASS age plus budget, commissioning, boot reset, exhausted epoch");
}

/** \brief           Repeat the exact boot clock, session and old request pair.
 */
static void replay_boot(void) {
    fb_rig_t r;
    arm(&r);
    fb_request_t enable = r.m.enable;
    send(&r, .1);
    fb_request_t velocity = r.m.drive;
    step(&r);
    assert(r.c.state == FB_RUN && r.writes == 4);
    start(&r, true);
    assert(r.f.end == enable.received && r.m.session == enable.session);
    assert(r.c.idle_token != enable.token);
    r.m.enable = enable;
    r.m.has_enable = true;
    step(&r);
    r.m.drive = velocity;
    r.m.has_drive = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.arm_epoch && !r.writes);
    fb_control_init(&r.c, &s_standard, 0);
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_BAD_CONFIG && !r.writes);
    start(&r, true);
    r.c.generation |= UINT32_MAX;
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_TIMING && !r.writes);
    puts("PASS reboot replay, absent boot authority, per-boot exhaustion");
}

/** \brief           Check the actual grant clock and both revoke boundaries. */
static void grant_time(void) {
    fb_rig_t r;
    for (int i = 0; i < 5; ++i) {
        start(&r, true);
        r.m.enable = make(&r, r.c.idle_token, 0);
        assert(fb_command_window(&r.m.enable, 1234, 1234, 1, 0, r.f.end - 999));
        r.m.has_enable = true;
        r.rewind = i == 0 ? 10 : 0;
        r.off_cost = i == 1 ? 1 : 0;
        r.cancel_pending = i == 2;
        r.cancel_on_off = i == 3;
        step(&r);
        if (i == 4) {
            assert(r.c.state == FB_ARMED &&
                   r.c.deadline == r.m.enable.deadline);
            send(&r, .1);
            step(&r);
            assert(r.c.reason == FB_EXPIRED);
        }
        assert(!r.writes && !r.c.arm_epoch && r.c.disabled);
        if (i == 2 || i == 3)
            assert(r.c.reason == FB_REVOKED);
    }
    arm(&r);
    r.c.deadline = r.f.end + 1;
    r.rewind = 10;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_EXPIRED && !r.writes && !r.c.arm_epoch);
    puts("PASS grant expiry, cancellation at entry and off, old lease expiry");
}

/** \brief           Rejected requests cannot become valid after waiting. */
static void replay_denied(void) {
    fb_rig_t r;
    start(&r, true);
    ++r.f.count[0];
    step(&r);
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.request_id);
    wait_steps(&r, 10);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.request_id && !r.writes);
    r.m.enable = make(&r, r.c.idle_token, 0);
    ++r.m.enable.seq;
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_ARMED && r.c.request_id == 2);
    start(&r, true);
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.drive = make(&r, r.c.generation + 1, .1);
    r.m.has_enable = r.m.has_drive = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.writes);
    r.m.has_drive = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.arm_epoch && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.received = r.c.armed_since;
    r.m.drive.deadline = r.c.armed_since + FB_MAX_TTL_US;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    puts("PASS denied sequence, simultaneous preplay, grant-time equality");
}

/** \brief           Preserve every microsecond at strict boundary values. */
static void timing_limits(void) {
    fb_rig_t r;
    arm(&r);
    r.f.end = r.f.start + 1000;
    r.cost = 200;
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_RUN && r.c.commit_valid && r.c.commit_us == 800);
    ++r.f.end;
    r.off_cost = 500;
    step(&r);
    assert(r.c.reason == FB_TIMING && !r.writes && r.c.disabled);
    assert(r.c.commit_valid && r.c.commit_us == 500);
    for (unsigned d = 9999; d <= 10000; ++d) {
        arm(&r);
        r.first_cost = d - 200;
        send(&r, .1);
        step(&r);
        assert(r.c.commit_valid && r.c.commit_us == d - 200);
        if (d == 9999)
            assert(r.c.state == FB_RUN && r.writes == 4);
        else
            assert(r.c.reason == FB_TIMING && r.writes == 1 && r.c.disabled);
    }
    arm(&r);
    r.c.cycle = UINT32_MAX;
    send(&r, .1);
    r.rewind = 3;
    step(&r);
    assert(!r.c.commit_valid && r.c.cycle == UINT32_MAX);
    arm(&r);
    r.f.count[1] = UINT32_C(0x80000000);
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_BAD_SAMPLE &&
           r.c.failed_wheel == 2 && !r.writes);
    puts("PASS sample span, commit time, counter saturation, half modulus");
}

/** \brief           Test the generated profile without a synthetic grant. */
static void product_feedback(void) {
    const fb_geometry_t* g = &s_board_profile.g;
    assert(g->type == FB_MECANUM_X && g->track_m == .177 &&
           g->wheelbase_m == .216 && g->max_mps == .311);
    assert(!s_board_profile.commissioned && s_board_profile.max_duty == 1.);
    for (unsigned i = 0; i < 4; ++i) {
        assert(g->meters_per_count[i] == .000076159);
        for (int sign = -1; sign <= 1; sign += 2) {
            fb_rig_t r = {.m.session = 42,
                          .f = {.valid = 15,
                                .release = 1000000,
                                .start = 1000100,
                                .end = 1000200}};
            fb_control_init(&r.c, &s_board_profile, 0);
            assert(r.c.planner.width == 3);
            step(&r);
            /* At 10 ms, 196 counts fit the 1.5 m/s feedback envelope. */
            r.f.count[i] += 196 * sign;
            step(&r);
            double speed = sign * s_board_profile.encoder_sign[i] * 1.4927164;
            assert(fabs(r.c.measured[i] - speed) < 1e-12);
            assert(r.c.state == FB_IDLE && r.c.disabled && !r.c.idle_token &&
                   !r.writes);
            r.f.count[i] += 197 * sign;
            step(&r);
            assert(r.c.state == FB_FAULT && r.c.reason == FB_BAD_SAMPLE &&
                   r.c.failed_wheel == i + 1 && r.c.disabled && !r.writes);
        }
    }
    fb_rig_t r;
    start_profile(&r, &s_board_profile);
    assert(!r.c.idle_token);
    r.m.enable = make(&r, 1, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.arm_epoch && !r.writes);
    r.m.drive = make(&r, 2, g->max_mps);
    r.m.has_drive = true;
    step(&r);
    assert(r.c.state == FB_IDLE && r.c.disabled && !r.writes);
    puts("PASS Observe profile, no grant and signed 196/197 count boundary");
}

/** \brief           Compare reduced and full limits in the synthetic rig. */
static void duty_limits(void) {
    fb_rig_t r;
    fb_calibration_t g = s_standard;
    g.max_duty = nextafter(1., 2.);
    fb_control_init(&r.c, &g, ++s_boot_id);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_BAD_CONFIG);

    /* Seed a nonzero integral, saturate twice, then leave saturation. */
    g.kp = 2;
    for (unsigned full = 0; full <= 1; ++full) {
        const double limit = full ? 1. : .15;
        g.max_duty = limit;
        for (int sign = -1; sign <= 1; sign += 2) {
            arm_profile(&r, &g);
            for (unsigned j = 0; j < 4; ++j) {
                bool saturated = j == 1 || j == 2;
                send(&r, sign * (saturated ? .5 : .05));
                step(&r);
                assert(r.c.state == FB_RUN && r.writes == 4);
                double bias = j == 3 ? .003 : .0015;
                double magnitude = saturated ? limit : .1 + bias;
                for (unsigned i = 0; i < 4; ++i) {
                    double duty = g.motor_sign[i] * sign * magnitude;
                    assert(fabs(r.c.integral[i] - sign * bias) < 1e-12);
                    if (saturated)
                        assert(r.requested[i] == duty);
                    else
                        assert(fabs(r.requested[i] - duty) < 1e-12);
                    assert(r.c.duty[i] == r.requested[i]);
                }
            }
            unsigned before = r.off_count;
            r.revoke_at = 2;
            send(&r, sign * .5);
            step(&r);
            assert(r.writes == 2 && r.c.write_mask == 3);
            assert(r.c.state == FB_STOP && r.c.reason == FB_REVOKED);
            assert(r.c.disabled && !r.c.arm_epoch && r.off_count == before + 1);
        }
    }
    puts("PASS signed 15% and 100% limits, anti-windup, recovery and revoke");
}

/** \brief           Isolate quantization, anti-windup and commit rollback. */
static void proposal(void) {
    fb_rig_t r;
    arm(&r);
    assert(fb_control_retune(&r.c, 1, 0));
    /* One tick at 1 kHz is 2 us. Even its immediate predecessor is off. */
    double above = 1. / 500;
    double below = nextafter(above, 0.);
    assert((unsigned)(below * FB_DUTY_TICKS) == 0);
    assert((unsigned)(above * FB_DUTY_TICKS) == 1);
    for (unsigned i = 0; i < 50; ++i) {
        send(&r, below);
        step(&r);
        assert(!r.c.stall_us[0] && !r.c.stall_distance[0]);
        assert(r.c.state == FB_RUN);
    }
    send(&r, above);
    step(&r);
    step(&r);
    assert(r.c.stall_us[0] == FB_PERIOD_US && r.c.stall_distance[0] > 0);
    arm(&r);
    send(&r, .1);
    r.f.start += 5000;
    r.f.end += 5000;
    step(&r);
    assert(fabs(r.c.integral[3] - .0045) < 1e-12);
    r.f.start -= 5000;
    r.f.end -= 5000;
    step(&r);
    assert(fabs(r.c.integral[3] - .006) < 1e-12);
    r.fail_at = 4;
    step(&r);
    assert(r.c.reason == FB_WRITE_FAILED && r.c.fault_write_mask == 7);
    for (unsigned i = 0; i < 4; ++i)
        assert(!r.c.target[i] && !r.c.integral[i] && !r.c.duty[i]);
    assert(!r.c.planner.head && !r.c.planner.ramp[3]);
    puts("PASS PWM quantum, actual sample dt, rollback of fourth-write fault");
}

/** \brief           Check that a wrapped clock cannot retain permission. */
static void wrap(void) {
    fb_rig_t r;
    start(&r, true);
    r.f.release = UINT64_MAX - 4999;
    r.f.start = r.f.release + 100;
    r.f.end = r.f.start + 100;
    r.c.prev_release = r.f.release - FB_PERIOD_US;
    r.c.previous = r.f.end - FB_PERIOD_US;
    step(&r);
    assert(r.c.state == FB_IDLE);
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_TIMING && r.c.disabled);
    puts("PASS monotonic clock wrap latches a timing fault");
}

/** \brief           Reject invalid authorization and old commands. */
static void permission(void) {
    fb_rig_t r;
    start(&r, false);
    assert(!r.c.idle_token);
    r.m.enable = make(&r, 1, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE);
    start(&r, true);
    r.m.enable = make(&r, r.c.idle_token, .1);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE);
    arm(&r);
    wait_steps(&r, 25);
    assert(r.c.state == FB_STOP && r.c.reason == FB_EXPIRED);
    arm(&r);
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_RUN && r.c.duty[0] < 0 && r.c.duty[1] > 0);
    wait_steps(&r, 24);
    assert(r.c.state == FB_RUN);
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_EXPIRED);
    arm(&r);
    send(&r, .1);
    step(&r);
    r.m.has_drive = true;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && r.c.state == FB_STOP);
    arm(&r);
    send(&r, NAN);
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && r.c.state == FB_STOP);
    arm(&r);
    send(&r, .1);
    r.m.revoke = true;
    step(&r);
    assert(r.c.reason == FB_REVOKED && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.session++;
    step(&r);
    assert(r.c.state == FB_STOP);
    arm(&r);
    send(&r, .1);
    r.m.drive.token++;
    step(&r);
    assert(r.c.state == FB_STOP);
    arm(&r);
    send(&r, .1);
    r.m.drive.received++;
    step(&r);
    assert(r.c.state == FB_STOP);
    arm(&r);
    send(&r, .5);
    step(&r);
    assert(r.c.integral[0] == 0 && r.c.duty[1] == .25);
    assert(!fb_control_retune(&r.c, NAN, 2));
    assert(!fb_control_retune(&r.c, 95, 2));
    assert(fb_control_retune(&r.c, .4, 0));
    step(&r);
    assert(r.c.duty[1] == .25);
    send(&r, -.1);
    step(&r);
    assert(!r.c.duty[1]);
    for (int j = 0; j < 5; ++j) {
        r.f.count[1] -= 5;
        step(&r);
        assert(!r.c.duty[1] && !r.c.integral[1]);
    }
    wait_steps(&r, 4);
    assert(!r.c.duty[1]);
    step(&r);
    assert(r.c.duty[1] < 0);
    arm(&r);
    send(&r, .04);
    wait_steps(&r, 20);
    send(&r, .04);
    wait_steps(&r, 10);
    assert(r.c.reason == FB_STALLED && r.c.disabled);
    arm(&r);
    send(&r, .1);
    r.m.drive.received -= 15000;
    r.m.drive.deadline -= 15000;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.source_age_us = 15000;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    puts("PASS T03/T07 permission, explicit zero, ttl, duplicate, NaN, "
         "priority, PI and reversal");
}

/** \brief           Exercise sample, timing and actuator faults. */
static void failures(void) {
    fb_rig_t r;
    for (unsigned i = 1; i <= 4; ++i) {
        arm(&r);
        r.fail_at = i;
        send(&r, .1);
        step(&r);
        assert(r.c.state == FB_FAULT && r.c.reason == FB_WRITE_FAILED &&
               r.c.failed_wheel == i);
        assert(r.c.disabled && r.writes == i &&
               r.c.write_mask == (1u << (i - 1)) - 1u);
        r.m.emergency = true;
        step(&r);
        assert(r.c.reason == FB_WRITE_FAILED && !r.writes);
        arm(&r);
        r.revoke_at = i;
        send(&r, .1);
        step(&r);
        assert(r.c.disabled && r.writes == i && r.c.state == FB_STOP);
    }
    arm(&r);
    r.cost = 3000;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_TIMING && r.c.disabled);
    arm(&r);
    r.cost = 200;
    send(&r, .1);
    r.m.drive.deadline = r.f.end + 600;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_EXPIRED && r.writes == 3);
    arm(&r);
    r.refuse_off = true;
    r.m.revoke = true;
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_OFF_FAILED &&
           !r.c.disabled);
    arm(&r);
    for (unsigned mask = 0; mask < 15; ++mask) {
        arm(&r);
        r.f.valid = mask;
        step(&r);
        assert(r.c.reason == FB_BAD_SAMPLE && !r.c.odom_valid && r.c.disabled);
        unsigned failed = mask == 14   ? 1
                          : mask == 13 ? 2
                          : mask == 11 ? 3
                          : mask == 7  ? 4
                                       : 0;
        assert(r.c.failed_wheel == failed);
        r.f.valid = 15;
        step(&r);
        assert(r.c.failed_wheel == failed && r.c.reason == FB_BAD_SAMPLE);
    }
    arm(&r);
    r.f.valid = 7;
    step(&r);
    assert(r.c.reason == FB_BAD_SAMPLE && !r.c.odom_valid);
    arm(&r);
    r.f.count[1] += 10000;
    step(&r);
    assert(r.c.reason == FB_BAD_SAMPLE && r.c.pose.x == 0);
    assert(r.c.failed_wheel == 2);
    arm(&r);
    r.f.count[1] += 10000;
    r.f.count[3] += 10000;
    step(&r);
    assert(!r.c.failed_wheel && r.c.reason == FB_BAD_SAMPLE);
    arm(&r);
    r.f.missed = true;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_TIMING && !r.writes && r.c.disabled);
    arm(&r);
    r.f.start = r.f.release - 1;
    step(&r);
    assert(r.c.reason == FB_TIMING);
    arm(&r);
    r.f.end += 15000;
    step(&r);
    assert(r.c.reason == FB_TIMING);
    arm(&r);
    r.m.emergency = true;
    send(&r, .1);
    step(&r);
    assert(!r.writes && r.c.reason == FB_ESTOP);
    arm(&r);
    send(&r, .1);
    wait_steps(&r, 20);
    send(&r, .1);
    wait_steps(&r, 10);
    assert(r.c.reason == FB_STALLED && r.c.failed_wheel == 1);
    arm(&r);
    r.m.revoke = true;
    step(&r);
    for (int i = 0; i < 100; ++i) {
        r.f.count[0]++;
        step(&r);
    }
    assert(r.c.reason == FB_STOP_TIMEOUT);
    arm(&r);
    r.f.count[0]--;
    r.f.count[1]++;
    step(&r);
    assert(fabs(r.c.measured[0] + .01) < 1e-9 &&
           fabs(r.c.measured[1] + .01) < 1e-9);
    r.f.count[0]++;
    r.f.count[1]--;
    step(&r);
    assert(fabs(r.c.measured[0] - .01) < 1e-9);
    puts("PASS T04/T05 four commit failures, cancellation, stop, fault latch, "
         "rollover, missing sample");
}

/** \brief           Exercise within-cycle clock, request and stop invariants.
 */
static void monotonic(void) {
    fb_rig_t r;
    for (unsigned i = 2; i <= 6; ++i) {
        arm(&r);
        r.rewind = i;
        send(&r, .1);
        step(&r);
        assert(r.c.reason == FB_TIMING && r.c.disabled &&
               r.writes == (i > 4 ? 4 : i - 1));
    }
    arm(&r);
    for (unsigned i = 0; i < 125; ++i) {
        r.m.revoke = true;
        step(&r);
        assert(r.c.state == FB_STOP && r.c.disabled);
    }
    step(&r);
    assert(r.c.state == FB_IDLE && r.c.idle_token);
    arm(&r);
    for (unsigned i = 0; i < 600 && r.c.state != FB_FAULT; ++i) {
        send(&r, i % 25 == 24 ? -.1 : .1);
        step(&r);
    }
    assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
    arm(&r);
    for (unsigned i = 0; i < 15; ++i) {
        send(&r, .1);
        step(&r);
    }
    send(&r, .1);
    r.m.drive.received -= 100000;
    r.m.drive.deadline -= 100000;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_BAD_COMMAND);
    arm(&r);
    assert(fb_control_retune(&r.c, 1, 0));
    send(&r, .1);
    step(&r);
    assert(fb_control_retune(&r.c, 2, 0));
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 4; ++i)
            r.f.count[i] += 5 * s_standard.encoder_sign[i];
        step(&r);
        assert(fabs(r.c.duty[1]) < 1e-12);
        assert(fb_control_retune(&r.c, j < 1 ? 2 : 3, 0));
    }
    puts("PASS commit clock, held revoke, interrupted stall and receipt order");
}

/** \brief           Run sustained feedback and disconnection scenarios. */
static void endurance(void) {
    fb_rig_t r;
    arm(&r);
    for (int i = 0; i < 180000; ++i) {
        if (i % 5 == 0)
            send(&r, .1);
        for (int j = 0; j < 4; ++j)
            r.f.count[j] += 10 * s_standard.encoder_sign[j];
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
    }
    assert(fabs(r.c.pose.x - 180.) < 1e-6);
    puts("PASS T06 synthetic 180000 cycles, 720000 writes, 180 m feedback "
         "(virtual time)");
    for (int i = 0; i < 100; ++i) {
        fb_request_t old = r.m.drive;
        ++r.m.session;
        r.m.has_drive = true;
        step(&r);
        assert(r.c.state == FB_STOP && !r.writes);
        wait_steps(&r, 12);
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_ARMED);
        r.m.drive = old;
        r.m.has_drive = true;
        step(&r);
        assert(r.c.state == FB_STOP && !r.writes);
        wait_steps(&r, 12);
        r.m.enable.seq++;
        r.m.enable.received = r.f.end;
        r.m.enable.deadline = r.f.end + FB_MAX_TTL_US;
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_IDLE && !r.writes);
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.enable.seq = 3;
        r.m.has_enable = true;
        step(&r);
        send(&r, .1);
        step(&r);
        assert(r.c.state == FB_RUN);
    }
    puts("PASS T09 100 synthetic disconnects, delayed enable and replay "
         "rejected");
}

/** \brief           Verify both IMU layouts and range quality. */
static void sensors(void) {
    fb_readings_t out = {0};
    uint8_t mpu[14] = {0x40, 0, 0xc0, 0, 0, 0, 0, 0, 0, 131};
    uint8_t st[12] = {0xff, 0xff, 0, 0, 0, 0, 0, 0x40};
    assert(fb_six_axis(FB_MPU6050, mpu, 14, &out) &&
           fabs(out.accel[1] + 9.80665) < .001);
    assert(fabs(out.gyro[0] - .0174533) < .00001);
    assert(fb_six_axis(FB_LSM6DS3TR_C, st, 12, &out) && out.accel[0] > 9.79 &&
           out.gyro[0] < 0);
    assert(!fb_six_axis(FB_UNKNOWN_IMU, st, 12, &out) &&
           !fb_six_axis(FB_MPU6050, st, 12, &out));
    assert(fb_echo_range(0, &out.range_m) == FB_NO_ECHO && isnan(out.range_m));
    assert(fb_echo_range(25000, &out.range_m) == FB_OUT_OF_RANGE);
    assert(fb_echo_range(5831, &out.range_m) == FB_SAMPLE_OK &&
           fabs(out.range_m - 1) < .001);
    assert(fb_sample_status(FB_SAMPLE_OK, 100, 50099, 50000) == FB_SAMPLE_OK);
    assert(fb_sample_status(FB_SAMPLE_OK, 100, 50100, 50000) == FB_STALE);
    puts("PASS M4 sensor scale, endianness, invalid identity, missing echo and "
         "age");
}

/** \brief           Preserve shutdown history even after a successful retry. */
static void shutdown_history(void) {
    fb_rig_t r;
    arm(&r);
    r.fail_at = r.revoke_at = 3;
    r.first_off_fail = true;
    r.off_cost = 10000;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_WRITE_FAILED && r.c.failed_wheel == 3);
    assert(r.c.disabled && r.c.off_failed && r.c.off_failures == 1);
    assert(r.c.fault_write_mask == 3 && !r.c.arm_epoch);
    assert(r.c.timing_failed && r.c.timing_faults == 1 && !r.c.odom_valid);
    r.off_cost = 0;
    r.refuse_off = true;
    wait_steps(&r, 2);
    assert(r.c.off_failed && !r.c.disabled && r.c.off_failures == 3);
    r.refuse_off = false;
    step(&r);
    assert(!r.c.off_failed && r.c.disabled && r.c.off_failures == 3);
    assert(!r.c.write_mask && r.c.fault_write_mask == 3 && r.c.faults == 1);
    r.c.off_failures = UINT32_MAX;
    r.refuse_off = true;
    step(&r);
    assert(r.c.off_failures == UINT32_MAX && r.c.reason == FB_WRITE_FAILED);
    arm(&r);
    r.f.missed = r.refuse_off = true;
    step(&r);
    assert(r.c.reason == FB_TIMING && r.c.off_failures == 1 && !r.c.disabled);
    puts("PASS first cause, secondary off, late retry and saturated history");
}

/** \brief           Count only samples after zero, including 5/15 ms gaps. */
static void quiet_feedback(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm(&r);
        send(&r, sign * .1);
        step(&r);
        r.cost = 2300;
        send(&r, -sign * .1);
        step(&r);
        uint64_t zero = r.time;
        r.cost = 1;
        for (int j = 0; j < 5; ++j) {
            if (j == 1) {
                r.f.start += 5000;
                r.f.end += 5000;
            }
            if (j == 2) {
                r.f.start -= 5000;
                r.f.end -= 5000;
            }
            step(&r);
            assert(!r.c.duty[3]);
        }
        step(&r);
        assert(r.time - zero >= 50000 && r.c.quiet_us[3] == 50000);
        assert(r.c.state == FB_RUN && r.c.duty[3] * sign < 0);
        send(&r, sign * .1);
        step(&r);
        send(&r, -sign * .1);
        step(&r);
        assert(r.c.duty[3] * sign < 0);
        send(&r, sign * .1);
        step(&r);
        r.f.valid = 7;
        step(&r);
        assert(r.c.reason == FB_BAD_SAMPLE && !r.c.arm_epoch);
    }
    puts("PASS reversal after full quiet interval, jitter and feedback loss");
}

/** \brief           Include late legal samples and the shutdown callback. */
static void stall_budget(void) {
    for (unsigned jitter = 0; jitter <= 5000; jitter += 1000) {
        fb_rig_t r;
        arm(&r);
        r.cost = 1;
        r.off_cost = 3500;
        uint64_t first = r.f.end + r.cost;
        for (unsigned i = 0; i <= 30 && r.c.state != FB_FAULT; ++i) {
            if (i == 29) {
                r.f.start += jitter;
                r.f.end += jitter;
            }
            send(&r, .05);
            step(&r);
        }
        assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
        assert(r.c.disabled && !r.c.arm_epoch && !r.c.write_mask);
        assert(!r.c.timing_faults && r.time - first <= 300000);
    }
    fb_rig_t r;
    arm(&r);
    uint64_t held = 0;
    for (int pulse = 0; pulse < 40; ++pulse) {
        r.cost = 1;
        send(&r, .05);
        step(&r);
        if (r.c.state != FB_RUN)
            break;
        uint64_t committed = r.time;
        r.cost = 2449;
        send(&r, 0);
        step(&r);
        held += r.time - committed;
        assert(r.c.state == FB_RUN && !r.c.duty[3]);
        assert(r.c.stall_us[3] == held && held <= 300000);
    }
    assert(r.c.disabled && r.c.reason == FB_STALLED && !r.c.timing_faults);
    arm(&r);
    r.first_cost = 9750;
    r.cost = 1;
    held = 0;
    for (int pulse = 0; pulse < 40; ++pulse) {
        send(&r, .05);
        step(&r);
        if (r.c.state != FB_RUN)
            break;
        send(&r, 0);
        step(&r);
        held += FB_PERIOD_US;
        assert(r.c.stall_us[0] == held && held <= 300000);
        assert(r.c.stall_distance[0] >= r.c.cfg.g.meters_per_count[0]);
    }
    assert(r.c.disabled && r.c.reason == FB_STALLED && !r.c.timing_faults);
    puts("PASS observable stall budget with jitter and delayed zero writes");
}

/** \brief           Exercise command age, output gates and feedback limits. */
int main(void) {
    authorization();
    replay_boot();
    local_grant();
    local_stops();
    local_launch();
    local_breakaway();
    local_progress();
    local_crawl();
    local_crawl_pulses();
    local_crawl_loss();
    local_crawl_backlash();
    local_crawl_recoil();
    local_trim();
    local_trim_limits();
    local_crawl_retune();
    local_crawl_history();
    local_stall_boundary();
    local_launch_limits();
    grant_time();
    replay_denied();
    timing_limits();
    product_feedback();
    duty_limits();
    proposal();
    stall_budget();
    shutdown_history();
    quiet_feedback();
    wrap();
    windows();
    permission();
    failures();
    monotonic();
    endurance();
    sensors();
    return 0;
}
