/**
 * \file            plant.c
 * \brief           First-order motors, traction, synthetic sensors and clock.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "plant.h"
#include "model.h"
#ifndef FB_SIL_BASELINE
#include "profile.h"
#endif
#include <math.h>
#include <string.h>

/** \brief           Reproducible virtual electronics noise only. */
static double noise(fb_plant_t* p) {
    p->random = p->random * 1664525u + 1013904223u;
    return (double)p->random / UINT32_MAX - .5;
}

/** \brief           Monotonic virtual commit clock, independent of wall time.
 */
static uint64_t clock_us(void* ctx) {
    return ((fb_plant_t*)ctx)->clock_us;
}

/** \brief           Deliver a withdrawal during a sequence of writes. */
static bool cancelled(void* ctx) {
    fb_plant_t* p = ctx;
    return p->cancel_after && p->commits >= p->cancel_after;
}

/** \brief           Model four sequential, individually fallible writes. */
static bool write_motor(void* ctx, unsigned wheel, double duty) {
    fb_plant_t* p = ctx;
    p->clock_us += p->cost_us;
    if (wheel >= 4 || ++p->commits == p->fail_write || !isfinite(duty))
        return false;
    p->motor[wheel] = fmax(-1, fmin(1, duty));
    return true;
}

/** \brief           A failed stop must leave the virtual actuator observable.
 */
static bool off(void* ctx) {
    fb_plant_t* p = ctx;
    ++p->off_calls;
    if (p->off_failure)
        return false;
    memset(p->motor, 0, sizeof p->motor);
    return true;
}

void fb_plant_init(fb_plant_t* p, bool mecanum, uint32_t seed) {
    memset(p, 0, sizeof *p);
    p->now = p->sample_us = 1000000;
    p->random = seed;
    p->cost_us = 15;
    memcpy(p->tau, s_model_tau, sizeof p->tau);
    /* No board handles or access to a physical commissioning record. */
#ifdef FB_SIL_BASELINE
    /* Frozen d92be07 inputs. Both suites use the production controller. */
    fb_calibration_t model = {
        .g = {FB_DIFFERENTIAL,
              .36,
              .216,
              .18,
              {.000103133, .000103133, .000103133, .000103133}},
        .limits = {.18, 1, .8, .8, 8},
        .motor_sign = {-1, 1, -1, 1},
        .encoder_sign = {1, -1, 1, -1},
        .kp = .6,
        .ki = 1.5,
        .max_duty = FB_BASELINE_DUTY,
        .max_feedback_mps = 1.5,
    };
#else
    fb_calibration_t model = s_board_profile;
#endif
    model.commissioned = true;
    model.channel_mask = 15;
    model.imu_axis = 3;
    model.deadband = FB_MODEL_DEADBAND;
    model.min_gain_mps = FB_MODEL_GAIN * (1 - FB_PLANT_MAX_LOAD);
    model.min_tau_s = s_model_tau[0];
    for (int i = 0; i < 4; ++i) {
        model.min_tau_s =
            fmin(model.min_tau_s, s_model_tau[i] * FB_PLANT_MIN_TAU_SCALE);
        model.max_tau_s =
            fmax(model.max_tau_s, s_model_tau[i] * FB_PLANT_MAX_TAU_SCALE);
    }
    model.gyro_bias_radps = FB_MODEL_BIAS;
    model.g.type = mecanum ? FB_MECANUM_X : FB_DIFFERENTIAL;
    p->geometry = model.g;
    memcpy(p->motor_sign, model.motor_sign, sizeof p->motor_sign);
    memcpy(p->encoder_sign, model.encoder_sign, sizeof p->encoder_sign);
    fb_control_init(&p->control, &model, 1);
}

/** \brief           Integrate a viscous response exactly over a held input. */
static double advance(double* value, double target, double tau, double dt) {
    double difference = *value - target;
    double change = difference * (1 - exp(-dt / tau));
    *value -= change;
    return target * dt + tau * change;
}

/** \brief           Apply shaft load and traction loss before solving motion.
 */
static void mechanics(fb_plant_t* p, double dt, fb_feedback_t* s) {
    const fb_geometry_t* g = &p->geometry;
    double w[4];
    for (int i = 0; i < 4; ++i) {
        double drive = p->motor_sign[i] * p->motor[i];
        double speed =
            copysign(fmax(0, fabs(drive) - FB_MODEL_DEADBAND), drive) *
            FB_MODEL_GAIN * (1 - p->load);
        if (p->stalled & (1u << i))
            speed = p->speed[i] = 0;
        double distance = advance(&p->speed[i], speed, p->tau[i], dt);
        p->distance[i] += distance;
        int64_t ticks = llround(p->distance[i] / g->meters_per_count[i]);
        s->count[i] = (uint32_t)(ticks * p->encoder_sign[i]);
        w[i] = distance * (1 - p->slip[i]) / dt;
    }

    /* Equivalent viscous contacts, 2 kg, 0.04 kg m^2, model only. */
    bool x = g->type == FB_MECANUM_X;
    double span = g->track_m + (x ? g->wheelbase_m : 0);
    double vx = (w[0] + w[1] + w[2] + w[3]) / 4;
    double vy = x ? (w[1] + w[2] - w[0] - w[3]) / 4 : 0;
    double wz = (w[1] + w[3] - w[0] - w[2]) / (2 * span);
    double dx = advance(&p->body.x, vx, 2.0 / 100, dt);
    double dy = advance(&p->body.y, vy, 2.0 / 100, dt);
    double da = advance(&p->body.yaw, wz, .04 / 2, dt);
    double angle = p->truth.yaw + da / 2;
    p->truth.x += dx * cos(angle) - dy * sin(angle);
    p->truth.y += dx * sin(angle) + dy * cos(angle);
    angle = p->truth.yaw + da;
    p->truth.yaw = atan2(sin(angle), cos(angle));
}

/** \brief           Quantize a gyro and an echo directed at a virtual wall. */
static void sensors(fb_plant_t* p, fb_feedback_t* s) {
    fb_readings_t* r = &p->readings;
    if (!p->lose_imu) {
        p->gyro = p->body.yaw + FB_MODEL_BIAS + .01 * noise(p);
        r->accel[2] = 9.80665f;
        r->gyro[2] = (float)(round(p->gyro * 10000) / 10000);
        r->imu_status = FB_SAMPLE_OK;
        s->yaw_radps = r->gyro[2];
        s->imu_us = r->imu_us = s->end;
        s->imu_seq = ++r->imu_seq;
    } else {
        r->imu_status = FB_BUS_ERROR;
    }
    if (p->lose_sonar) {
        r->sonar_status = FB_NO_ECHO;
        r->range_m = NAN;
    } else if (!r->sonar_us || s->end - r->sonar_us >= 100000) {
        double ray = cos(p->truth.yaw);
        double range = ray > .01 ? (2 - p->truth.x) / ray - FB_SONAR_OFFSET +
                                       noise(p) * .01
                                 : 0;
        uint32_t us = range > 0 && range < 5 ? (uint32_t)(range / .0001715) : 0;
        r->sonar_status = fb_echo_range(us, &r->range_m);
        r->sonar_us = s->end;
        ++r->sonar_seq;
    }
    p->range_m = r->range_m;
}

void fb_plant_step(fb_plant_t* p, const fb_mailbox_t* m) {
    p->now += FB_PERIOD_US;
    unsigned delay = (unsigned)((.5 + noise(p)) * p->jitter_us);
    fb_feedback_t s = {.release = p->now,
                       .start = p->now + delay,
                       .end = p->now + delay + 20,
                       .valid = 15u & ~p->invalid,
                       .missed = p->missed};
    if (p->clock_us > s.start) {
        s.start = p->clock_us;
        s.end = s.start + 20;
    }
    double dt = s.end > p->sample_us ? (s.end - p->sample_us) * 1e-6 : 0;
    if (dt > 0)
        mechanics(p, dt, &s);
    sensors(p, &s);
    p->sample = s;
    p->sample_us = p->clock_us = s.end;
    p->commits = 0;
    const fb_actuator_t port = {p, clock_us, cancelled, write_motor, off};
    fb_control_step(&p->control, &s, m, &port);
}
