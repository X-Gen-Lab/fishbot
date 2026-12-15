/**
 * \file            runner.c
 * \brief           Replay a timestamped command and disturbance schedule.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#define _POSIX_C_SOURCE 200809L
#include "plant.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/** \brief           Measure host work separately from virtual release times. */
static uint64_t timestamp(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000 + (uint64_t)t.tv_nsec;
}

/** \brief           Run one isolated deterministic trajectory from stdin. */
int main(int argc, char** argv) {
    unsigned seed, x, count, jitter, latency;
    if (scanf("%u %u %u %u %u", &seed, &x, &count, &jitter, &latency) != 5 ||
        count > 100000 || jitter > 5000 || latency > 50)
        return 1;
    fb_plant_t p;
    fb_plant_init(&p, x != 0, seed);
    p.jitter_us = jitter;
    fb_controller_t* c = &p.control;
    if (argc != 1) {
        /* Compare the same X geometry and command with the former ceiling. */
        if (argc != 2 || strcmp(argv[1], "--limit-15") ||
            c->cfg.max_duty <= .15)
            return 1;
        fb_calibration_t limited = c->cfg;
        limited.max_duty = .15;
        fb_control_init(c, &limited, 1);
    }
    fb_request_t queue[51] = {0};
    unsigned session = 1;
    puts("us,state,reason,disabled,mask,faults,fused,imu,sonar,"
         "x,y,yaw,est_x,est_y,est_yaw,vx,vy,wz,var_yaw,"
         "t0,t1,t2,t3,w0,w1,w2,w3,d0,d1,d2,d3,u0,u1,u2,u3,"
         "range_m,gyro_radps,elapsed_us,clock_us,odom_valid,body_vx,body_vy,"
         "body_wz,session,enable,drive,seq,accepted,deadline,age,req_x,req_y,"
         "req_w,load,slip,stalled,invalid,missed,emergency,fail_write,"
         "cancel_after,off_failure,cost,off_failed,off_failures,first_mask,"
         "timing_faults,imu_seq,sonar_seq,mecanum,jitter,"
         "release_us,start_us,commit_us,valid,count0,count1,count2,count3,"
         "imu_us,sonar_us,gyro_sample,arm_epoch,idle_token,off_calls");
    for (unsigned i = 0; i < count; ++i) {
        fb_planar_t cmd;
        unsigned fault;
        if (scanf("%lf %lf %lf %u", &cmd.x, &cmd.y, &cmd.yaw, &fault) != 4)
            return 2;
        if (fault == 5)
            session = 0;
        if (fault == 12)
            session = 2;
        fb_mailbox_t m = {.session = session};
        fb_request_t request = {.session = session,
                                .token = c->arm_epoch,
                                .seq = i + 1,
                                .received = p.now,
                                .deadline = p.now + 150000,
                                .velocity = cmd};
        if (i == 12 || (fault == 13 && c->state == FB_IDLE)) {
            m.has_enable = true;
            m.enable = request;
            m.enable.velocity = (fb_planar_t){0};
            m.enable.token = c->idle_token;
        }
        queue[i % 51] = request;
        if (i >= 14 + latency && i % 4 == 2 && fault != 17) {
            m.drive = queue[(i - latency) % 51];
            m.drive.received = p.now;
            m.drive.source_age_us = latency * FB_PERIOD_US;
            m.has_drive = true;
        }
        if (fault == 6 || fault == 14) {
            m.has_drive = true;
            m.drive = request;
            if (fault == 6)
                m.drive.deadline = p.now;
            else
                m.drive.seq = c->last_seq;
        }
        p.stalled = fault == 1 ? 1 : 0;
        p.load = fault == 18 ? FB_PLANT_MAX_LOAD : fault == 2 ? .35 : 0;
        p.slip[0] = fault == 3 ? .4 : 0;
        p.lose_imu = p.lose_sonar = fault == 4 || fault == 8;
        p.missed = fault == 7;
        p.fail_write = fault == 8 || fault == 9 ? 3 : 0;
        p.off_failure = fault == 8;
        p.cancel_after = fault == 10 ? 2 : 0;
        p.invalid = fault == 11 ? 4 : 0;
        p.cost_us = fault == 15 ? 2700 : 15;
        m.emergency = fault == 16;
        uint64_t start = timestamp();
        fb_plant_step(&p, &m);
        fprintf(stderr, "%llu\n", (unsigned long long)(timestamp() - start));
        if (c->state != FB_RUN && !p.off_failure && !c->disabled)
            return 3;
        printf("%llu,%u,%u,%d,%u,%u,%d,%u,%u", (unsigned long long)p.sample_us,
               c->state, c->reason, c->disabled, c->write_mask, c->faults,
               c->odom_valid && c->estimate.imu_fused, p.readings.imu_status,
               p.readings.sonar_status);
        const fb_planar_t pairs[] = {p.truth, c->pose, c->twist};
        for (int j = 0; j < 3; ++j)
            printf(",%.10g,%.10g,%.10g", pairs[j].x, pairs[j].y, pairs[j].yaw);
        printf(",%.10g", c->estimate.pose_cov[8]);
        const double* group[] = {c->target, c->measured, c->duty, p.motor};
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k < 4; ++k) {
                double value = group[j][k];
                if (!isfinite(value) ||
                    (j >= 2 && fabs(value) > c->cfg.max_duty + 1e-10) ||
                    (j == 3 && c->disabled && value))
                    return 4;
                printf(",%.10g", value);
            }
        }
        printf(",%.8g,%.8g,%llu,%llu,%d,%.10g,%.10g,%.10g", p.range_m, p.gyro,
               (unsigned long long)(p.clock_us - p.now),
               (unsigned long long)p.clock_us, c->odom_valid, p.body.x,
               p.body.y, p.body.yaw);
        printf(",%u,%d,%d,%llu,%llu,%llu,%u,%.17g,%.17g,%.17g", session,
               m.has_enable, m.has_drive, (unsigned long long)m.drive.seq,
               (unsigned long long)c->last_seq,
               (unsigned long long)m.drive.deadline, m.drive.source_age_us,
               m.drive.velocity.x, m.drive.velocity.y, m.drive.velocity.yaw);
        printf(",%.17g,%.17g,%u,%u,%d,%d,%u,%u,%d,%u,%d,%u,%u,%u,%u,%u,%d,%u",
               p.load, p.slip[0], p.stalled, p.invalid, p.missed, m.emergency,
               p.fail_write, p.cancel_after, p.off_failure, p.cost_us,
               c->off_failed, c->off_failures, c->fault_write_mask,
               c->timing_faults, p.readings.imu_seq, p.readings.sonar_seq,
               c->cfg.g.type == FB_MECANUM_X, p.jitter_us);
        printf(",%llu,%llu,%u,%u,%u,%u,%u,%u,%llu,%llu,%.17g,%llu,%llu,%u\n",
               (unsigned long long)p.sample.release,
               (unsigned long long)p.sample.start, c->commit_us, p.sample.valid,
               p.sample.count[0], p.sample.count[1], p.sample.count[2],
               p.sample.count[3], (unsigned long long)p.sample.imu_us,
               (unsigned long long)p.readings.sonar_us, p.sample.yaw_radps,
               (unsigned long long)c->arm_epoch,
               (unsigned long long)c->idle_token, p.off_calls);
    }
    return 0;
}
