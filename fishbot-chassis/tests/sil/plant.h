/**
 * \file            plant.h
 * \brief           Host-only actuator and sensor environment for the C worker.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_PLANT_H
#define FISHBOT_PLANT_H
#include "fishbot/control.h"
#include "fishbot/sensing.h"
#ifdef __cplusplus
extern "C" {
#endif

/* Largest qualified brake load and inertia sweep factor. */
#define FB_PLANT_MAX_LOAD      .65
#define FB_PLANT_MIN_TAU_SCALE .6
#define FB_PLANT_MAX_TAU_SCALE 1.6

typedef struct {
    fb_controller_t control;
    /* Truth belongs to the plant. The controller cannot revise these values. */
    fb_geometry_t geometry;
    int motor_sign[4], encoder_sign[4];
    fb_feedback_t sample;
    fb_planar_t truth, body;
    double speed[4], distance[4], gyro, range_m;
    uint64_t now;
    fb_readings_t readings;
    uint32_t random, jitter_us, cost_us, commits, off_calls;
    unsigned stalled, invalid, fail_write, cancel_after;
    bool lose_imu, lose_sonar, missed, off_failure;
    double load, slip[4], motor[4], tau[4];
    uint64_t clock_us, sample_us;
} fb_plant_t;

/**
 * \brief           Reset an isolated synthetic chassis and virtual clock.
 * \param[out]      p: Storage owned by one simulation loop.
 * \param[in]       mecanum: True selects X rollers, false skid steering.
 * \param[in]       seed: Reproducible sensor noise stream.
 */
void fb_plant_init(fb_plant_t* p, bool mecanum, uint32_t seed);

/**
 * \brief           Evolve mechanics under prior duties, then release control.
 * \param[in,out]   p: Exclusive plant. Advances now by 10000 us.
 * \param[in]       m: Borrowed mailbox, with deadlines in virtual time.
 */
void fb_plant_step(fb_plant_t* p, const fb_mailbox_t* m);

#ifdef __cplusplus
}
#endif
#endif
