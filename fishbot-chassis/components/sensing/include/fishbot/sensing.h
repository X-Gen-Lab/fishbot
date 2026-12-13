/**
 * \file            sensing.h
 * \brief           Device-independent decoding and measurement quality.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_SENSING_H
#define FISHBOT_SENSING_H
#include "fishbot/types.h"
#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief           Decode one complete raw sample into SI units.
 * \param[in]       kind: Identity confirmed by the bus owner.
 * \param[in]       frame: Borrowed bytes in device register order.
 * \param[in]       size: Exact number of bytes available.
 * \param[in,out]   out: Acceleration in m/s^2 and rotation in rad/s.
 * \return          False leaves all fields unchanged.
 */
bool fb_six_axis(fb_imu_kind_t kind, const uint8_t* frame, unsigned size,
                 fb_readings_t* out);

/**
 * \brief           Classify a high pulse and convert to metres.
 * \param[in]       width_us: Echo width in microseconds. Zero means timeout.
 * \param[out]      meters: Required storage, NaN on failure.
 * \return          Sample status. Only FB_SAMPLE_OK carries distance.
 */
uint8_t fb_echo_range(uint32_t width_us, float* meters);

/** \brief Open optional peripherals once before transfer to the service task.
 *  \return False indicates degraded service or a duplicate open.
 */
bool fb_sensors_open(void);

/** \brief CPU0 only. Poll once, then copy all readings, including errors. */
void fb_sensors_step(fb_readings_t* out);

/** \brief Startup unwind before handoff. Retry if a handle is still owned. */
bool fb_sensors_close(void);

#ifdef __cplusplus
}
#endif
#endif
