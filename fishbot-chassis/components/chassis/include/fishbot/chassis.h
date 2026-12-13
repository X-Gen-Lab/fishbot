/**
 * \file chassis.h
 * \brief Cold boot and bounded, read-only observation of the local chassis.
 */
#ifndef FISHBOT_CHASSIS_H
#define FISHBOT_CHASSIS_H

#include "fishbot/snapshot.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \brief Run once from app_main. The worker owns all outputs after handoff.
 * \note Reentry never retries a partial startup. Failures are reported to
 *       the console and, if available, the local display. Observe only.
 */
void fb_chassis_start(void);

/**
 * \brief Copy a cycle and independently sampled sensors, without polling.
 * \param[out] out Private destination. Sensor timestamps and status apply
 *                  separately. Fault history survives a stale control cycle.
 * \return False on missing or stale control. Do not use the measurements.
 * \note Task context only. No SDK handles or borrowed pointers escape.
 */
bool fb_chassis_read(fb_snapshot_t* out);

#ifdef __cplusplus
}
#endif
#endif
