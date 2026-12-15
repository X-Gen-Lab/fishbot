/**
 * \file chassis_internal.h
 * \brief Startup handoff and internal value publishers. Task context only.
 */
#ifndef FISHBOT_CHASSIS_INTERNAL_H
#define FISHBOT_CHASSIS_INTERNAL_H

#include "events.h"
#include "fishbot/chassis.h"
#include "fishbot/control.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Only before handoff. Record retained shutdown failures, if any. */
void fb_chassis_boot(fb_boot_t stage);

/** \brief Validate the Observe profile and initialize the sole controller. */
bool fb_chassis_prepare(void);

/** \brief CPU1. Own Drive after the startup notification. Never returns. */
void fb_chassis_worker(void* arg);

/** \brief CPU0 service supplies only independent sensor values. */
void fb_chassis_measurements(const fb_readings_t* values);

/** \brief Copy and age sensor status against the local monotonic clock. */
void fb_chassis_sensors(fb_readings_t* out);

/** \brief Record task watchdog or timer failures for slow reporting. */
void fb_chassis_clock_failure(int cause, int cleanup, int watchdog);

/** \brief Drive owner callback. No I/O or nested locks, cycle 0 at boot. */
void fb_chassis_off_event(uint8_t phase, uint8_t mask, int32_t error);

/** \brief Copy one off result and the cycle of the current Drive owner. */
void fb_chassis_record_off(uint32_t cycle, uint8_t phase, uint8_t mask,
                           int32_t error);

/**
 * \brief CPU1 validates the deadline again before publishing a value.
 * raw precedes mapping. sample is the controller input for that same read.
 * Both are required borrowed values, permitted to alias for identity maps.
 */
void fb_chassis_publish(fb_controller_t* c, const fb_feedback_t* sample,
                        const fb_feedback_t* raw, const fb_actuator_t* actuator,
                        uint32_t wakes, uint32_t missed, uint64_t prior,
                        fb_boot_t boot);

/**
 * \brief CPU0 diagnostics only. Copy boot totals to a private destination.
 * Absent worker or service handles give zero watermarks. Calls the SDK
 * outside the publication lock. Do not call concurrently with reporting.
 */
void fb_chassis_health(fb_diag_health_t* out, TaskHandle_t worker,
                       TaskHandle_t service);

/** \brief CPU0 diagnostics only. False if empty or destination is NULL. */
bool fb_chassis_next_event(fb_diag_event_t* out);

/** \brief CPU0 diagnostics only. No logs or SDK queries under the lock. */
void fb_chassis_report(TaskHandle_t worker);

/**
 * \brief CPU0 diagnostics only. Emit parts 0..5 in order, once per second.
 * Part zero takes one snapshot for all six lines. The last part also emits
 * the optional clock and first-fault details. Other indices are ignored.
 */
void fb_chassis_report_part(TaskHandle_t worker, unsigned part);
#ifdef __cplusplus
}
#endif
#endif
