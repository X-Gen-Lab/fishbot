/**
 * \file chassis_internal.h
 * \brief Startup handoff and internal value publishers. Task context only.
 */
#ifndef FISHBOT_CHASSIS_INTERNAL_H
#define FISHBOT_CHASSIS_INTERNAL_H

#include "fishbot/chassis.h"
#include "fishbot/control.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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

/** \brief CPU1 validates the deadline again before publishing a value. */
void fb_chassis_publish(fb_controller_t* c, const fb_feedback_t* sample,
                        const fb_actuator_t* actuator, uint32_t wakes,
                        uint32_t missed, uint64_t prior, fb_boot_t boot);

/** \brief CPU0 diagnostics only. No logs or SDK queries under the lock. */
void fb_chassis_report(TaskHandle_t worker);
#endif
