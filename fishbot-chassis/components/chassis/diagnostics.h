/**
 * \file diagnostics.h
 * \brief Startup identity and low-priority diagnostic output on CPU0.
 */
#ifndef FISHBOT_DIAGNOSTICS_H
#define FISHBOT_DIAGNOSTICS_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Startup only. A failed identity lookup leaves the ID unknown. */
void fb_chassis_identify(void);

/**
 * \brief Sole consumer. Both borrowed task handles may be null.
 * \note Never returns. A failed write costs a sequence number, no retry.
 */
void fb_chassis_diagnostics(TaskHandle_t worker, TaskHandle_t service);

#ifdef __cplusplus
}
#endif
#endif
