/**
 * \file diagnostics.h
 * \brief Startup identity and low-priority diagnostic output on CPU0.
 */
#ifndef FISHBOT_DIAGNOSTICS_H
#define FISHBOT_DIAGNOSTICS_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Startup only. A failed identity lookup leaves the ID unknown. */
void fb_chassis_identify(void);

/** \brief Immutable startup nonce, zero if identity is unavailable. */
uint64_t fb_chassis_link_id(void);

/**
 * \brief Sole consumer. Both borrowed task handles may be null.
 * \param serial_ready Whether the command receiver started successfully.
 * \note Never returns. A failed write costs a sequence number, no retry.
 */
void fb_chassis_diagnostics(TaskHandle_t worker, TaskHandle_t service,
                            bool serial_ready);

#ifdef __cplusplus
}
#endif
#endif
