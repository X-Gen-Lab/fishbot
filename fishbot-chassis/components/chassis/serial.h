/** \file serial.h
 *  \brief Bounded local velocity input on the console RX path.
 */
#ifndef FISHBOT_SERIAL_H
#define FISHBOT_SERIAL_H

#include <stdbool.h>
#include <stdint.h>

/**
 * \brief Install the sole UART reader on CPU0 before control handoff.
 * \param[in] boot_id Device boot nonce. Zero allows diagnostics only.
 * \return False leaves no session. Call once from the startup task.
 */
bool fb_serial_start(uint64_t boot_id);

#endif
