/** \file board.h
 *  \brief FishBot 4WD V2 startup and single-owner CPU0 peripherals.
 */
#ifndef FISHBOT_BOARD_H
#define FISHBOT_BOARD_H

#include "fishbot/off_event.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Drive startup only, before opening Board.
 *  \param[in] observer Boot-lifetime GPIO shutdown observer.
 *  \return False for NULL, duplicate registration or an active owner.
 */
bool fb_board_set_off_observer(fb_off_observer_t observer);

/** \brief Validate routes and drive all bridge inputs low before other I/O.
 *  \return False rejects startup. I2C and LED availability are independent.
 */
bool fb_board_open(void);

/** \brief Unwind before handoff, after Drive has released its pins.
 *  \return False retains ownership for a later cleanup attempt.
 */
bool fb_board_close(void);

/** \brief GPIO shutdown evidence since boot. Bit zero denotes M1. */
typedef struct {
    uint32_t failures;
    unsigned failed_mask;
} fb_board_off_history_t;

/** \brief Copy before handoff or from Drive. Immutable during control.
 *  \return Failed bridge-low attempts, saturated. Closing never clears them.
 */
fb_board_off_history_t fb_board_off_history(void);

/** \brief Check the installed bus. This says nothing about device presence. */
bool fb_board_i2c_ready(void);

/** \brief CPU0 service only. Probe an OLED or IMU in 1..10 ms. */
bool fb_board_probe(uint8_t address, unsigned timeout_ms);

/** \brief CPU0 service only. One synchronous transaction, no retries.
 *  \param[in] address Seven-bit OLED or IMU address.
 *  \param[in] tx Borrowed for this call, 1..32 bytes.
 *  \param[in] rx_len Up to 16 bytes, zero for a write.
 *  \param[out] rx Discard on failure. NULL for a write.
 *  \param[in] timeout_ms SDK wait in 1..10 ms.
 */
bool fb_board_transfer(uint8_t address, const uint8_t* tx, size_t tx_len,
                       uint8_t* rx, size_t rx_len, unsigned timeout_ms);

/** \brief CPU0 service only. False if the LED is absent or the write fails. */
bool fb_board_led(bool on);

/** \brief Drive startup only. Borrow M1..M4 rows (IN1, IN2, E1, E2).
 *  \return NULL on duplicate claim or if startup failed.
 */
const int (*fb_board_claim_drive(void))[4];

/** \brief Drive cleanup only, after deleting all MCPWM and PCNT handles.
 *  \return False if GPIO idle failed. The claim remains held.
 */
bool fb_board_release_drive(void);

#ifdef __cplusplus
}
#endif
#endif
