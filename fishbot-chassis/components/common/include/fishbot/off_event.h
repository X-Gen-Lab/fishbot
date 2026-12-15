/** \file off_event.h
 *  \brief Single-owner shutdown evidence shared by Board and Drive.
 */
#ifndef FISHBOT_OFF_EVENT_H
#define FISHBOT_OFF_EVENT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Stable wire values. Retry domains are GPIO (1..3), PWM (4..8)
 *  and GPIO restoration after generator deletion (9).
 */
typedef enum {
    FB_OFF_BOARD_OPEN = 1,
    FB_OFF_BOARD_CLOSE = 2,
    FB_OFF_BOARD_RELEASE = 3,
    FB_OFF_DRIVE_OPEN = 4,
    FB_OFF_WRITE = 5,
    FB_OFF_FALLBACK = 6,
    FB_OFF_CONTROL = 7,
    FB_OFF_DRIVE_CLOSE = 8,
    FB_OFF_RESTORE = 9
} fb_off_phase_t;

/** \brief Synchronous value copy from the startup or control owner.
 *  No blocking, allocation, I/O or reentry. No physical confirmation.
 *  \param[in] phase Attempt just completed, from fb_off_phase_t.
 *  \param[in] mask Failed sockets (bit 0 = M1) for this attempt only.
 *  \param[in] error First SDK error. Both mask and error are zero only
 *  on the first successful retry in the same domain.
 */
typedef void (*fb_off_observer_t)(uint8_t phase, uint8_t mask, int32_t error);

#ifdef __cplusplus
}
#endif
#endif
