/** \file permit.c
 *  \brief Independently bound Control's current output permit at the driver.
 */
#include "drive_internal.h"

bool fb_drive_commit_valid(uint64_t arm_epoch, uint64_t deadline_us,
                           int64_t now_us) {
    /* Never add a TTL to an untrusted timestamp. Equality means expired. */
    const uint64_t now = (uint64_t)now_us;
    return arm_epoch && now_us >= 0 && deadline_us > now &&
           deadline_us - now <= 250000;
}
