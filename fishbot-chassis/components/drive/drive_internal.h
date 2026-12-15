/** \file drive_internal.h
 *  \brief Link a fixed actuator restriction, independent of calibration.
 */
#ifndef FISHBOT_DRIVE_INTERNAL_H
#define FISHBOT_DRIVE_INTERNAL_H
#include <stdbool.h>
#include <stdint.h>

bool fb_drive_accept_duty(double duty);

/** \brief Validate a nonzero run epoch and monotonic microsecond window. */
bool fb_drive_commit_valid(uint64_t arm_epoch, uint64_t deadline_us,
                           int64_t now_us);

#endif
