/** \file drive_internal.h
 *  \brief Link a fixed actuator restriction, independent of calibration.
 */
#ifndef FISHBOT_DRIVE_INTERNAL_H
#define FISHBOT_DRIVE_INTERNAL_H
#include <stdbool.h>

bool fb_drive_accept_duty(double duty);

#endif
