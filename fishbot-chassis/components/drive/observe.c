/** \file observe.c
 *  \brief Final V1 device interlock, independent of runtime requests.
 */
#include "drive_internal.h"

bool fb_drive_accept_duty(double duty) {
    return duty == 0.0;
}
