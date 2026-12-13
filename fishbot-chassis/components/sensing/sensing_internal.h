/** \file sensing_internal.h
 *  \brief Static peripherals. One startup owner, then the CPU0 service task.
 */
#ifndef FISHBOT_SENSING_INTERNAL_H
#define FISHBOT_SENSING_INTERNAL_H
#include "fishbot/types.h"
bool fb_battery_open(void);
void fb_battery_poll(fb_readings_t* r, uint64_t now);
bool fb_battery_close(void);
bool fb_sonar_open(void);
bool fb_sonar_poll(fb_readings_t* r, uint64_t now);
bool fb_sonar_close(void);
#endif
