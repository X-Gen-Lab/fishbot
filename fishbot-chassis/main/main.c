/**
 * \file main.c
 * \brief Transfer ESP-IDF startup to the sole chassis owner.
 */
#include "fishbot/chassis.h"

/** \brief Boot once. All long-running work belongs to the chassis tasks. */
void app_main(void) {
    fb_chassis_start();
}
