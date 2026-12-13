/**
 * \file            mapping.h
 * \brief           Map logical wheels to zero-based board sockets.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_MAPPING_H
#define FISHBOT_MAPPING_H

#include "fishbot/control.h"

/** \brief           Logical index order is FL, FR, RL, RR after signoff. */
typedef struct {
    uint8_t socket_of_wheel[4];
    bool verified;
} fb_wheel_map_t;

/**
 * \brief           Validate the complete permutation and reorder calibration.
 * \param[in]       map: Immutable installation record for this boot.
 * \param[in]       physical: Socket-indexed calibration.
 * \param[out]      logical: Distinct destination in logical order.
 * \return          True on success. Failure leaves the destination untouched.
 * \note            Startup context only. No allocation or retained pointers.
 *                  Uncommissioned observations always use M1 to M4 order.
 */
bool fb_map_calibration(const fb_wheel_map_t* map,
                        const fb_calibration_t* physical,
                        fb_calibration_t* logical);

/**
 * \brief           Resolve one output into its physical connector.
 * \param[in]       map: Mapping admitted at startup and held immutable.
 * \param[in]       wheel: Logical index from 0 through 3.
 * \return          Zero-based socket or 4 for an invalid index.
 */
unsigned fb_map_socket(const fb_wheel_map_t* map, unsigned wheel);

/**
 * \brief           Reorder raw counts and their validity bits together.
 * \param[in]       map: Mapping admitted at startup and held immutable.
 * \param[in,out]   sample: Exclusive sample. Signs remain controller-owned.
 * \note            Synchronous and bounded, called by the control task only.
 */
void fb_map_feedback(const fb_wheel_map_t* map, fb_feedback_t* sample);

#endif
