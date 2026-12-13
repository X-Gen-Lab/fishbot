/**
 * \file mailbox.h
 * \brief Private command contract. No device transport or permit issuer.
 */
#ifndef FISHBOT_MAILBOX_H
#define FISHBOT_MAILBOX_H

#include "fishbot/control.h"

/** \brief Replace a session with a newer generation, or zero on loss. */
void fb_chassis_session(uint64_t session);

/** \brief Copy an enable request. Only Control can issue an arm epoch. */
void fb_chassis_enable(const fb_request_t* request);

/** \brief Copy the latest command. Conflicting updates force withdrawal. */
void fb_chassis_drive(const fb_request_t* request);

/** \brief Latch a stop until consumed. Emergency lasts until reboot. */
void fb_chassis_stop(bool emergency);

/** \brief CPU1 consumes at most one pending pair. No pointers retained. */
void fb_mailbox_take(fb_mailbox_t* out);

/** \brief Check for revocation arriving during commit. Context unused. */
bool fb_mailbox_cancelled(void* ctx);

/** \brief Stamp a snapshot with the last stop consumed by the sole worker. */
uint64_t fb_mailbox_epoch(void);

/** \brief Reject a snapshot withdrawn before or after mailbox consumption. */
bool fb_mailbox_current(uint64_t epoch);
#endif
