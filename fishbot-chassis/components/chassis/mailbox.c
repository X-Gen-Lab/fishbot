/**
 * \file mailbox.c
 * \brief Transfer one enable and one latest velocity by value across cores.
 */
#include "mailbox.h"
#include "freertos/FreeRTOS.h"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static fb_mailbox_t s_pending;
static uint64_t s_generation;
static uint64_t s_withdrawals;

void fb_chassis_session(uint64_t session) {
    portENTER_CRITICAL(&s_lock);
    bool revoke = session || s_pending.session || s_pending.revoke;
    if (session > s_generation)
        s_generation = session;
    else
        session = 0;
    s_pending = (fb_mailbox_t){
        .session = session, .revoke = revoke, .emergency = s_pending.emergency};
    portEXIT_CRITICAL(&s_lock);
}

/** \brief Reject replay even before the previous request was consumed. */
static void submit(fb_request_t* slot, bool* pending, const fb_request_t* r) {
    portENTER_CRITICAL(&s_lock);
    if (!r || !r->session || r->session != s_pending.session || !r->seq ||
        !r->token ||
        (*pending && (slot->token != r->token || slot->seq >= r->seq ||
                      slot->received > r->received))) {
        s_pending.revoke = true;
    } else if (!s_pending.revoke && !s_pending.emergency) {
        *slot = *r;
        *pending = true;
    }
    portEXIT_CRITICAL(&s_lock);
}

void fb_chassis_enable(const fb_request_t* request) {
    submit(&s_pending.enable, &s_pending.has_enable, request);
}

void fb_chassis_drive(const fb_request_t* request) {
    submit(&s_pending.drive, &s_pending.has_drive, request);
}

void fb_chassis_stop(bool emergency) {
    portENTER_CRITICAL(&s_lock);
    s_pending.revoke = true;
    s_pending.emergency |= emergency;
    portEXIT_CRITICAL(&s_lock);
}

void fb_mailbox_take(fb_mailbox_t* out) {
    portENTER_CRITICAL(&s_lock);
    *out = s_pending;
    if (out->revoke || out->emergency) {
        out->has_enable = out->has_drive = false;
        if (s_withdrawals != UINT64_MAX)
            ++s_withdrawals;
        if (s_withdrawals == UINT64_MAX)
            s_pending.emergency = out->emergency = true;
    }
    s_pending.has_drive = false;
    s_pending.has_enable = false;
    s_pending.revoke = false;
    portEXIT_CRITICAL(&s_lock);
}

bool fb_mailbox_cancelled(void* ctx) {
    (void)ctx;
    portENTER_CRITICAL(&s_lock);
    bool stop = s_pending.revoke || s_pending.emergency;
    portEXIT_CRITICAL(&s_lock);
    return stop;
}

uint64_t fb_mailbox_epoch(void) {
    portENTER_CRITICAL(&s_lock);
    uint64_t value = s_withdrawals;
    portEXIT_CRITICAL(&s_lock);
    return value;
}

bool fb_mailbox_current(uint64_t epoch) {
    portENTER_CRITICAL(&s_lock);
    bool valid =
        epoch == s_withdrawals && !s_pending.revoke && !s_pending.emergency;
    portEXIT_CRITICAL(&s_lock);
    return valid;
}
