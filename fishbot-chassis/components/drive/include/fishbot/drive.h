/** \file drive.h
 *  \brief Single owner of four physical motor connectors. No wheel remapping.
 */
#ifndef FISHBOT_DRIVE_H
#define FISHBOT_DRIVE_H

#include "fishbot/off_event.h"
#include "fishbot/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Boot-lifetime evidence. Bit zero denotes M1.
 *  off_failures counts failed GPIO and PWM shutdown attempts, including
 *  an opposite-leg force-low. One full shutdown counts at most once.
 *  applied_ticks is the last signed compare request acknowledged by the SDK,
 *  zero on successful force-low. Failed shutdown leaves the old value and
 *  latches a bit. None of these fields proves the physical bridge state.
 */
typedef struct {
    uint32_t off_failures;
    unsigned off_failed_mask;
    unsigned write_failed_mask;
    int16_t applied_ticks[FB_WHEEL_COUNT];
    bool cleanup_failed; /* sticky even if a later close succeeds */
} fb_drive_faults_t;

/** \brief Install one observer for Board and Drive before Board opens.
 *  \param[in] observer Startup owner supplies a boot-lifetime callback.
 *  NULL, late and repeated registrations are ignored. Without an observer
 *  all shutdown attempts still update the cumulative failure history.
 */
void fb_drive_set_observer(fb_off_observer_t observer);

/** \brief Claim after Board opens and probe PCNT under force-low.
 *  \return False rejects handoff. Call close to retry pending cleanup.
 */
bool fb_drive_open(void);

/** \brief Startup owner only, before handoff. A failed release retains the
 *  remaining handles and prevents reopening. A later close may retry.
 */
bool fb_drive_close(void);

/** \brief Copy counts mod 2^32 in M1..M4 order. Invalid bits mean no sample.
 *  \param[in,out] sample Caller-owned. start/end are monotonic microseconds.
 */
void fb_drive_sample(fb_feedback_t* sample);

/** \brief Unpermitted path. The device accepts zero duty only.
 *  \param[in] ctx Unused, may be NULL.
 *  \param[in] socket Zero-based physical connector.
 *  \param[in] duty Requested fraction. Nonzero latches a write fault.
 *  \return False aborts the transaction and attempts shutdown on all outputs.
 */
bool fb_drive_write(void* ctx, unsigned socket, double duty);

/** \brief Commit one output under Control's current run permit.
 *  Only the sole control worker may call after checking RUN and revocation.
 *  Arguments are copied by value. Zero duty never requires a permit.
 *  \param[in] socket Zero-based physical connector.
 *  \param[in] duty Signed finite fraction in [-1,1].
 *  \param[in] arm_epoch Active nonzero epoch. Global off retires it.
 *  \param[in] deadline_us Exclusive monotonic deadline, at most 250 ms ahead.
 *  \return False latches the error and attempts shutdown of all outputs.
 */
bool fb_drive_commit(unsigned socket, double duty, uint64_t arm_epoch,
                     uint64_t deadline_us);

/** \brief Force all eight outputs low without stopping at the first error.
 *  \return True only for a live driver and successful SDK calls.
 */
bool fb_drive_off(void* ctx);

/** \brief Value copy, only from the startup or control owner. */
fb_drive_faults_t fb_drive_faults(void);

#ifdef __cplusplus
}
#endif
#endif
