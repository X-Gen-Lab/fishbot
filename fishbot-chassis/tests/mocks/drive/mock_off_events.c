/** \file mock_off_events.c
 *  \brief Check each synchronous result before the next owner's attempt.
 */
#include "drive_internal.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "mock_idf.h"
#include <assert.h>
#include <stdio.h>

/* As in mock_drive, this Host process can exercise the opposite PWM leg. */
bool fb_drive_accept_duty(double duty) {
    return duty == 0 || duty == .1;
}

typedef struct {
    uint8_t phase, mask;
    int32_t error;
} fb_result_t;

static fb_result_t s_results[4];
static unsigned s_read, s_count, s_failures;

static void capture(uint8_t phase, uint8_t mask, int32_t error) {
    assert(s_count < sizeof s_results / sizeof s_results[0]);
    s_results[s_count++] = (fb_result_t){phase, mask, error};
}

static void expect(uint8_t phase, uint8_t mask, int32_t error) {
    assert(s_read < s_count);
    fb_result_t event = s_results[s_read++];
    assert(event.phase == phase);
    assert(event.mask == mask);
    assert(event.error == error);
    if (mask)
        ++s_failures;
}

static void checked(void) {
    assert(s_read == s_count);
    assert(fb_drive_faults().off_failures == s_failures);
    s_read = s_count = 0;
}

static void inject(unsigned first, unsigned second) {
    fb_mock.calls = 0;
    fb_mock.fail_at = first;
    fb_mock.second_failure = second;
}

static void board_events(void) {
    fb_drive_set_observer(NULL);
    fb_drive_set_observer(capture);
    fb_drive_set_observer(NULL);
    assert(!fb_board_set_off_observer(capture));
    /* M1 latch and M4 direction. A failed latch skips that direction. */
    inject(1, 15);
    assert(!fb_board_open());
    expect(FB_OFF_BOARD_OPEN, 9, FB_FIRST_ERROR);
    inject(0, 6);
    assert(!fb_board_close());
    expect(FB_OFF_BOARD_CLOSE, 2, FB_SECOND_ERROR);
    assert(fb_board_close() && fb_board_close());
    expect(FB_OFF_BOARD_CLOSE, 0, 0);
    assert(fb_board_open() && fb_board_off_history().failed_mask == 11);
    checked();
}

static void startup(unsigned init) {
    /* Two timers, 13 PCNT and five PWM setup calls, then hold M1 low.
     * Fail its immediate rollback too. Neither failure is a recovery. */
    inject(21, 22);
    assert(!fb_drive_open());
    expect(FB_OFF_DRIVE_OPEN, 1, FB_FIRST_ERROR);
    expect(FB_OFF_DRIVE_CLOSE, 1, FB_SECOND_ERROR);
    assert(fb_drive_close());
    expect(FB_OFF_DRIVE_CLOSE, 0, 0);
    checked();

    /* Last 16 calls are eight force-low, four timer and four PCNT calls. */
    inject(init - 15, init - 8);
    assert(!fb_drive_open());
    expect(FB_OFF_DRIVE_OPEN, 9, FB_FIRST_ERROR);
    expect(FB_OFF_DRIVE_CLOSE, 0, 0);
    checked();
}

static void control(void) {
    inject(0, 0);
    assert(fb_drive_open());
    inject(1, 8);
    assert(!fb_drive_off(NULL));
    expect(FB_OFF_CONTROL, 9, FB_FIRST_ERROR);
    inject(1, 2);
    assert(!fb_drive_off(NULL));
    expect(FB_OFF_CONTROL, 1, FB_FIRST_ERROR);
    assert(fb_drive_off(NULL) && fb_drive_off(NULL));
    expect(FB_OFF_CONTROL, 0, 0);
    assert(fb_drive_close());
    checked();

    /* One socket, the automatic sweep and then the controller retry. */
    assert(fb_drive_open());
    inject(1, 10);
    assert(!fb_drive_write(NULL, 1, 0));
    expect(FB_OFF_WRITE, 2, FB_FIRST_ERROR);
    expect(FB_OFF_FALLBACK, 8, FB_SECOND_ERROR);
    assert(fb_drive_off(NULL));
    expect(FB_OFF_CONTROL, 0, 0);
    assert(fb_drive_close());
    checked();

    assert(fb_drive_open());
    inject(1, 0);
    assert(!fb_drive_write(NULL, 2, .1));
    expect(FB_OFF_WRITE, 4, FB_FIRST_ERROR);
    expect(FB_OFF_FALLBACK, 0, 0);
    assert(fb_drive_off(NULL) && fb_drive_close());
    checked();
}

static void cleanup(unsigned close_calls) {
    assert(fb_drive_open());
    /* Eight force-low, four timer calls, one deletion and M4 restore. */
    inject(14, 0);
    assert(!fb_drive_close());
    expect(FB_OFF_RESTORE, 8, FB_FIRST_ERROR);
    inject(1, 0);
    assert(!fb_drive_close());
    expect(FB_OFF_DRIVE_CLOSE, 1, FB_FIRST_ERROR);
    /* Seven remaining generators succeed. M4 restore is still failing. */
    inject(0, 8);
    assert(!fb_drive_close());
    expect(FB_OFF_DRIVE_CLOSE, 0, 0);
    expect(FB_OFF_RESTORE, 8, FB_SECOND_ERROR);
    checked();
    assert(fb_drive_close());
    expect(FB_OFF_RESTORE, 0, 0);
    checked();

    assert(fb_drive_open());
    /* Final 16 calls return all eight bridge inputs to GPIO. */
    inject(close_calls - 14, close_calls);
    assert(!fb_drive_close() && !fb_board_close());
    expect(FB_OFF_BOARD_RELEASE, 9, FB_FIRST_ERROR);
    assert(fb_drive_close() && fb_board_close());
    expect(FB_OFF_BOARD_RELEASE, 0, 0);
    checked();
}

int main(void) {
    board_events();
    inject(0, 0);
    assert(fb_drive_open());
    unsigned init = fb_mock.calls;
    inject(0, 0);
    assert(fb_drive_close());
    unsigned close_calls = fb_mock.calls;
    checked();
    startup(init);
    control();
    cleanup(close_calls);
    fb_drive_faults_t faults = fb_drive_faults();
    assert(faults.cleanup_failed && faults.off_failed_mask == 15);
    assert(faults.write_failed_mask == 6 && !fb_mock.owned);
    printf("PASS %u failed attempts, grouped masks and retry domains\n",
           s_failures);
    return 0;
}
