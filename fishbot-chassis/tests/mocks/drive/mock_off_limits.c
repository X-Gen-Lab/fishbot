/** \file mock_off_limits.c
 *  \brief Check PWM, GPIO and combined counts at the saturation boundary.
 */
#include "drive.c"
#include "mock_idf.h"
#include <assert.h>
#include <stdio.h>

static unsigned s_events;

static void capture(uint8_t phase, uint8_t mask, int32_t error) {
    assert(phase == (s_events < 3 ? FB_OFF_CONTROL : FB_OFF_BOARD_CLOSE));
    unsigned row = s_events % 3;
    assert(mask == (row < 2 ? 1u << row : 0));
    assert(error == (mask ? FB_FIRST_ERROR : ESP_OK));
    ++s_events;
}

int main(void) {
    fb_drive_set_observer(capture);
    assert(fb_board_open() && fb_drive_open());
    s_faults.off_failures = UINT32_MAX - 1;
    for (unsigned i = 0; i < 2; ++i) {
        fb_mock.calls = 0;
        fb_mock.fail_at = 1 + 2 * i;
        assert(!fb_drive_off(NULL));
        assert(fb_drive_faults().off_failures == UINT32_MAX);
    }
    assert(fb_drive_off(NULL) && fb_drive_close());
    assert(fb_drive_faults().off_failed_mask == 3 && s_events == 3);
    s_faults.off_failures = 2;
    fb_mock_board_limits();
    assert(s_events == 6 && !fb_mock.owned);
    puts("PASS shutdown events and masks survive saturated histories");
    return 0;
}
