/** \file board_limits.c
 *  \brief Seed the actual GPIO counter without a device-side test hook.
 */
#include "board.c"
#include "fishbot/drive.h"
#include "mock_idf.h"
#include <assert.h>

void fb_mock_board_limits(void) {
    /* Two PWM failures are retained. Adding GPIO history must saturate. */
    s_off.failures = UINT32_MAX - 1;
    assert(fb_drive_faults().off_failures == UINT32_MAX);
    for (unsigned i = 0; i < 2; ++i) {
        fb_mock.calls = 0;
        fb_mock.fail_at = 2 + 4 * i;
        assert(!fb_board_close());
        assert(fb_board_off_history().failures == UINT32_MAX);
        assert(fb_drive_faults().off_failures == UINT32_MAX);
    }
    assert(fb_board_close());
    assert(fb_board_off_history().failed_mask == 3);
}
