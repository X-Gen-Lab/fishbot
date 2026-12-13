/** \file mock_observe.c
 *  \brief Exercise actual V1 device interlock against all physical channels.
 */
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "mock_idf.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void) {
    const double rejected[] = {1e-24, -1e-24, .15, -.15, 1, -1, NAN, INFINITY};
    assert(fb_board_open());
    for (unsigned i = 0; i < 4; ++i) {
        for (unsigned j = 0; j < sizeof rejected / sizeof rejected[0]; ++j) {
            assert(fb_drive_open() && fb_drive_write(NULL, i, -0.0));
            fb_mock.low_mask = 0;
            assert(!fb_drive_write(NULL, i, rejected[j]));
            assert(fb_mock.low_mask == 255 && !fb_mock.release_calls);
            assert(fb_drive_faults().write_failed_mask & (1u << i));
            assert(fb_drive_off(NULL) && fb_drive_close());
        }
    }
    assert(fb_board_close() && !fb_mock.owned);
    puts("PASS INV-01/13 production V1 interlock, zero generator releases");
    return 0;
}
