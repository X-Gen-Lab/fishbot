/** \file mock_observe.c
 *  \brief Exercise the actual zero-only path and time-bound run permit.
 */
#include "drive_internal.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "mock_idf.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint64_t s_epoch = UINT64_C(1) << 32;

/** \brief Exercise the exact boundary independently of elapsed SDK calls. */
static void window(void) {
    assert(!fb_drive_commit_valid(0, 1200, 1000));
    assert(!fb_drive_commit_valid(1, 1, -1));
    assert(!fb_drive_commit_valid(1, 999, 1000));
    assert(!fb_drive_commit_valid(1, 1000, 1000));
    assert(fb_drive_commit_valid(1, 1001, 1000));
    assert(fb_drive_commit_valid(1, 251000, 1000));
    assert(!fb_drive_commit_valid(1, 251001, 1000));
    assert(!fb_drive_commit_valid(1, UINT64_MAX, INT64_MAX));
    assert(fb_drive_commit_valid(s_epoch, UINT64_C(1) << 32, UINT32_MAX));
}

/** \brief No release before or after a rejected command, until close. */
static void denied(unsigned i, double duty, uint64_t epoch, int64_t ttl) {
    unsigned before = fb_mock.release_calls;
    fb_mock.low_mask = 0;
    assert(!fb_drive_commit(i, duty, epoch, fb_mock.now + ttl));
    assert(fb_mock.low_mask == 255 && !fb_mock.enabled_outputs);
    assert(!fb_drive_commit(0, 1., ++s_epoch, fb_mock.now + 100));
    assert(fb_mock.release_calls == before);
    assert(fb_drive_off(NULL) && fb_drive_close());
}

/** \brief Zero on one connector is legal inside an otherwise active run. */
static void authorized(void) {
    assert(fb_drive_open());
    for (unsigned i = 0; i < 4; ++i) {
        assert(fb_drive_commit(i, 1., s_epoch, fb_mock.now + 250000));
        assert(fb_drive_faults().applied_ticks[i] == 500);
        assert(fb_drive_commit(i, -0., 0, 0));
        assert(!fb_drive_faults().applied_ticks[i]);
        assert(fb_drive_commit(i, -1., s_epoch, fb_mock.now + 100));
        assert(fb_drive_faults().applied_ticks[i] == -500);
    }
    assert(fb_mock.enabled_outputs == 0xaa);
    assert(fb_drive_off(NULL) && !fb_mock.enabled_outputs);
    assert(fb_drive_off(NULL));
    denied(0, .2, s_epoch, 100);
    assert(fb_drive_open());
    denied(0, .2, s_epoch - 1, 100);
    assert(fb_drive_open());
    assert(fb_drive_commit(1, .2, s_epoch, fb_mock.now + 100));
    denied(1, -.2, s_epoch, 100);
    assert(fb_drive_open());
    assert(fb_drive_commit(2, .2, s_epoch, fb_mock.now + 100));
    denied(3, .2, s_epoch + 1, 100);
}

static void invalid(void) {
    const double bad[] = {NAN, INFINITY, -INFINITY, nextafter(1., INFINITY),
                          nextafter(-1., -INFINITY)};
    for (unsigned j = 0; j < sizeof bad / sizeof bad[0]; ++j) {
        assert(fb_drive_open());
        denied(2, bad[j], s_epoch, 100);
    }
    assert(fb_drive_open());
    denied(4, 1., s_epoch, 100);
    assert(fb_drive_open());
    denied(0, .1, 0, 100);
    for (int t = -1; t <= 1; ++t) {
        /* The mock clock advances by one microsecond at every read. */
        assert(fb_drive_open());
        denied(1, -.25, s_epoch, t);
    }
    assert(fb_drive_open());
    denied(2, .1, s_epoch, 250001);
    assert(fb_drive_open());
    unsigned before = fb_mock.release_calls;
    assert(!fb_drive_commit(3, 1., ++s_epoch, fb_mock.now + 2));
    assert(fb_mock.release_calls == before + 1 && !fb_mock.enabled_outputs);
    assert(fb_drive_close());
}

/** \brief Fail the second write and its fallback, then verify sticky state. */
static void failures(void) {
    for (unsigned n = 1; n <= 3; ++n) {
        assert(fb_drive_open());
        assert(fb_drive_commit(0, 1., ++s_epoch, fb_mock.now + 100));
        uint32_t before = fb_drive_faults().off_failures;
        fb_mock.calls = fb_mock.low_mask = 0;
        fb_mock.fail_at = n;
        fb_mock.second_failure = n + 1;
        assert(!fb_drive_commit(1, -1., s_epoch, fb_mock.now + 100));
        fb_drive_faults_t f = fb_drive_faults();
        assert(fb_mock.low_mask == 255 && fb_mock.enabled_outputs == 1);
        assert(f.applied_ticks[0] == 500 && (f.off_failed_mask & 1));
        assert(f.off_failures == before + 1 + (n == 1));
        assert(fb_drive_off(NULL) && !fb_mock.enabled_outputs);
        assert(fb_drive_close());
        assert(fb_drive_faults().off_failures == f.off_failures);
    }
}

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
    puts("PASS unpermitted writes, zero generator releases");
    window();
    authorized();
    invalid();
    failures();
    assert(fb_board_close() && !fb_mock.owned);
    puts("PASS run epochs, TTL, per-wheel stop and fallback failures");
    return 0;
}
