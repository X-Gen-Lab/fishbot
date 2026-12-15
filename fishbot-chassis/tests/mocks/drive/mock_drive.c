/** \file mock_drive.c
 *  \brief Fault injection against the actual Board and Drive sources.
 */
#include "drive_internal.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "mock_idf.h"
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>

/* Only the SDK mock links this policy. mock_observe checks the V1 policy. */
bool fb_drive_accept_duty(double duty) {
    /* Invalid requests must be rejected before evaluating the policy. */
    assert(isfinite(duty) && fabs(duty) <= 1);
    return fb_mock.owned == 36;
}

static void inject(unsigned at, unsigned second) {
    fb_mock.calls = 0;
    fb_mock.fail_at = at;
    fb_mock.second_failure = second;
    fb_mock.force_calls = fb_mock.low_mask = 0;
}

/** \brief Start with empty history. Later fault sweeps set every bit. */
static void first_failures(void) {
    inject(1, 0);
    assert(!fb_board_open() && fb_board_close());
    fb_drive_faults_t f = fb_drive_faults();
    assert(f.off_failures == 1 && f.off_failed_mask == 1);
    assert(!f.write_failed_mask && !f.cleanup_failed);

    inject(0, 0);
    assert(fb_board_open());
    for (unsigned i = 0; i < 2; ++i) {
        assert(fb_drive_open());
        inject(1, 0);
        assert(!fb_drive_write(NULL, i, i ? -.1 : .1));
        assert(fb_mock.calls == 9 && fb_mock.force_calls == 9);
        assert(fb_mock.low_mask == 255 && !fb_mock.enabled_outputs);
        assert(fb_drive_off(NULL) && fb_drive_close());
        f = fb_drive_faults();
        assert(f.off_failures == i + 2 && f.off_failed_mask == (i ? 3u : 1u));
        assert(f.write_failed_mask == f.off_failed_mask && !f.cleanup_failed);
    }
    /* Two GPIO direction failures in one attempt. One count, both bits. */
    inject(10, 14);
    assert(!fb_board_close() && fb_board_close());
    f = fb_drive_faults();
    assert(f.off_failures == 4 && f.off_failed_mask == 15);
    inject(0, 0);
}

static void bus_and_led(void) {
    uint8_t tx[17] = {0x40}, rx[12], reg = 0x22;
    assert(fb_board_i2c_ready() && fb_board_probe(0x3c, 5));
    assert(fb_board_transfer(0x3c, tx, 17, NULL, 0, 4));
    assert(fb_board_transfer(0x6a, &reg, 1, rx, 12, 4) && rx[11] == 0x51);
    assert(fb_board_led(true) && fb_mock.led);
    inject(1, 2);
    assert(!fb_board_probe(0x3c, 5));
    assert(!fb_board_transfer(0x3c, tx, 17, NULL, 0, 4));
    inject(1, 2);
    assert(!fb_board_transfer(0x6a, &reg, 1, rx, 12, 4));
    assert(!fb_board_led(false) && fb_mock.led);
    inject(0, 0);
    assert(!fb_board_probe(0x30, 5) && !fb_board_probe(0x3c, 11));
    assert(!fb_board_transfer(0x3c, tx, 17, NULL, 0, 0));
    assert(!fb_board_transfer(0x3c, tx, 33, NULL, 0, 1));
    assert(!fb_board_transfer(0x3c, tx, 1, NULL, 3, 1));
    assert(!fb_board_transfer(0x3c, tx, 1, rx, 17, 1));
    assert(!fb_mock.calls);
}

static void board_failures(void) {
    fb_mock.invalid_gpio = 20;
    assert(!fb_board_open());
    fb_mock.invalid_gpio = 0;
    fb_mock.output_refused = 46;
    assert(!fb_board_open() && !fb_mock.calls);
    fb_mock.output_refused = 0;
    assert(fb_board_open() && !fb_board_open() && fb_mock.owned == 6);
    unsigned init = fb_mock.calls;
    assert(init == 24);
    bus_and_led();
    assert(fb_board_close() && !fb_mock.owned && !fb_mock.led);
    unsigned cleanup = fb_mock.calls;
    assert(cleanup == 23);
    for (unsigned n = 1; n <= init; ++n) {
        inject(n, 0);
        bool opened = fb_board_open();
        if (n <= 16) {
            assert(!opened && fb_mock.calls >= 15);
        } else if (n <= 22) {
            assert(opened && !fb_board_i2c_ready() && !fb_mock.owned);
            assert(fb_board_led(true));
        } else {
            assert(opened && fb_board_i2c_ready() && !fb_board_led(true));
        }
        assert(!fb_board_open());
        assert(fb_board_close() && !fb_mock.owned);
    }
    for (unsigned n = 1; n <= cleanup; ++n) {
        inject(0, 0);
        assert(fb_board_open());
        inject(n, 0);
        assert(!fb_board_close() && !fb_board_open() && !fb_board_i2c_ready());
        assert(fb_board_close() && !fb_mock.owned);
    }
    inject(21, 22);
    assert(!fb_board_open() && fb_mock.owned && !fb_board_open());
    assert(fb_board_close() && !fb_mock.owned);
    printf("Board: %u init, %u cleanup failure sites\n", init, cleanup);
}

static void check_sample(void) {
    fb_feedback_t sample = {.release = 42};
    fb_mock.counts[0] = INT_MIN;
    fb_mock.counts[1] = INT_MAX;
    fb_mock.counts[2] = -3;
    fb_mock.counts[3] = 31;
    fb_drive_sample(&sample);
    assert(sample.release == 42 && sample.end == sample.start + 1);
    assert(sample.valid == 15 && sample.count[0] == 0x80000000u &&
           sample.count[1] == 0x7fffffffu &&
           sample.count[2] == UINT32_MAX - 2 && sample.count[3] == 31);
    for (unsigned i = 0; i < 4; ++i) {
        inject(i + 1, 0);
        fb_drive_sample(&sample);
        assert(sample.valid == (15u ^ (1u << i)) && fb_mock.calls == 4);
    }
}

static void lifecycle(void) {
    inject(0, 0);
    assert(fb_drive_open() && !fb_drive_open() && !fb_board_close());
    assert(fb_mock.owned == 36 && !fb_mock.enabled_outputs);
    unsigned init = fb_mock.calls;
    check_sample();
    inject(0, 0);
    assert(fb_drive_close() && fb_mock.owned == 6);
    unsigned cleanup = fb_mock.calls;
    for (unsigned n = 1; n <= init; ++n) {
        inject(n, 0);
        assert(!fb_drive_open() && fb_mock.owned == 6);
        assert(!fb_drive_write(NULL, 0, .1));
        assert(fb_drive_open() && fb_drive_close() && fb_mock.owned == 6);
    }
    assert(!fb_drive_faults().cleanup_failed);
    for (unsigned n = 1; n <= cleanup; ++n) {
        inject(0, 0);
        assert(fb_drive_open());
        inject(n, 0);
        assert(!fb_drive_close() && !fb_drive_open());
        assert(!fb_drive_write(NULL, 0, .1) && !fb_board_close());
        assert(fb_drive_close() && fb_mock.owned == 6);
        assert(fb_drive_faults().cleanup_failed);
    }
    /* M4 probe fails. The first force-low during rollback also fails. */
    inject(init, init + 1);
    assert(!fb_drive_open() && fb_mock.owned == 36);
    assert(!fb_drive_open() && !fb_board_close());
    assert(fb_drive_close() && fb_mock.owned == 6);
    printf("Drive: %u init, %u cleanup failure sites, 30 handles\n", init,
           cleanup);
}

static void signed_pwm(void) {
    inject(0, 0);
    assert(fb_drive_open());
    for (unsigned i = 0; i < 4; ++i) {
        assert(fb_drive_write(NULL, i, .15) && fb_mock.ticks[i] == 75);
        assert(fb_drive_write(NULL, i, .2) && fb_mock.ticks[i] == 100);
        assert(fb_mock.enabled_outputs == (1u << (2 * i)));
        assert(fb_drive_write(NULL, i, 0) && !fb_mock.enabled_outputs);
        assert(fb_drive_write(NULL, i, -.5) && fb_mock.ticks[i] == 250);
        assert(fb_mock.enabled_outputs == (2u << (2 * i)));
        assert(fb_drive_faults().applied_ticks[i] == -250);
        assert(fb_drive_write(NULL, i, -1) && fb_mock.ticks[i] == 500);
        assert(fb_drive_faults().applied_ticks[i] == -500);
        assert(fb_drive_write(NULL, i, nextafter(1. / 500, 0.)) &&
               !fb_mock.enabled_outputs);
        assert(fb_drive_write(NULL, i, 1. / 500));
        assert(fb_mock.ticks[i] == 1 &&
               fb_drive_faults().applied_ticks[i] == 1);
        assert(fb_drive_write(NULL, i, nextafter(1., 0.)) &&
               fb_mock.ticks[i] == 499);
        assert(fb_drive_write(NULL, i, 1) && fb_mock.ticks[i] == 500);
        assert(fb_drive_faults().applied_ticks[i] == 500);
        int64_t before = fb_mock.now;
        assert(fb_drive_off(NULL) && fb_mock.now == before);
        assert(!fb_mock.enabled_outputs && !fb_drive_faults().applied_ticks[i]);
    }
    assert(fb_drive_write(NULL, 1, .4));
    assert(!fb_drive_write(NULL, 1, -.2) && !fb_mock.enabled_outputs);
    int64_t before_close = fb_mock.now;
    assert(fb_drive_close() && fb_mock.now - before_close == 4000);
    const double bad[] = {NAN,
                          INFINITY,
                          -INFINITY,
                          1.001,
                          -1.001,
                          nextafter(1., INFINITY),
                          nextafter(-1., -INFINITY)};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        assert(fb_drive_open() && !fb_drive_write(NULL, 0, bad[i]));
        assert(fb_drive_close());
    }
    assert(fb_drive_open() && !fb_drive_write(NULL, UINT_MAX, .1));
    assert(fb_drive_close());
    assert(fb_drive_open() && !fb_drive_write(NULL, 4, 0));
    assert(fb_drive_close());
}

static void shutdown_failure_at(int ticks) {
    for (unsigned i = 0; i < 8; ++i) {
        inject(0, 0);
        assert(fb_drive_open());
        int request = i % 2 ? -ticks : ticks;
        for (unsigned j = 0; j < 4; ++j)
            assert(fb_drive_write(NULL, j, request / 500.));
        uint32_t before = fb_drive_faults().off_failures;
        inject(i + 1, 0);
        assert(!fb_drive_off(NULL));
        assert(fb_mock.force_calls == 8 && fb_mock.low_mask == 255);
        assert(fb_mock.enabled_outputs == (1u << i));
        for (unsigned j = 0; j < 4; ++j)
            assert(fb_drive_faults().applied_ticks[j] ==
                   (j == i / 2 ? request : 0));
        assert(fb_drive_off(NULL) && !fb_mock.enabled_outputs);
        for (unsigned j = 0; j < 4; ++j)
            assert(!fb_drive_faults().applied_ticks[j]);
        assert(fb_drive_faults().off_failures == before + 1);
        assert(fb_drive_faults().off_failed_mask & (1u << (i / 2)));
        assert(!fb_drive_write(NULL, 0, .1));
        assert(fb_drive_close());
    }
}

static void partial_write(void) {
    for (unsigned i = 0; i < 4; ++i) {
        for (unsigned n = 1; n <= 3; ++n) {
            inject(0, 0);
            assert(fb_drive_open());
            for (unsigned j = 0; j < i; ++j)
                assert(fb_drive_write(NULL, j, .3));
            uint32_t failures = fb_drive_faults().off_failures;
            inject(n, 0);
            assert(!fb_drive_write(NULL, i, -.1));
            assert(fb_mock.calls == n + 8 && fb_mock.low_mask == 255);
            assert(fb_drive_faults().off_failures == failures + (n == 1));
            assert(!fb_mock.enabled_outputs && !fb_drive_write(NULL, i, .1));
            assert(fb_drive_faults().write_failed_mask & (1u << i));
            assert(fb_drive_close());
        }
    }
    inject(0, 0);
    assert(fb_drive_open() && fb_drive_write(NULL, 0, .3));
    uint32_t before = fb_drive_faults().off_failures;
    inject(2, 3);
    assert(!fb_drive_write(NULL, 1, .2));
    assert(fb_mock.enabled_outputs == 1 && fb_mock.low_mask == 255);
    assert(fb_drive_off(NULL) && !fb_mock.enabled_outputs);
    assert(fb_drive_faults().off_failures == before + 1);
    assert(fb_drive_close());

    /* A failed zero write and a different failed leg in the ensuing
     * full shutdown are two independent errors. Both must survive retry. */
    inject(0, 0);
    assert(fb_drive_open() && fb_drive_write(NULL, 0, .1));
    before = fb_drive_faults().off_failures;
    inject(1, 10);
    assert(!fb_drive_write(NULL, 0, 0));
    assert(fb_mock.force_calls == 10 && fb_mock.low_mask == 255);
    assert(fb_drive_off(NULL) && !fb_mock.enabled_outputs);
    assert(fb_drive_faults().off_failures == before + 2);
    assert(fb_drive_close());
}

int main(void) {
    assert(!fb_drive_open() && !fb_drive_off(NULL));
    first_failures();
    board_failures();
    inject(0, 0);
    assert(fb_board_open());
    lifecycle();
    signed_pwm();
    shutdown_failure_at(250);
    shutdown_failure_at(500);
    partial_write();
    assert(fb_board_close() && !fb_mock.owned);
    puts("PASS T04 and INV-06/08: PCNT, signed PWM, rollback and retry");
    return 0;
}
