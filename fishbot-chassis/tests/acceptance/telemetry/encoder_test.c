/**
 * \file encoder_test.c
 * \brief FB1 size, ownership and input bounds. --vectors feeds Host checks.
 */
#include "fishbot/off_event.h"
#include "telemetry.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const fb_telemetry_identity_t s_identity = {
    .device_id = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15},
    .git = "0123456789abcdef0123456789abcdef01234567",
    .config =
        "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
    .fw = "1.1.0",
    .sdk = "v6.1.1",
    .board = "4WD V2",
    .period_us = 10000};

/* Synthetic values exercise field order and representation, not calibration. */
static const fb_snapshot_t s_samples[] = {
    {.boot = FB_READY,
     .state = FB_IDLE,
     .cycle = 198,
     .release = 1980000,
     .start = 1980050,
     .end = 1980125,
     .sample_us = 1980420,
     .previous = 1980125,
     .raw_counts = {123456789, 42, 4294967290u, 0x01020304},
     .measured = {-0.125, 0, 0.03125, 0.5},
     .commit_us = 45,
     .wakes = 1,
     .raw_valid = 15,
     .valid = 15,
     .commit_valid = true,
     .odom_valid = true,
     .off_requested = true,
     .disabled = true,
     .sensors = {.imu_us = 1979000,
                 .sonar_us = 1950000,
                 .battery_us = 1900000,
                 .imu_seq = 197,
                 .sonar_seq = 19,
                 .battery_seq = 9,
                 .accel_raw = {4096, -8192, 16384},
                 .gyro_raw = {-131, 0, 262},
                 .adc_raw = 1234,
                 .adc_mv = 2341,
                 .echo_us = 4000,
                 .accel = {2.5f, -5.0f, 10.0f},
                 .gyro = {-0.015625f, 0, 0.03125f},
                 .range_m = 0.6875f,
                 .unfiltered_v = 11.75f,
                 .voltage_v = 11.5f,
                 .raw_valid = 31,
                 .echo_reason = FB_ECHO_OK,
                 .imu_kind = FB_MPU6050}},
    {.boot = FB_READY,
     .state = FB_FAULT,
     .reason = FB_BAD_SAMPLE,
     .cycle = 598,
     .release = 5980000,
     .start = 5980050,
     .end = 5980320,
     .sample_us = 5980530,
     .previous = 5970125,
     .raw_counts = {0, UINT32_MAX, 1, 0x80000000u},
     .commit_us = 72,
     .wakes = 1,
     .raw_valid = 13,
     .commit_valid = true,
     .off_requested = true,
     .off_failed = true,
     .failed_wheel = 2,
     .write_mask = 1,
     .fault_write_mask = 3,
     .off_failed_mask = 9,
     .write_failed_mask = 2,
     .applied_ticks = {-500, 0, 0, 500},
     .sensors = {.imu_us = 5979000,
                 .sonar_us = 5950000,
                 .battery_us = 5900000,
                 .imu_seq = UINT32_MAX,
                 .sonar_seq = 59,
                 .battery_seq = 29,
                 .accel_raw = {INT16_MIN, -1, INT16_MAX},
                 .gyro_raw = {1, INT16_MAX, INT16_MIN},
                 .adc_raw = INT32_MIN,
                 .adc_mv = INT32_MAX,
                 .range_m = NAN,
                 .unfiltered_v = NAN,
                 .voltage_v = NAN,
                 .raw_valid = FB_RAW_IMU,
                 .echo_reason = FB_ECHO_TIMEOUT,
                 .imu_status = FB_STALE,
                 .sonar_status = FB_NO_ECHO,
                 .battery_status = FB_BUS_ERROR,
                 .imu_kind = FB_LSM6DS3TR_C,
                 .led_failed = true}}};

static const fb_diag_health_t s_health[] = {
    {.cycle = 298,
     .worst_us = 981,
     .observations = 298,
     .p50_us = 400,
     .p95_us = 500,
     .p99_us = 600,
     .wake_us = 101,
     .span_us = 102,
     .compute_us = 103,
     .commit_peak_us = 104,
     .copy_us = 105,
     .queue_peak = 4,
     .stack = 3001,
     .service_stack = 2002,
     .diag_stack = 1003,
     .heap_min = 140000,
     .largest = 120000},
    {.cycle = 698,
     .missed = 2,
     .worst_us = 10100,
     .observations = UINT64_C(0x100000001),
     .p50_us = 500,
     .p95_us = 1200,
     .p99_us = UINT32_MAX,
     .overrun = 3,
     .off_failures = 4,
     .driver_off_failures = 5,
     .timing_faults = 6,
     .faults = 7,
     .events_dropped = UINT32_MAX,
     .samples_dropped = 9,
     .queue_peak = 32,
     .first_cycle = 598,
     .first_wakes = 1,
     .first_release = 5980000,
     .first_start = 5980050,
     .first_end = 5980320,
     .first_prior = 5970125,
     .first_done = 5980530,
     .cause = INT32_MIN,
     .cleanup = INT32_MAX,
     .watchdog = -1,
     .first_counts = {0, UINT32_MAX, 1, 0x80000000u},
     .first_valid = 13,
     .first_reason = FB_BAD_SAMPLE,
     .first_fault = 1}};

static const fb_diag_event_t s_events[] = {{.event_seq = 1,
                                            .at_us = 3922400,
                                            .cycle = 392,
                                            .source = FB_EVENT_OFF_FAILURE,
                                            .phase = FB_OFF_CONTROL,
                                            .mask = 9,
                                            .error = -1},
                                           {.event_seq = 2,
                                            .at_us = 5980600,
                                            .cycle = 599,
                                            .source = FB_EVENT_OFF_RECOVERY,
                                            .phase = FB_OFF_CONTROL,
                                            .related_seq = 1,
                                            .related_us = 3922400}};

static fb_telemetry_header_t header(unsigned index) {
    return (fb_telemetry_header_t){UINT64_C(0x0123456789abcdef), index + 1,
                                   1000000u * (index + 1)};
}

static size_t vector(char* out, size_t size, unsigned index) {
    fb_telemetry_header_t h = header(index);
    fb_telemetry_identity_t id = s_identity;
    unsigned pass = index / 4;
    switch (index % 4) {
        case 0:
            if (pass)
                memset(id.device_id, 0, sizeof id.device_id);
            return fb_telemetry_identity(out, size, &h, &id);
        case 1:
            return fb_telemetry_sample(out, size, &h, &s_samples[pass], true);
        case 2:
            return fb_telemetry_health(out, size, &h, &s_health[pass]);
        default:
            return fb_telemetry_event(out, size, &h, &s_events[pass]);
    }
}

static void check_buffers(unsigned index, bool emit) {
    static const size_t s_lengths[] = {278, 322, 290, 162};
    size_t n = s_lengths[index % 4];
    char scratch[FB_TELEMETRY_CAPACITY + 2];
    char* out = scratch + 1;
    memset(scratch, '!', sizeof scratch);
    assert(!vector(NULL, n + 1, index));
    for (size_t size = 0; size <= n; ++size)
        assert(!vector(out, size, index));
    for (size_t i = 0; i < sizeof scratch; ++i)
        assert(scratch[i] == '!');
    assert(vector(out, n + 1, index) == n);
    assert(scratch[0] == '!' && out[n + 1] == '!');
    assert(strlen(out) == n && !strncmp(out, "@FB1 ", 5));
    assert(out[n - 1] == '\n');
    if (emit)
        assert(fwrite(out, 1, n, stdout) == n);
}

static void check_inputs(void) {
    char out[FB_TELEMETRY_CAPACITY] = {0};
    fb_telemetry_header_t h = header(0);
    fb_telemetry_identity_t id = s_identity;
    assert(!fb_telemetry_identity(out, sizeof out, NULL, &id));
    assert(!fb_telemetry_identity(out, sizeof out, &h, NULL));
    assert(!fb_telemetry_sample(out, sizeof out, &h, NULL, true));
    assert(!fb_telemetry_health(out, sizeof out, &h, NULL));
    assert(!fb_telemetry_event(out, sizeof out, &h, NULL));
    id.fw = NULL;
    assert(!fb_telemetry_identity(out, sizeof out, &h, &id));
    id.fw = "";
    assert(!fb_telemetry_identity(out, sizeof out, &h, &id));
    id.fw = "x\n";
    assert(!fb_telemetry_identity(out, sizeof out, &h, &id));
    id.fw = "1234567890123";
    assert(!fb_telemetry_identity(out, sizeof out, &h, &id));
    id.fw = "123456789012";
    h.boot_id = 0;
    assert(!fb_telemetry_identity(out, sizeof out, &h, &id));
    h.boot_id = UINT64_MAX;
    h.frame_seq = 0;
    h.tx_us = UINT64_MAX;
    assert(fb_telemetry_identity(out, sizeof out, &h, &id) == 278);
}

static void check_omissions(void) {
    char expected[FB_TELEMETRY_CAPACITY], out[FB_TELEMETRY_CAPACITY];
    fb_telemetry_header_t h = header(1);
    fb_snapshot_t copy = s_samples[0];
    assert(vector(expected, sizeof expected, 1) == 322);
    copy.session = copy.idle_token = copy.arm_epoch = UINT64_MAX;
    copy.request_id = copy.last_seq = copy.deadline = 1234567;
    memset(copy.counts, 0xa5, sizeof copy.counts);
    assert(fb_telemetry_sample(out, sizeof out, &h, &copy, true) == 322);
    assert(!strcmp(expected, out));
    assert(fb_telemetry_sample(out, sizeof out, &h, &copy, false) == 322);
    assert(strcmp(expected, out));
    copy.measured[2] = DBL_MAX;
    assert(!fb_telemetry_sample(out, sizeof out, &h, &copy, true));
    copy.measured[2] = NAN;
    assert(!fb_telemetry_sample(out, sizeof out, &h, &copy, true));
    copy = s_samples[0];
    copy.raw_valid = 0x10f;
    assert(!fb_telemetry_sample(out, sizeof out, &h, &copy, true));
}

int main(int argc, char** argv) {
    bool emit = argc == 2 && !strcmp(argv[1], "--vectors");
    if (argc != 1 && !emit)
        return 2;
    check_inputs();
    check_omissions();
    for (unsigned i = 0; i < 8; ++i)
        check_buffers(i, emit);
    return 0;
}
