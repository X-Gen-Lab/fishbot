/**
 * \file diagnostics_test.c
 * \brief Exercise structured diagnostics through the actual UART write path.
 */
#include "diagnostics_test.h"
#include "chassis_internal.h"
#include "fishbot/off_event.h"
#include "mock_sdk.h"
#include <string.h>

static const char* s_case;
static bool s_frames;
static unsigned s_random, s_seq, s_kind[5], s_text;
static uint32_t s_start, s_last_sample, s_largest_gap;

void fb_test_output(const char* scenario, bool frames) {
    s_case = scenario;
    s_frames = frames;
}

static bool scenario(const char* name) {
    return strcmp(s_case, name) == 0;
}

static const uint8_t s_mac[] = {2, 0, 0, 0, 0, 1};

esp_err_t esp_efuse_mac_get_default(uint8_t* mac) {
    fb_test_unlocked();
    memcpy(mac, s_mac, sizeof s_mac);
    return scenario("missing-id") ? -11 : ESP_OK;
}

uint32_t esp_random(void) {
    fb_test_unlocked();
    assert(s_random < 2);
    return ++s_random == 1 ? 0x01020304 : 0x05060708;
}

psa_status_t psa_crypto_init(void) {
    fb_test_unlocked();
    assert(!scenario("missing-id"));
    return scenario("hash-init") ? -12 : PSA_SUCCESS;
}

psa_status_t psa_hash_compute(psa_algorithm_t alg, const uint8_t* input,
                              size_t n, uint8_t* hash, size_t cap,
                              size_t* size) {
    fb_test_unlocked();
    assert(!scenario("hash-init") && alg == PSA_ALG_SHA_256);
    assert(n == sizeof s_mac && !memcmp(input, s_mac, n) && cap >= 32);
    for (size_t i = 0; i < 32; ++i)
        hash[i] = (uint8_t)(i + 1);
    *size = 32;
    return scenario("hash-failed") ? -13 : PSA_SUCCESS;
}

/** \brief Read only the bytes needed for independent scheduling assertions. */
static uint8_t octet(const char* line, unsigned offset) {
    static const char s_alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    unsigned i = 5 + offset * 8 / 6;
    const char* a = strchr(s_alphabet, line[i]);
    const char* b = strchr(s_alphabet, line[i + 1]);
    assert(a && b);
    unsigned pair =
        (unsigned)(a - s_alphabet) * 64 + (unsigned)(b - s_alphabet);
    return (uint8_t)(pair >> (4 - 2 * (offset % 3)));
}

static uint32_t word(const char* line, unsigned offset) {
    uint32_t value = 0;
    for (unsigned i = 0; i < 4; ++i)
        value |= (uint32_t)octet(line, offset + i) << (8 * i);
    return value;
}

void fb_test_line(const char* format) {
    fb_test_diagnostic_context();
    static const char* const s_fields[] = {
        "boot=", "state=",        "off_requested=",
        "imu=",  "observations=", "wake_us="};
    static const unsigned s_time[] = {600, 650, 700, 750, 850, 950};
    unsigned ms = (unsigned)(esp_timer_get_time() - s_start) / 1000;
    if (strstr(format, "first=") || strstr(format, "clock failure=")) {
        assert(s_text && s_text % 6 == 0 && ms % 1000 == 950);
        return;
    }
    assert(strstr(format, s_fields[s_text % 6]) == format);
    assert(ms == s_text / 6 * 1000 + s_time[s_text % 6]);
    ++s_text;
}

size_t fb_test_write(const void* data, size_t size, size_t count,
                     FILE* stream) {
    fb_test_diagnostic_context();
    const char* line = data;
    assert(stream == stdout && size == 1 && count >= 6);
    assert(memcmp(line, "@FB1 ", 5) == 0 && line[count - 1] == '\n');
    assert(!memchr(line, '\n', count - 1));
    unsigned kind = octet(line, 1);
    static const unsigned s_length[] = {0, 278, 322, 290, 162};
    assert(octet(line, 0) == 1 && kind >= 1 && kind <= 4);
    assert(count == s_length[kind] && word(line, 12) == ++s_seq);
    assert(word(line, 4) == 0x05060708 && word(line, 8) == 0x01020304);
    uint32_t at = word(line, 16);
    assert(word(line, 20) == 0 && at == esp_timer_get_time());
    if (s_seq == 1) {
        assert(kind == 1);
        s_start = at;
    }
    unsigned phase = (at - s_start) % 1000000;
    ++s_kind[kind];
    if (kind == 1) {
        bool unknown = scenario("missing-id") || scenario("hash-init") ||
                       scenario("hash-failed");
        assert(!phase);
        if (scenario("rx-start") || scenario("zero"))
            assert(octet(line, 24 + 172) == (scenario("zero") ? 1u : 0u));
        for (unsigned i = 0; i < 16; ++i)
            assert(octet(line, 24 + i) == (unknown ? 0u : i + 1));
    } else if (kind == 2) {
        assert(word(line, 24) != 0);
        if (s_last_sample) {
            unsigned gap = at - s_last_sample;
            assert(gap && (scenario("slow-uart") || gap == 50000));
            if (gap > s_largest_gap)
                s_largest_gap = gap;
        }
        s_last_sample = at;
        if (s_kind[kind] == 2) {
            if (scenario("slow-uart"))
                fb_test_block(135000);
            if (scenario("short-write"))
                return count - 1;
        }
    } else if (kind == 3) {
        assert(phase == 300000);
        unsigned loss = scenario("short-write") || scenario("slow-uart");
        assert(word(line, 100) == loss);
        assert(word(line, 116) == 333);
    } else {
        assert(phase == 100000 || phase == 350000 || phase == 550000 ||
               phase == 800000);
    }
    if (s_frames)
        assert(fwrite(data, size, count, stream) == count);
    return count;
}

void fb_test_schedule(bool streaming, bool active) {
    unsigned seconds = streaming ? 3 : 1;
    assert(s_kind[1] == seconds && s_kind[3] == seconds);
    assert(s_kind[2] == (active ? 20 * seconds - scenario("slow-uart") : 0));
    assert(s_text == seconds * 6 && s_random == 2);
    if (active)
        assert(s_largest_gap == (scenario("slow-uart") ? 135000u : 50000u));
    if (scenario("sensor"))
        assert(s_kind[4] == 6);
    if (scenario("overflow"))
        assert(s_kind[4] == 11);
    if (scenario("zero"))
        assert(!s_kind[4]);
}

static fb_diag_event_t take(unsigned source, unsigned seq) {
    fb_diag_event_t event;
    assert(fb_chassis_next_event(&event));
    assert(event.source == source && event.event_seq == seq);
    assert(event.at_us == 500000);
    return event;
}

void fb_test_off_events(bool overflow) {
    fb_diag_event_t e;
    assert(!fb_chassis_next_event(NULL) && !fb_chassis_next_event(&e));
    if (overflow) {
        for (unsigned i = 1; i <= 35; ++i)
            fb_chassis_record_off(i, FB_OFF_CONTROL, 3, -(int32_t)i);
        fb_diag_health_t h;
        fb_chassis_health(&h, NULL, NULL);
        assert(h.events_dropped == 3 && h.queue_peak == 32);
        for (unsigned i = 1; i <= 32; ++i) {
            e = take(FB_EVENT_OFF_FAILURE, i);
            assert(e.cycle == i && e.mask == 3 && e.error == -(int32_t)i);
        }
        assert(!fb_chassis_next_event(&e));
        fb_chassis_record_off(36, FB_OFF_CONTROL, 0, 0);
        e = take(FB_EVENT_OFF_RECOVERY, 36);
        assert(e.related_seq == 35 && e.related_us == 500000);
        fb_chassis_health(&h, NULL, NULL);
        assert(h.events_dropped == 3 && h.queue_peak == 32);
    } else {
        fb_chassis_off_event(FB_OFF_BOARD_OPEN, 1, -1);
        fb_chassis_off_event(FB_OFF_RESTORE, 2, -2);
        fb_chassis_off_event(FB_OFF_WRITE, 4, -3);
        fb_chassis_off_event(FB_OFF_FALLBACK, 8, -4);
        fb_chassis_off_event(FB_OFF_BOARD_RELEASE, 0, 0);
        fb_chassis_off_event(FB_OFF_CONTROL, 0, 0);
        fb_chassis_off_event(FB_OFF_RESTORE, 0, 0);
        fb_chassis_off_event(FB_OFF_RESTORE, 0, 0);
        for (unsigned i = 1; i <= 4; ++i) {
            e = take(FB_EVENT_OFF_FAILURE, i);
            assert(!e.cycle && e.mask == (1u << (i - 1)));
            assert(e.error == -(int32_t)i && !e.related_seq);
        }
        static const unsigned s_refs[] = {1, 4, 2};
        for (unsigned i = 0; i < 3; ++i) {
            e = take(FB_EVENT_OFF_RECOVERY, i + 5);
            assert(!e.mask && !e.error && e.related_seq == s_refs[i]);
            assert(e.related_us == 500000);
        }
    }
    assert(!fb_chassis_next_event(&e));
}

void fb_test_sensor_events(void) {
    fb_readings_t r = {.imu_us = 499000,
                       .imu_seq = 3,
                       .accel_raw = {-300, 1, 2},
                       .gyro_raw = {0, 1, 200},
                       .sonar_us = 498000,
                       .sonar_seq = 6,
                       .echo_us = 1200,
                       .echo_reason = FB_ECHO_OK,
                       .battery_us = 497000,
                       .battery_seq = 9,
                       .adc_raw = 2000,
                       .adc_mv = 1770,
                       .raw_valid = 31};
    fb_chassis_measurements(&r);
    fb_diag_event_t e;
    assert(!fb_chassis_next_event(&e));
    fb_readings_t bad = r;
    bad.imu_status = FB_BUS_ERROR;
    bad.sonar_status = FB_OUT_OF_RANGE;
    bad.echo_us = 100;
    bad.echo_reason = FB_ECHO_OUT_OF_RANGE;
    bad.battery_status = FB_BUS_ERROR;
    bad.raw_valid = FB_RAW_ADC | FB_RAW_ECHO;
    bad.led_failed = true;
    fb_chassis_measurements(&bad);
    fb_chassis_measurements(&bad);
    fb_chassis_measurements(&r);
    e = take(FB_EVENT_IMU, 1);
    assert(e.status == FB_BUS_ERROR && e.mask == bad.raw_valid);
    assert(e.source_us == 499000 && e.source_seq == 3);
    assert(e.accel_raw[0] == -300 && e.gyro_raw[2] == 200);
    e = take(FB_EVENT_SONAR, 2);
    assert(e.status == FB_OUT_OF_RANGE &&
           e.echo_reason == FB_ECHO_OUT_OF_RANGE);
    assert(e.echo_us == 100 && e.source_us == 498000 && e.source_seq == 6);
    e = take(FB_EVENT_BATTERY, 3);
    assert(e.status == FB_BUS_ERROR && e.adc_raw == 2000);
    assert(e.source_us == 497000 && e.source_seq == 9);
    assert(take(FB_EVENT_LED, 4).status == 1);
    for (unsigned i = 0; i < 4; ++i)
        assert(!take(FB_EVENT_IMU + i, i + 5).status);
    r.imu_us = 500001;
    r.sonar_us = 500000 - FB_SONAR_AGE_US;
    r.battery_us = 500000 - FB_BATTERY_AGE_US;
    fb_chassis_measurements(&r);
    for (unsigned i = 0; i < 3; ++i)
        assert(take(FB_EVENT_IMU + i, i + 9).status == FB_STALE);
    assert(!fb_chassis_next_event(&e));
}
