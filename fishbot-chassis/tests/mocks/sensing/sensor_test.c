/**
 * \file            sensor_test.c
 * \brief           Schedule the production sensing loop with synthetic I/O.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/board.h"
#include "fishbot/sensing.h"
#include "mock_sdk.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

struct fb_queue {
    bool live, full;
    size_t size;
    uint8_t data[sizeof(fb_readings_t)];
};

static struct fb_queue s_echo;
static const char* s_case;
static unsigned s_tick, s_imu_reads, s_receives, s_enables, s_disables,
    s_delays;
static uint64_t s_now = 1000000;
static bool s_armed, s_released, s_retry;
static int s_channel;
static rmt_rx_event_callbacks_t s_callbacks;
static rmt_symbol_word_t* s_buffer;
static bool s_unit, s_cal;
static unsigned s_adc_reads, s_ops;

/** \brief           Each invocation gets fresh device and product state. */
static bool fail(const char* name) {
    return strcmp(s_case, name) == 0;
}

QueueHandle_t xQueueCreate(unsigned depth, size_t size) {
    assert(depth == 1 && size == sizeof(size_t) && !s_echo.live);
    if (fail("queue"))
        return NULL;
    s_echo = (struct fb_queue){.live = true, .size = size};
    return &s_echo;
}

int xQueuePeek(QueueHandle_t queue, void* out, unsigned timeout) {
    assert(queue->live && !timeout);
    if (!queue->full) {
        return pdFALSE;
    }
    memcpy(out, queue->data, queue->size);
    return pdTRUE;
}

int xQueueReceive(QueueHandle_t queue, void* out, unsigned timeout) {
    int result = xQueuePeek(queue, out, timeout);
    queue->full = false;
    return result;
}

int xQueueOverwrite(QueueHandle_t queue, const void* value) {
    assert(queue->live);
    queue->full = true;
    memcpy(queue->data, value, queue->size);
    return pdTRUE;
}

int xQueueOverwriteFromISR(QueueHandle_t queue, const void* value, int* wake) {
    assert(queue == &s_echo && *wake == pdFALSE);
    *wake = pdTRUE;
    return xQueueOverwrite(queue, value);
}

int xQueueReset(QueueHandle_t queue) {
    assert(queue == &s_echo && queue->live);
    if (fail("reset")) {
        return pdFALSE;
    }
    queue->full = false;
    return pdTRUE;
}

void vQueueDelete(QueueHandle_t queue) {
    assert(queue->live);
    queue->live = false;
}

int64_t esp_timer_get_time(void) {
    return (int64_t)s_now;
}

void esp_rom_delay_us(unsigned us) {
    assert(us == 12);
    ++s_delays;
}

int gpio_set_level(int gpio, int level) {
    assert(gpio == 21);
    if (!s_receives) {
        assert(!level);
        return fail("line") && !s_retry;
    }
    return !s_retry && fail(level ? "high" : "low");
}

int gpio_set_direction(int gpio, int mode) {
    assert(gpio == 21 && mode == GPIO_MODE_OUTPUT);
    return fail("direction");
}

int gpio_reset_pin(int pin) {
    assert(pin == 21);
    return fail("gpio-reset") && !s_retry;
}

bool fb_board_i2c_ready(void) {
    return !fail("no-bus");
}
bool fb_board_probe(uint8_t addr, unsigned timeout) {
    assert(fb_board_i2c_ready() && timeout == 4);
    ++s_ops;
    return addr == (fail("mpu")       ? 0x68
                    : fail("lsm-alt") ? 0x6b
                    : fail("mpu-alt") ? 0x69
                                      : 0x6a);
}

bool fb_board_transfer(uint8_t addr, const uint8_t* tx, size_t tx_len,
                       uint8_t* rx, size_t rx_len, unsigned timeout) {
    static uint8_t regs[256];
    assert(timeout == 4 && fb_board_i2c_ready());
    ++s_ops;
    bool mpu = addr <= 0x69;
    if (tx_len == 2) {
        assert(!rx && !rx_len);
        regs[tx[0]] = tx[1];
        return !fail("write");
    }
    assert(tx_len == 1 && rx);
    if (rx_len == 1) {
        if (tx[0] == (mpu ? 0x75 : 0x0f))
            *rx = fail("bad-id") ? 0xff : mpu ? 0x68 : 0x6a;
        else if (tx[0] == (mpu ? 0x3a : 0x1e)) {
            bool stalled = fail("stale-after") && s_tick >= 15 && s_tick <= 19;
            *rx = fail("stale") || stalled ? 0 : 3;
            return !fail("status");
        } else
            *rx = fail("configure") ? 0xff : regs[tx[0]];
        return true;
    }
    assert(rx_len == (mpu ? 14u : 12u) && tx[0] == (mpu ? 0x3b : 0x22));
    assert(mpu ? regs[0x19] == 9 && regs[0x1a] == 3 && regs[0x6b] == 1
               : regs[0x10] == 0x40 && regs[0x11] == 0x40 &&
                     regs[0x12] == 0x44);
    ++s_imu_reads;
    memset(rx, 0, rx_len);
    if (fail("frame") && s_tick == 15) {
        memset(rx, 0xa5, rx_len);
        return false;
    }
    rx[mpu ? 0 : 7] = fail("imu-zero") ? 0 : 1;
    return true;
}

int rmt_new_rx_channel(const rmt_rx_channel_config_t* config,
                       rmt_channel_handle_t* channel) {
    assert(config->gpio_num == 47 && config->mem_block_symbols == 48);
    assert(config->resolution_hz == 1000000);
    if (fail("channel")) {
        return -1;
    }
    *channel = &s_channel;
    return ESP_OK;
}

int rmt_rx_register_event_callbacks(rmt_channel_handle_t channel,
                                    const rmt_rx_event_callbacks_t* callbacks,
                                    void* arg) {
    assert(channel == &s_channel && !arg);
    s_callbacks = *callbacks;
    return fail("callback");
}

int rmt_enable(rmt_channel_handle_t channel) {
    assert(channel == &s_channel);
    ++s_enables;
    return fail("enable") || fail("delete") ||
           (s_enables > 1 && fail("reenable"));
}

int rmt_disable(rmt_channel_handle_t channel) {
    assert(channel == &s_channel);
    ++s_disables;
    s_armed = false;
    return fail("disable") && !s_retry;
}

int rmt_del_channel(rmt_channel_handle_t channel) {
    assert(channel == &s_channel && !s_released);
    if (fail("delete") && !s_retry) {
        return -1;
    }
    s_released = true;
    return ESP_OK;
}

int rmt_receive(rmt_channel_handle_t channel, void* data, size_t size,
                const rmt_receive_config_t* config) {
    assert(channel == &s_channel && !s_released && !s_armed);
    assert(size == 48 * sizeof *s_buffer);
    assert(config->signal_range_min_ns == 2000 &&
           config->signal_range_max_ns == 25000000);
    ++s_receives;
    if ((fail("receive") || fail("overdue")) && s_receives == 2) {
        return -1;
    }
    s_buffer = data;
    s_armed = true;
    return ESP_OK;
}

/** \brief           Deliver RMT completion after trigger, before next tick. */
static void echo(void) {
    bool timeout =
        fail("timeout") || fail("disable") || fail("reenable") || fail("reset");
    if (!s_armed || (timeout && s_receives == 1) ||
        (fail("late") && s_tick % 10 != 6)) {
        return;
    }
    s_armed = false;
    s_buffer[0] =
        (rmt_symbol_word_t){.level1 = 1, .duration1 = fail("near") ? 5 : 2000};
    if (fail("far"))
        s_buffer[0].duration1 = 24000;
    if (fail("no-pulse"))
        s_buffer[0].level1 = 0;
    if (fail("first-half"))
        s_buffer[0] = (rmt_symbol_word_t){.level0 = 1, .duration0 = 2000};
    if (fail("noise") || (fail("noise-after") && s_receives == 2)) {
        s_buffer[0].level0 = 1;
        s_buffer[0].duration0 = 300;
    }
    size_t count = fail("zero")       ? 0
                   : fail("full")     ? 48
                   : fail("overflow") ? 49
                                      : 1;
    rmt_rx_done_event_data_t event = {.num_symbols = count,
                                      .received_symbols = s_buffer};
    if (fail("wrong-buffer"))
        event.received_symbols = s_buffer + 1;
    assert(s_callbacks.on_recv_done(&s_channel, &event, NULL));
}

uint32_t fb_test_adc_date(void) {
    assert(s_unit);
    return fail("missing-adc")   ? 0
           : fail("invalid-adc") ? SENS_SAR_DATE_V
                                 : 0x2101180;
}

int adc_oneshot_io_to_channel(int pin, int* unit, int* channel) {
    assert(pin == 14);
    *unit = ADC_UNIT_2;
    *channel = fail("route") ? 1 : ADC_CHANNEL_3;
    return fail("adc-pin");
}
int adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* cfg, void** out) {
    assert(!s_unit && cfg->unit_id == ADC_UNIT_2);
    if (fail("unit"))
        return -1;
    s_unit = true;
    *out = &s_unit;
    return ESP_OK;
}
int adc_oneshot_config_channel(void* unit, int ch,
                               const adc_oneshot_chan_cfg_t* cfg) {
    assert(s_unit && unit == &s_unit && ch == ADC_CHANNEL_3);
    assert(cfg->bitwidth == ADC_BITWIDTH_DEFAULT &&
           cfg->atten == ADC_ATTEN_DB_12);
    return fail("adc-config");
}
int adc_cali_create_scheme_curve_fitting(
    const adc_cali_curve_fitting_config_t* cfg, void** out) {
    assert(s_unit && !s_cal && cfg->unit_id == ADC_UNIT_2 &&
           cfg->chan == ADC_CHANNEL_3);
    assert(cfg->bitwidth == ADC_BITWIDTH_DEFAULT &&
           cfg->atten == ADC_ATTEN_DB_12);
    if (fail("cal") || fail("unwind"))
        return -1;
    s_cal = true;
    *out = &s_cal;
    return ESP_OK;
}
int adc_cali_delete_scheme_curve_fitting(void* cal) {
    assert(s_cal && cal == &s_cal);
    if (fail("cal-delete") && !s_retry)
        return -1;
    s_cal = false;
    return ESP_OK;
}
int adc_oneshot_del_unit(void* unit) {
    assert(!s_cal && s_unit && unit == &s_unit);
    if ((fail("unit-delete") || fail("unwind")) && !s_retry)
        return -1;
    s_unit = false;
    return ESP_OK;
}
int adc_oneshot_read(void* unit, int ch, int* raw) {
    assert(unit == &s_unit && s_unit && s_cal && ch == ADC_CHANNEL_3);
    ++s_adc_reads;
    bool clip = fail("clip") || (fail("adc-recovery") && s_adc_reads == 6);
    *raw = clip ? 4095 : fail("adc-zero") ? 0 : 2600;
    return fail("adc-read") || (fail("adc-recovery") && s_adc_reads == 2);
}
int adc_cali_raw_to_voltage(void* cal, int raw, int* mv) {
    assert(cal == &s_cal && s_cal);
    assert(raw == 2600 || raw == 4095 || (fail("adc-zero") && !raw));
    *mv = s_adc_reads == 1 ? 2000 : 2400;
    if (fail("mv-zero") || fail("mv-high"))
        *mv = fail("mv-zero") ? 0 : 3301;
    return fail("voltage") || (fail("adc-recovery") && s_adc_reads == 4);
}

/** \brief The two layouts encode identical words. Skip MPU temperature. */
static void check_words(void) {
    const uint8_t mpu[] = {0x80, 0,    0x7f, 0xff, 0,    0,    0x55,
                           0x66, 0xff, 0xfe, 0x12, 0x34, 0xed, 0xcc};
    const uint8_t lsm[] = {0xfe, 0xff, 0x34, 0x12, 0xcc, 0xed,
                           0,    0x80, 0xff, 0x7f, 0,    0};
    const int16_t accel[] = {INT16_MIN, INT16_MAX, 0};
    const int16_t gyro[] = {-2, 4660, -4660};
    const uint8_t other = FB_RAW_ADC | FB_RAW_ECHO;
    for (unsigned i = 0; i < 2; ++i) {
        fb_imu_kind_t kind = i ? FB_LSM6DS3TR_C : FB_MPU6050;
        const uint8_t* frame = i ? lsm : mpu;
        unsigned len = i ? sizeof lsm : sizeof mpu;
        fb_readings_t r = {.raw_valid = other};
        assert(!fb_six_axis(kind, frame, len - 1, &r));
        assert(r.raw_valid == other && r.accel_raw[0] == 0);
        assert(fb_six_axis(kind, frame, len, &r));
        assert(r.raw_valid == (other | FB_RAW_IMU));
        assert(!memcmp(r.accel_raw, accel, sizeof accel));
        assert(!memcmp(r.gyro_raw, gyro, sizeof gyro));
        assert(fabsf(r.accel[0] - (i ? -19.602f : -19.6133f)) < .001f);
        assert(fabsf(r.gyro[1] - (i ? .71166f : .62087f)) < .0001f);
        unsigned char before[sizeof r];
        memcpy(before, &r, sizeof r);
        assert(!fb_six_axis(kind, NULL, len, &r));
        assert(!fb_six_axis(kind, frame, len + 1, &r));
        assert(!fb_six_axis(FB_UNKNOWN_IMU, frame, len, &r));
        assert(!fb_six_axis(kind, frame, len, NULL));
        assert(!memcmp(&r, before, sizeof r));
    }
}

static void check_echo(const fb_readings_t* r, uint8_t reason, uint32_t us) {
    assert(r->echo_reason == reason && r->echo_us == us);
    assert((r->raw_valid & FB_RAW_ECHO) == (us ? FB_RAW_ECHO : 0));
    if (reason == FB_ECHO_OK)
        assert(r->sonar_status == FB_SAMPLE_OK && isfinite(r->range_m));
    else
        assert(isnan(r->range_m));
}

/** \brief A delayed service tick must report both successive failures. */
static void check_overdue(void) {
    fb_readings_t r;
    fb_sensors_step(&r);
    check_echo(&r, FB_ECHO_NOT_READY, 0);
    s_now += 100000;
    fb_sensors_step(&r);
    assert(s_receives == 1 && r.sonar_seq == 1 && r.sonar_us == 1000000);
    assert(r.sonar_status == FB_NO_ECHO);
    check_echo(&r, FB_ECHO_TIMEOUT, 0);
    s_now += 10000;
    fb_sensors_step(&r);
    assert(s_receives == 2 && r.sonar_seq == 2 && r.sonar_us == 1110000);
    assert(r.sonar_status == FB_BUS_ERROR);
    check_echo(&r, FB_ECHO_RECEIVE_FAILED, 0);
    s_now += 100000;
    fb_sensors_step(&r);
    echo();
    s_now += 10000;
    fb_sensors_step(&r);
    assert(s_receives == 3 && r.sonar_seq == 3 && r.sonar_us == 1210000);
    check_echo(&r, FB_ECHO_OK, 2000);
}

/** \brief Check every poll, including ten reads of the same ADC result. */
static void check_battery(const fb_readings_t* r, bool open_failed) {
    uint8_t bits =
        r->raw_valid & (FB_RAW_ADC | FB_RAW_ADC_MV | FB_RAW_UNFILTERED);
    bool recovery = fail("adc-recovery");
    bool read_error =
        open_failed || fail("adc-read") || (recovery && s_adc_reads == 2);
    bool mv_error = fail("voltage") || (recovery && s_adc_reads == 4);
    bool clip = fail("clip") || (recovery && s_adc_reads == 6);
    bool invalid =
        clip || fail("adc-zero") || fail("mv-zero") || fail("mv-high");
    assert(r->battery_seq == s_adc_reads);
    assert(r->battery_us == (open_failed ? 0 : s_now - (s_tick % 10) * 10000));
    if (read_error) {
        assert(!bits && !r->adc_raw && !r->adc_mv);
    } else {
        assert(r->adc_raw == (fail("adc-zero") ? 0 : clip ? 4095 : 2600));
        if (mv_error) {
            assert(bits == FB_RAW_ADC && !r->adc_mv);
        } else {
            int mv = fail("mv-zero")   ? 0
                     : fail("mv-high") ? 3301
                     : s_tick < 10     ? 2000
                                       : 2400;
            assert(r->adc_mv == mv);
            assert(bits == (FB_RAW_ADC | FB_RAW_ADC_MV |
                            (invalid ? 0 : FB_RAW_UNFILTERED)));
        }
    }
    if (read_error || mv_error || invalid) {
        assert(isnan(r->voltage_v) && isnan(r->unfiltered_v));
        assert(r->battery_status == (invalid ? FB_OUT_OF_RANGE : FB_BUS_ERROR));
        return;
    }
    assert(r->battery_status == FB_SAMPLE_OK);
    float volts = s_tick < 10 ? 10.04f : 12.048f;
    assert(fabsf(r->unfiltered_v - volts) < .0001f);
    if (!s_tick || recovery)
        assert(fabsf(r->voltage_v - volts) < .0001f);
    if (s_tick == 10)
        assert(fabsf(r->voltage_v - 10.542f) < .0001f);
}

int main(int argc, char** argv) {
    assert(argc == 2);
    s_case = argv[1];
    if (fail("raw-words")) {
        check_words();
        return 0;
    }
    bool adc_fault = fail("missing-adc") || fail("invalid-adc") ||
                     fail("cal") || fail("unit") || fail("adc-pin") ||
                     fail("route") || fail("adc-config") || fail("unwind");
    bool sonar_fault = fail("queue") || fail("line") || fail("direction") ||
                       fail("channel") || fail("callback") || fail("enable") ||
                       fail("delete");
    fb_readings_t r;
    fb_sensors_step(&r);
    assert(r.sonar_status == FB_NO_DEVICE && isnan(r.range_m));
    assert(!r.raw_valid && isnan(r.unfiltered_v));
    check_echo(&r, FB_ECHO_NOT_READY, 0);
    assert(fb_sensors_open() == !(adc_fault || sonar_fault || fail("no-bus")));
    assert(!fb_sensors_open());
    if (fail("overdue")) {
        check_overdue();
        assert(fb_sensors_close());
        assert(!s_echo.live && !s_cal && !s_unit);
        return 0;
    }
    for (s_tick = 0; s_tick < 150; ++s_tick) {
        s_ops = 0;
        fb_sensors_step(&r);
        assert(s_ops <= 2);
        assert(!!(r.raw_valid & FB_RAW_IMU) == (r.imu_status == FB_SAMPLE_OK));
        if (fail("frame") && s_tick == 15) {
            assert(r.imu_status == FB_BUS_ERROR);
            assert(r.imu_seq == 2 && r.imu_us == 1140000);
            assert(r.accel_raw[0] == 256 && r.gyro_raw[2] == 0);
        }
        if (fail("stale-after") && s_tick >= 15 && s_tick <= 19) {
            assert(r.imu_seq == 2 && r.imu_us == 1140000);
            assert(r.imu_status == (s_tick == 19 ? FB_STALE : FB_SAMPLE_OK));
        }
        if (!s_tick && !sonar_fault && !fail("high") && !fail("low")) {
            assert(!r.sonar_seq && !r.sonar_us &&
                   r.sonar_status == FB_NOT_READY);
            check_echo(&r, FB_ECHO_NOT_READY, 0);
        }
        if (fail("timeout") && s_tick == 7) {
            assert(r.sonar_status == FB_NO_ECHO && isnan(r.range_m));
            assert(r.sonar_seq == 1 && r.sonar_us == 1000000);
            check_echo(&r, FB_ECHO_TIMEOUT, 0);
        }
        if (fail("receive") && s_tick == 10) {
            assert(r.sonar_status == FB_BUS_ERROR && isnan(r.range_m));
            assert(r.sonar_seq == 2 && r.sonar_us == 1100000);
            check_echo(&r, FB_ECHO_RECEIVE_FAILED, 0);
        }
        if (fail("noise-after") && s_tick == 10) {
            assert(r.sonar_seq == 1 && r.sonar_us == 1000000);
            check_echo(&r, FB_ECHO_OK, 2000);
        }
        if (fail("noise-after") && s_tick == 11) {
            assert(r.sonar_status == FB_NO_ECHO);
            assert(r.sonar_seq == 2 && r.sonar_us == 1100000);
            check_echo(&r, FB_ECHO_MULTIPLE, 0);
        }
        check_battery(&r, adc_fault);
        echo();
        s_now += 10000;
    }
    assert(s_adc_reads == (adc_fault ? 0u : 15u));
    if (fail("no-bus") || fail("bad-id"))
        assert(!s_imu_reads && r.imu_status == FB_NO_DEVICE);
    else if (fail("configure") || fail("write") || fail("status"))
        assert(!s_imu_reads && r.imu_status == FB_BUS_ERROR);
    else if (fail("stale"))
        assert(!s_imu_reads && r.imu_status == FB_STALE);
    else {
        assert(r.imu_status == FB_SAMPLE_OK);
        if (fail("imu-zero"))
            assert(r.accel[0] == 0 && r.accel_raw[0] == 0);
        else
            assert(r.accel[0] > 0 && r.accel_raw[0] == 256);
        assert(r.imu_seq == s_imu_reads - (unsigned)fail("frame") &&
               r.imu_us + 10000 == s_now);
        if (fail("normal"))
            assert(s_imu_reads == 137);
    }
    if (sonar_fault) {
        assert(!s_receives && r.sonar_status == FB_BUS_ERROR);
        check_echo(&r, FB_ECHO_OPEN_FAILED, 0);
        assert(s_released == (fail("callback") || fail("enable")));
        assert(s_echo.live == (fail("delete") || fail("line")));
    } else if (fail("disable") || fail("reenable") || fail("reset") ||
               fail("high") || fail("low")) {
        assert(s_receives == 1 && r.sonar_status == FB_BUS_ERROR);
        bool trigger_failed = fail("high") || fail("low");
        check_echo(
            &r, trigger_failed ? FB_ECHO_TRIGGER_FAILED : FB_ECHO_RESET_FAILED,
            0);
    } else {
        assert(s_receives == 15 && s_delays == (fail("receive") ? 14u : 15u));
        assert(r.sonar_seq == 15 && r.sonar_us == 2400000);
        if (fail("noise") || fail("overflow") || fail("full") || fail("late") ||
            fail("zero") || fail("no-pulse")) {
            assert(r.sonar_status == FB_NO_ECHO && isnan(r.range_m));
            uint8_t reason = fail("noise")  ? FB_ECHO_MULTIPLE
                             : fail("late") ? FB_ECHO_TIMEOUT
                             : fail("full") || fail("overflow")
                                 ? FB_ECHO_SATURATED
                                 : FB_ECHO_NO_PULSE;
            check_echo(&r, reason, 0);
        } else if (fail("near") || fail("far")) {
            assert(r.sonar_status == FB_OUT_OF_RANGE && isnan(r.range_m));
            check_echo(&r, FB_ECHO_OUT_OF_RANGE, fail("near") ? 5 : 24000);
        } else if (fail("wrong-buffer")) {
            assert(r.sonar_status == FB_BUS_ERROR);
            check_echo(&r, FB_ECHO_BUFFER_MISMATCH, 0);
        } else {
            assert(r.sonar_status == FB_SAMPLE_OK && r.sonar_seq == 15);
            assert(fabsf(r.range_m - .343f) < .0001f);
            check_echo(&r, FB_ECHO_OK, 2000);
        }
    }
    if (fail("timeout"))
        assert(s_enables == 2 && s_disables == 1);
    bool retry = fail("unit-delete") || fail("cal-delete") ||
                 fail("gpio-reset") || fail("unwind") || fail("disable") ||
                 fail("delete") || fail("line") || fail("low");
    assert(fb_sensors_close() == !retry);
    if (retry)
        assert(s_unit || s_echo.live);
    s_retry = true;
    assert(fb_sensors_close() && fb_sensors_close());
    assert(!s_echo.live && !s_cal && !s_unit);
    fb_sensors_step(&r);
    assert(!r.raw_valid && !r.battery_seq && !r.imu_seq && !r.sonar_seq);
    return 0;
}
