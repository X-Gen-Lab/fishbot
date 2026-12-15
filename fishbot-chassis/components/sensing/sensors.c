/** \file sensors.c
 *  \brief One CPU0 service iteration. Advance IMU setup one register at a time.
 */
#include "esp_timer.h"
#include "fishbot/board.h"
#include "fishbot/board_config.h"
#include "fishbot/sensing.h"
#include "sensing_internal.h"
#include <math.h>
#include <stddef.h>

typedef struct {
    uint8_t reg, value;
} fb_setting_t;

/* BDU, auto increment, 104 Hz at 2 g and 250 dps, default LPF. */
static const fb_setting_t s_lsm[] = {{0x12, 0x44}, {0x10, 0x40}, {0x11, 0x40}};
/* Wake, DLPF, 1 kHz / 10, 250 dps, 2 g. */
static const fb_setting_t s_mpu[] = {
    {0x6b, 1}, {0x1a, 3}, {0x19, 9}, {0x1b, 0}, {0x1c, 0}};
static const uint8_t s_candidates[] = {FB_IMU_ADDR, 0x6b, 0x68, 0x69};
static struct {
    bool open, sonar;
    size_t candidate, setting;
    uint64_t ready_us, last_data_us;
    fb_readings_t values;
} s_service;

static bool read_reg(uint8_t reg, uint8_t* data, size_t n) {
    return fb_board_transfer(s_candidates[s_service.candidate], &reg, 1, data,
                             n, 4);
}

static void retry(uint8_t reason, uint64_t now) {
    s_service.values.imu_kind = FB_UNKNOWN_IMU;
    s_service.values.imu_status = reason;
    s_service.values.raw_valid &= ~FB_RAW_IMU;
    s_service.candidate = 0;
    s_service.setting = 0;
    s_service.ready_us = now + 1000000;
}

/** \brief At most two bus operations before yielding to the display. */
static void imu_poll(fb_readings_t* r, uint64_t now) {
    if (now < s_service.ready_us)
        return;
    uint8_t addr = s_candidates[s_service.candidate];
    bool mpu = addr < 0x6a;
    if (r->imu_kind == FB_UNKNOWN_IMU) {
        uint8_t id;
        if (fb_board_i2c_ready() && fb_board_probe(addr, 4) &&
            read_reg(mpu ? 0x75 : 0x0f, &id, 1) && id == (mpu ? 0x68 : 0x6a)) {
            r->imu_kind = mpu ? FB_MPU6050 : FB_LSM6DS3TR_C;
            r->imu_status = FB_NOT_READY;
        } else if (++s_service.candidate == sizeof s_candidates) {
            retry(FB_NO_DEVICE, now);
        }
        return;
    }
    size_t count =
        mpu ? sizeof s_mpu / sizeof *s_mpu : sizeof s_lsm / sizeof *s_lsm;
    if (s_service.setting < count) {
        fb_setting_t cfg = (mpu ? s_mpu : s_lsm)[s_service.setting];
        uint8_t pair[] = {cfg.reg, cfg.value}, check;
        if (!fb_board_transfer(addr, pair, 2, NULL, 0, 4) ||
            !read_reg(cfg.reg, &check, 1) || check != cfg.value) {
            retry(FB_BUS_ERROR, now);
        } else if (++s_service.setting == count) {
            s_service.ready_us = esp_timer_get_time() + 100000;
            s_service.last_data_us = s_service.ready_us;
        }
        return;
    }
    uint8_t status, mask = mpu ? 1 : 3;
    if (!read_reg(mpu ? 0x3a : 0x1e, &status, 1)) {
        retry(FB_BUS_ERROR, now);
        return;
    }
    if ((status & mask) != mask) {
        if (now - s_service.last_data_us >= FB_IMU_AGE_US)
            retry(FB_STALE, now);
        return;
    }
    uint8_t frame[14];
    unsigned len = mpu ? 14 : 12;
    if (!read_reg(mpu ? 0x3b : 0x22, frame, len) ||
        !fb_six_axis(r->imu_kind, frame, len, r)) {
        retry(FB_BUS_ERROR, now);
        return;
    }
    s_service.last_data_us = now;
    r->imu_us = now;
    ++r->imu_seq;
    r->imu_status = FB_SAMPLE_OK;
}

bool fb_sensors_open(void) {
    if (s_service.open)
        return false;
    s_service.open = true;
    s_service.candidate = s_service.setting = 0;
    s_service.ready_us = 0;
    s_service.sonar = fb_sonar_open();
    bool battery = fb_battery_open();
    s_service.values = (fb_readings_t){
        .imu_status = FB_NOT_READY,
        .range_m = NAN,
        .voltage_v = NAN,
        .unfiltered_v = NAN,
        .battery_status = battery ? FB_NOT_READY : FB_BUS_ERROR,
        .echo_reason =
            s_service.sonar ? FB_ECHO_NOT_READY : FB_ECHO_OPEN_FAILED,
        .sonar_status = s_service.sonar ? FB_NOT_READY : FB_BUS_ERROR};
    return battery && s_service.sonar && fb_board_i2c_ready();
}

bool fb_sensors_close(void) {
    bool battery = fb_battery_close();
    bool sonar = fb_sonar_close();
    if (battery && sonar)
        s_service.open = false;
    return battery && sonar;
}

void fb_sensors_step(fb_readings_t* out) {
    if (!out)
        return;
    if (!s_service.open) {
        *out = (fb_readings_t){.imu_status = FB_NO_DEVICE,
                               .sonar_status = FB_NO_DEVICE,
                               .battery_status = FB_NO_DEVICE,
                               .range_m = NAN,
                               .unfiltered_v = NAN,
                               .voltage_v = NAN};
        return;
    }
    fb_readings_t* r = &s_service.values;
    imu_poll(r, esp_timer_get_time());
    uint64_t now = esp_timer_get_time();
    if (s_service.sonar)
        s_service.sonar = fb_sonar_poll(r, now);
    fb_battery_poll(r, now);
    *out = *r;
    now = esp_timer_get_time();
    out->imu_status =
        fb_sample_status(r->imu_status, r->imu_us, now, FB_IMU_AGE_US);
    out->sonar_status =
        fb_sample_status(r->sonar_status, r->sonar_us, now, FB_SONAR_AGE_US);
    out->battery_status = fb_sample_status(r->battery_status, r->battery_us,
                                           now, FB_BATTERY_AGE_US);
}
