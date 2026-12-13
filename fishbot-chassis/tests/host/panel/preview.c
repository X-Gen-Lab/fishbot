/**
 * \file            preview.c
 * \brief           Render synthetic scenarios through production code.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/panel.h"
#ifdef NDEBUG
#error "FishBot tests require active assertions"
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/** \brief           Protect both edges of the raw page buffer. */
static void save(const fb_snapshot_t* i, fb_page_t page, const char* name) {
    fb_view_t v = fb_panel_view(i, 14990000);
    struct {
        uint8_t before[16];
        fb_frame_t frame;
        uint8_t after[16];
    } guarded;
    memset(&guarded, 0xa5, sizeof guarded);
    fb_panel_draw(guarded.frame, &v, page);
    for (int j = 0; j < 16; j++)
        assert(guarded.before[j] == 0xa5 && guarded.after[j] == 0xa5);
    FILE* file = fopen(name, "wb");
    assert(file);
    assert(fwrite(guarded.frame, 1, sizeof guarded.frame, file) == 1024);
    assert(fclose(file) == 0);
}

/** \brief           Render synthetic scenarios through production code. */
int main(void) {
    fb_snapshot_t i = {.boot = FB_WORKER_READY,
                       .sample_us = 14985550,
                       .cycle = 1498,
                       .worst_us = 508,
                       .disabled = true,
                       .state = FB_IDLE,
                       .sensors = {.imu_us = 14980000,
                                   .sonar_us = 14950000,
                                   .range_m = .426f,
                                   .gyro = {0, 0, -.21f}},
                       .measured = {.32, 0, -.31, .28},
                       .valid = 15};
    save(&i, FB_PAGE_BOOT, "boot.raw");
    i.boot = FB_READY;
    save(&i, FB_PAGE_DASH, "uncal.raw");
    save(&i, FB_PAGE_WHEELS, "ports.raw");
    i.valid = 13;
    i.failed_wheel = 2;
    save(&i, FB_PAGE_WHEELS, "m2.raw");
    i.reason = FB_BAD_SAMPLE;
    i.state = FB_FAULT;
    save(&i, FB_PAGE_FAULT, "channel.raw");
    i.state = FB_IDLE;
    i.reason = FB_OKAY;
    i.valid = 15;
    i.failed_wheel = 0;
    save(&i, FB_PAGE_SENSORS, "sonar.raw");
    i.sensors.sonar_status = FB_NO_ECHO;
    save(&i, FB_PAGE_SENSORS, "echo.raw");
    i.sensors.imu_us = 14940000;
    save(&i, FB_PAGE_SENSORS, "stale.raw");
    i.sensors.sonar_status = FB_BUS_ERROR;
    i.sensors.imu_status = FB_NO_DEVICE;
    save(&i, FB_PAGE_SENSORS, "bus.raw");
    save(&i, FB_PAGE_DASH, "degraded.raw");
    i.sensors.imu_status = i.sensors.sonar_status = FB_SAMPLE_OK;
    i.sensors.imu_us = 14980000;
    i.sensors.battery_status = FB_NOT_READY;
    save(&i, FB_PAGE_SYSTEM, "system.raw");
    i.sensors.battery_us = 14970000;
    i.sensors.battery_status = FB_SAMPLE_OK;
    i.sensors.voltage_v = 12.45f;
    save(&i, FB_PAGE_SYSTEM, "battery.raw");
    i.sensors.battery_us = 14490000;
    save(&i, FB_PAGE_SYSTEM, "battery_stale.raw");
    save(&i, FB_PAGE_ODOM, "invalid.raw");
    i.odom_valid = true;
    save(&i, FB_PAGE_ODOM, "estimate.raw");
    i.commissioned = true;
    save(&i, FB_PAGE_DASH, "locked.raw");
    i.state = FB_ARMED;
    i.permitted = true;
    save(&i, FB_PAGE_DASH, "armed.raw");
    i.state = FB_RUN;
    i.disabled = false;
    i.write_mask = 15;
    i.measured[1] = .30;
    i.pose = (fb_planar_t){3.02, -1.26, -.40};
    i.twist = (fb_planar_t){.30, 0, -.15};
    save(&i, FB_PAGE_DASH, "running.raw");
    save(&i, FB_PAGE_WHEELS, "wheels.raw");
    save(&i, FB_PAGE_ODOM, "odom.raw");
    i.sample_us = 14840000;
    save(&i, FB_PAGE_DASH, "stale_control.raw");
    i.sample_us = 14985550;
    i.twist.x = -9999.99;
    i.twist.yaw = 9999.99;
    save(&i, FB_PAGE_DASH, "extreme.raw");
    i.pose.x = INFINITY;
    i.worst_us = i.cycle = i.missed = UINT32_MAX;
    save(&i, FB_PAGE_SYSTEM, "peak.raw");
    i.permitted = false;
    i.disabled = true;
    i.state = FB_STOP;
    save(&i, FB_PAGE_DASH, "stop.raw");
    i.state = FB_FAULT;
    i.reason = FB_TIMING;
    save(&i, FB_PAGE_FAULT, "fault.raw");
    i.boot = FB_TIMER_FAILED;
    save(&i, FB_PAGE_FAULT, "timer.raw");
    i.boot = FB_WDT_FAILED;
    save(&i, FB_PAGE_FAULT, "wdt.raw");
    i.boot = FB_READY;
    i.failed_wheel = 2;
    i.commissioned = false;
    i.reason = FB_OFF_FAILED;
    i.disabled = false;
    save(&i, FB_PAGE_FAULT, "off.raw");
    i.reason = FB_WRITE_FAILED;
    i.off_failures = 1;
    i.off_failed = true;
    save(&i, FB_PAGE_FAULT, "write_off.raw");
    i.disabled = true;
    i.off_failed = false;
    save(&i, FB_PAGE_FAULT, "retried.raw");
    i.timing_faults = 1;
    save(&i, FB_PAGE_FAULT, "secondary.raw");
    i.reason = FB_TIMING;
    save(&i, FB_PAGE_FAULT, "late_off.raw");
    i.off_failures = 0;
    i.reason = FB_ESTOP;
    save(&i, FB_PAGE_FAULT, "estop_late.raw");
    i = (fb_snapshot_t){.boot = FB_DRIVE_FAILED};
    save(&i, FB_PAGE_FAULT, "startup.raw");
    i = (fb_snapshot_t){
        .boot = FB_READY,
        .state = FB_IDLE,
        .sample_us = 14988000,
        .disabled = true,
        .sensors = {.imu_status = FB_NOT_READY, .sonar_status = FB_NOT_READY}};
    save(&i, FB_PAGE_SENSORS, "init.raw");
    return 0;
}
