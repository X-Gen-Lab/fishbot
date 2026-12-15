/**
 * \file chassis.c
 * \brief One-shot startup, optional CPU0 service and slow diagnostics.
 */
#include "chassis_internal.h"
#include "diagnostics.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "fishbot/panel.h"
#include "fishbot/sensing.h"
#include "profile.h"
#include "serial.h"

static TaskHandle_t s_worker, s_service;
static bool s_serial_ready;

/** \brief Own the shared bus for life. IMU traffic precedes every OLED step. */
static void service(void* arg) {
    (void)arg;
    fb_snapshot_t view;
    TickType_t tick = xTaskGetTickCount();
    bool display_failed = false;
    for (;;) {
        uint64_t tick_us = esp_timer_get_time();
        fb_readings_t values;
        fb_sensors_step(&values);
        fb_chassis_read(&view);
        uint64_t now = esp_timer_get_time();
        bool fault = view.state == FB_FAULT || view.boot >= FB_DRIVE_FAILED;
        bool high =
            view.state == FB_RUN || (now / (fault ? 100000 : 500000)) % 2;
        values.led_failed = !fb_board_led(high);
        fb_chassis_measurements(&values);
        view.sensors = values;
        if (!display_failed &&
            !fb_panel_service(&view, tick_us + FB_PERIOD_US)) {
            display_failed = true;
            ESP_LOGW("panel", "display unavailable until reboot");
        }
        if (!xTaskDelayUntil(&tick, pdMS_TO_TICKS(FB_PERIOD_US / 1000)))
            tick = xTaskGetTickCount();
    }
}

/** \brief Read only published data. Never perform I/O on the control core. */
static void diagnostics(void* arg) {
    (void)arg;
    fb_chassis_diagnostics(s_worker, s_service, s_serial_ready);
}

void fb_chassis_start(void) {
    static bool s_entered;
    if (s_entered)
        return;
    s_entered = true;
    fb_drive_set_observer(fb_chassis_off_event);
    if (!fb_board_open()) {
        bool closed = fb_board_close();
        fb_chassis_boot(FB_DRIVE_FAILED);
        fb_drive_faults_t evidence = fb_drive_faults();
        ESP_LOGE("board",
                 "startup rejected, cleanup=%d off_mask=%u "
                 "hw_api_failures=%u",
                 closed, evidence.off_failed_mask,
                 (unsigned)evidence.off_failures);
        return;
    }
    const esp_app_desc_t* app = esp_app_get_description();
    ESP_LOGI("board", "4WD V2 fw=%s sdk=%s i2c=%d config=%s", app->version,
             app->idf_ver, fb_board_i2c_ready(), FB_CONFIG_SHA256);
    ESP_LOGI("board", "source=%s", FB_SOURCE_COMMIT);
    ESP_LOGI("chassis", "mode=serial commissioned=%d period_us=%u",
             s_board_profile.commissioned, (unsigned)FB_PERIOD_US);

    bool drive = fb_drive_open();
    fb_chassis_boot(drive ? FB_DRIVE_READY : FB_DRIVE_FAILED);
    ESP_LOGI("drive", "open=%d", drive);
    bool sensors = fb_sensors_open();
    fb_chassis_identify();
    bool prepared = drive && fb_chassis_prepare();
    bool serving = xTaskCreatePinnedToCore(service, "service", 6144, NULL, 4,
                                           &s_service, 0) == pdPASS;
    bool released = false;
    if (!serving) {
        s_service = NULL;
        released = fb_sensors_close();
        ESP_LOGE("sensing", "service unavailable, cleanup=%d", released);
    }
    ESP_LOGI("sensing", "resources=%d service=%d", sensors, serving);
    s_serial_ready =
        prepared && serving && fb_serial_start(fb_chassis_link_id());
    ESP_LOGI("serial", "ready=%d", s_serial_ready);

    if (prepared && xTaskCreatePinnedToCore(fb_chassis_worker, "control", 8192,
                                            NULL, 18, &s_worker, 1) == pdPASS) {
        fb_chassis_boot(FB_WORKER_READY);
        /* FreeRTOS eIncrement always returns pdPASS. This is the only
         * handoff. Startup must not touch Drive after notification. */
        xTaskNotifyGive(s_worker);
    } else {
        s_worker = NULL;
        bool closed = fb_drive_close();
        /* Board release attempts a final GPIO shutdown. Publish its result
         * even if no control worker will ever run. */
        if (closed && released && !fb_board_close())
            ESP_LOGE("board", "retained resources after failed release");
        fb_chassis_boot(drive ? FB_WORKER_FAILED : FB_DRIVE_FAILED);
        fb_drive_faults_t evidence = fb_drive_faults();
        ESP_LOGE("drive",
                 "startup aborted, cleanup=%d prior_failure=%d "
                 "off_mask=%u",
                 closed, evidence.cleanup_failed, evidence.off_failed_mask);
    }
    if (xTaskCreatePinnedToCore(diagnostics, "diagnostics", 3072, NULL, 2, NULL,
                                0) != pdPASS)
        ESP_LOGE("chassis", "periodic diagnostics unavailable");
}
