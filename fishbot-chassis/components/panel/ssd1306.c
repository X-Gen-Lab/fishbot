/**
 * \file ssd1306.c
 * \brief Boot-lifetime display owned by the CPU0 service task.
 */

#include "esp_log.h"
#include "esp_timer.h"
#include "fishbot/board.h"
#include "fishbot/board_config.h"
#include "fishbot/panel.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>

enum { FB_OLED_TIMEOUT_MS = 5 };

/** \brief Synchronously consume one address command or image block. */
static bool transmit(const uint8_t* bytes, unsigned count) {
    return fb_board_transfer(FB_OLED_ADDR, bytes, count, NULL, 0,
                             FB_OLED_TIMEOUT_MS);
}

/** \brief Leave a 1 ms reserve on top of the synchronous SDK timeout.
 *  \note Admission control only. I2C stretching and scheduling need a
 *        separate target measurement before claiming a real timing bound.
 */
static bool bus_budget(uint64_t deadline_us) {
    uint64_t now = esp_timer_get_time();
    return now <= deadline_us &&
           deadline_us - now >= (FB_OLED_TIMEOUT_MS + 1) * 1000;
}

bool fb_panel_service(const fb_snapshot_t* snapshot, uint64_t deadline_us) {
    static fb_panel_t s_oled;
    static bool s_probe = true, s_init;
    static uint32_t s_peak_us;
    if (!bus_budget(deadline_us))
        return true;
    if (s_probe) {
        s_probe = false;
        s_init = fb_board_i2c_ready() &&
                 fb_board_probe(FB_OLED_ADDR, FB_OLED_TIMEOUT_MS);
        return s_init;
    }
    if (s_init) {
        s_init = false;
        return fb_panel_begin(&s_oled, transmit);
    }
    if (!s_oled.active)
        return false;
    uint64_t before = esp_timer_get_time();
    if (fb_panel_update(&s_oled, snapshot, before)) {
        uint64_t end = esp_timer_get_time();
        if (end >= before && end - before > s_peak_us)
            s_peak_us = end - before > UINT32_MAX ? UINT32_MAX
                                                  : (uint32_t)(end - before);
    }
    if (!bus_budget(deadline_us))
        return true;
    unsigned frames = s_oled.frames;
    if (!fb_panel_step(&s_oled, transmit))
        return false;
    if (frames != s_oled.frames &&
        (s_oled.frames == 1 || s_oled.frames % 100 == 0)) {
        ESP_LOGI("panel", "frames=%u tx=%u render_max_us=%u stack=%u",
                 s_oled.frames, s_oled.transfers, (unsigned)s_peak_us,
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));
    }
    return true;
}
