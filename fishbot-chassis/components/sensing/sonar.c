/** \file sonar.c
 *  \brief GPIO trigger and asynchronous RMT RX on CPU0. Unknown echoes are NaN.
 */
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "esp_rom_sys.h"
#include "fishbot/board_config.h"
#include "fishbot/sensing.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sensing_internal.h"
#include <math.h>
#include <stddef.h>

enum {
    FB_ECHO_WORDS = 48,
    FB_ECHO_TIMEOUT_US = 70000,
    FB_TRIGGER_PERIOD_US = 100000
};

static QueueHandle_t s_echoes;
static bool s_enabled, s_pending, s_trigger_owned;
static uint64_t s_next, s_triggered;
static rmt_channel_handle_t s_rx;
static rmt_symbol_word_t s_buffer[FB_ECHO_WORDS];

/** \brief           Hand off a completed buffer before the next receive. */
static bool echo_done(rmt_channel_handle_t channel,
                      const rmt_rx_done_event_data_t* event, void* ctx) {
    (void)channel;
    (void)ctx;
    BaseType_t wake = pdFALSE;
    size_t n = event->num_symbols;
    if (n > FB_ECHO_WORDS)
        n = FB_ECHO_WORDS;
    if (event->received_symbols != s_buffer)
        n = SIZE_MAX;
    xQueueOverwriteFromISR(s_echoes, &n, &wake);
    return wake == pdTRUE;
}

/** \brief Do not free ISR storage until disable and deletion succeed. */
bool fb_sonar_close(void) {
    if (s_enabled) {
        if (rmt_disable(s_rx) != ESP_OK)
            return false;
        s_enabled = false;
    }
    if (s_rx) {
        if (rmt_del_channel(s_rx) != ESP_OK)
            return false;
        s_rx = NULL;
    }
    if (s_trigger_owned) {
        if (gpio_set_level(FB_TRIG_PIN, 0) != ESP_OK ||
            gpio_reset_pin(FB_TRIG_PIN) != ESP_OK)
            return false;
        s_trigger_owned = false;
    }
    if (s_echoes) {
        vQueueDelete(s_echoes);
        s_echoes = NULL;
    }
    return true;
}

bool fb_sonar_open(void) {
    if (s_echoes)
        return false;
    s_next = 0;
    s_pending = false;
    rmt_rx_channel_config_t cfg = {.gpio_num = FB_ECHO_PIN,
                                   .clk_src = RMT_CLK_SRC_DEFAULT,
                                   .resolution_hz = 1000000,
                                   .mem_block_symbols = FB_ECHO_WORDS};
    rmt_rx_event_callbacks_t cb = {.on_recv_done = echo_done};
    s_echoes = xQueueCreate(1, sizeof(size_t));
    if (!s_echoes)
        return false;
    s_trigger_owned = true;
    if (gpio_set_level(FB_TRIG_PIN, 0) != ESP_OK ||
        gpio_set_direction(FB_TRIG_PIN, GPIO_MODE_OUTPUT) != ESP_OK ||
        rmt_new_rx_channel(&cfg, &s_rx) != ESP_OK ||
        rmt_rx_register_event_callbacks(s_rx, &cb, NULL) != ESP_OK ||
        rmt_enable(s_rx) != ESP_OK) {
        /* Do not reuse retained handles on an initialization failure. */
        (void)fb_sonar_close();
        return false;
    }
    s_enabled = true;
    return true;
}

/** \brief Publish a width only for one pulse in a complete on-time buffer. */
static uint8_t echo_result(fb_readings_t* r, size_t n, bool late) {
    r->sonar_status = FB_NO_ECHO;
    if (late)
        return FB_ECHO_TIMEOUT;
    if (n == SIZE_MAX) {
        r->sonar_status = FB_BUS_ERROR;
        return FB_ECHO_BUFFER_MISMATCH;
    }
    if (n >= FB_ECHO_WORDS)
        return FB_ECHO_SATURATED;
    uint32_t width = 0;
    unsigned highs = 0;
    for (size_t i = 0; i < n; ++i) {
        if (s_buffer[i].level0 && s_buffer[i].duration0) {
            width = s_buffer[i].duration0;
            ++highs;
        }
        if (s_buffer[i].level1 && s_buffer[i].duration1) {
            width = s_buffer[i].duration1;
            ++highs;
        }
    }
    if (!highs)
        return FB_ECHO_NO_PULSE;
    if (highs > 1)
        return FB_ECHO_MULTIPLE;
    r->echo_us = width;
    r->raw_valid |= FB_RAW_ECHO;
    r->sonar_status = fb_echo_range(width, &r->range_m);
    return r->sonar_status == FB_SAMPLE_OK ? FB_ECHO_OK : FB_ECHO_OUT_OF_RANGE;
}

/** \brief Begin a new result without leaking the previous pulse or range. */
static void begin_result(fb_readings_t* r, uint64_t triggered) {
    r->sonar_us = triggered;
    ++r->sonar_seq;
    r->raw_valid &= ~FB_RAW_ECHO;
    r->echo_us = 0;
    r->range_m = NAN;
}

/** \brief           Only reuse the buffer after stopping the old transfer. */
static bool reset_receiver(bool restart) {
    if (rmt_disable(s_rx) != ESP_OK) {
        return false;
    }
    s_enabled = false;
    if (restart && xQueueReset(s_echoes) == pdPASS &&
        rmt_enable(s_rx) == ESP_OK) {
        s_enabled = true;
        return true;
    }
    (void)fb_sonar_close();
    return false;
}

/** \brief           Poll without waiting. False retires the receiver. */
bool fb_sonar_poll(fb_readings_t* r, uint64_t now) {
    if (s_pending) {
        size_t n = 0;
        bool received = xQueueReceive(s_echoes, &n, 0) == pdTRUE;
        bool late = now - s_triggered >= FB_ECHO_TIMEOUT_US;
        if (!received && !late) {
            return true;
        }
        s_pending = false;
        begin_result(r, s_triggered);
        r->echo_reason = echo_result(r, n, late);
        if (!received && !reset_receiver(true)) {
            r->echo_reason = FB_ECHO_RESET_FAILED;
            r->sonar_status = FB_BUS_ERROR;
            return false;
        }
        /* A delayed poll may already be due to trigger again. Publish this
         * result first so a failed rearm cannot overwrite the timeout. */
        return true;
    }
    if (now < s_next) {
        return true;
    }
    rmt_receive_config_t config = {.signal_range_min_ns = 2000,
                                   .signal_range_max_ns = 25000000};
    s_next = now + FB_TRIGGER_PERIOD_US;
    bool armed =
        rmt_receive(s_rx, s_buffer, sizeof s_buffer, &config) == ESP_OK;
    if (armed) {
        bool high = gpio_set_level(FB_TRIG_PIN, 1) == ESP_OK;
        esp_rom_delay_us(12);
        if (gpio_set_level(FB_TRIG_PIN, 0) == ESP_OK && high) {
            s_triggered = now;
            s_pending = true;
            return true;
        }
        /* A trigger fault ends further requests, even on successful cleanup. */
        (void)reset_receiver(false);
    }
    begin_result(r, now);
    r->sonar_status = FB_BUS_ERROR;
    r->echo_reason = armed ? FB_ECHO_TRIGGER_FAILED : FB_ECHO_RECEIVE_FAILED;
    return !armed;
}
