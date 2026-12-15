/** \file serial.c
 *  \brief One local USB velocity source. No PWM or configuration input.
 */
#include "serial.h"
#include "command.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fishbot/chassis.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mailbox.h"
#include <string.h>

/* Single RX task. Only the mailbox crosses into the control domain. */
static uint64_t s_boot, s_barrier;
static uint32_t s_last;
static uint8_t s_frame[FB_CMD_BYTES];
static unsigned s_have;
static fb_snapshot_t s_view;

static void withdraw(uint64_t now) {
    s_barrier = now;
    fb_chassis_stop(false);
}

/** \brief Bind a fresh observation to the private token of its own state. */
static bool dispatch(const fb_command_t* cmd, uint64_t now) {
    if (cmd->op == FB_CMD_STOP) {
        withdraw(now);
        return true;
    }
    if (!s_boot || cmd->echo_us <= s_barrier ||
        cmd->echo_us > UINT64_MAX - FB_CMD_TTL_US ||
        !fb_chassis_read(&s_view) || !s_view.local_control ||
        s_view.session != s_boot || s_view.boot != FB_READY ||
        s_view.valid != 15 || s_view.raw_valid != 15 || s_view.faults ||
        s_view.timing_failed || s_view.off_failed || s_view.off_failures ||
        s_view.driver_off_failures || s_view.write_failed_mask ||
        !fb_command_fresh(cmd, s_boot, now, s_view.cycle, s_last))
        return false;
    s_last = cmd->seq;
    fb_request_t request = {
        .session = s_boot,
        .seq = cmd->seq,
        .received = now,
        .source_age_us = (uint32_t)(now - cmd->echo_us),
        .deadline = cmd->echo_us + FB_CMD_TTL_US,
    };
    if (cmd->op == FB_CMD_ARM) {
        if (s_view.state != FB_IDLE || !s_view.disabled || !s_view.idle_token)
            return false;
        request.token = s_view.idle_token;
        fb_chassis_enable(&request);
        return true;
    }
    if (cmd->op != FB_CMD_DRIVE || !s_view.permitted || !s_view.arm_epoch ||
        cmd->seq <= s_view.request_id || now >= s_view.deadline)
        return false;
    request.token = s_view.arm_epoch;
    request.velocity =
        (fb_planar_t){cmd->vx * .001, cmd->vy * .001, cmd->wz * .001};
    fb_chassis_drive(&request);
    return true;
}

/** \brief Bound buffering to one frame. Resynchronize on the next magic. */
static void receive_byte(uint8_t byte) {
    s_frame[s_have++] = byte;
    if (s_have <= 4 && memcmp(s_frame, "FBV1", s_have)) {
        if (s_last)
            withdraw((uint64_t)esp_timer_get_time());
        s_have = byte == 'F';
        s_frame[0] = byte;
        return;
    }
    if (s_have != FB_CMD_BYTES)
        return;
    fb_command_t cmd;
    uint64_t now = (uint64_t)esp_timer_get_time();
    s_have = 0;
    if (!fb_command_decode(s_frame, sizeof s_frame, &cmd) ||
        !dispatch(&cmd, now))
        withdraw(now);
}

/** \brief Bounded reads on the service core. Expiry is enforced on CPU1. */
static void receiver(void* arg) {
    (void)arg;
    uint8_t block[FB_CMD_BYTES * 2];
    for (;;) {
        /* A second frame is optional. Do not wait a control period for it. */
        int n = uart_read_bytes(UART_NUM_0, block, sizeof block, 1);
        if (n < 0) {
            fb_chassis_stop(true);
            ESP_LOGE("serial", "RX failed, stopped until reboot");
            vTaskDelete(NULL);
            return;
        }
        for (int i = 0; i < n; ++i)
            receive_byte(block[i]);
        if (n == (int)sizeof block)
            vTaskDelay(1);
    }
}

bool fb_serial_start(uint64_t boot_id) {
    s_boot = boot_id;
    if (uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0) != ESP_OK)
        return false;
    if (uart_flush_input(UART_NUM_0) != ESP_OK ||
        xTaskCreatePinnedToCore(receiver, "velocity", 4096, NULL, 3, NULL, 0) !=
            pdPASS) {
        if (uart_driver_delete(UART_NUM_0) != ESP_OK)
            ESP_LOGE("serial", "retained UART driver");
        return false;
    }
    if (boot_id)
        fb_chassis_session(boot_id);
    return true;
}
