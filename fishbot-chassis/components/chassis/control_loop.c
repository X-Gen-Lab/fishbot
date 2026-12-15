/**
 * \file control_loop.c
 * \brief Sole CPU1 controller, encoder and motor owner after handoff.
 */
#include "chassis_internal.h"
#include "diagnostics.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "fishbot/drive.h"
#include "mailbox.h"
#include "mapping_profile.h"
#include "profile.h"

static fb_controller_t s_owner;
static esp_timer_handle_t s_timer;

void fb_chassis_off_event(uint8_t phase, uint8_t mask, int32_t error) {
    /* Startup owns the zero-initialized controller before handoff. Control
     * advances its cycle before calling Drive, including off retries. */
    fb_chassis_record_off(s_owner.cycle, phase, mask, error);
}

bool fb_chassis_prepare(void) {
    fb_calibration_t logical;
    if (s_board_profile.commissioned || s_board_mapping.verified ||
        !fb_map_calibration(&s_board_mapping, &s_board_profile, &logical))
        return false;
    uint64_t nonce = fb_chassis_link_id();
    uint32_t boot = (uint32_t)(nonce >> 32);
    if (!boot)
        boot = (uint32_t)nonce;
    if (boot)
        fb_control_init_local(&s_owner, &logical, boot);
    else
        fb_control_init(&s_owner, &logical, 0);
    return s_owner.state == FB_BOOT;
}

/** \brief Same monotonic epoch as the encoder sample and scheduled alarm. */
static uint64_t clock_us(void* ctx) {
    (void)ctx;
    return (uint64_t)esp_timer_get_time();
}

/** \brief ESP_TIMER_TASK dispatch only. No driver work and no ISR APIs. */
static void release_control(void* arg) {
    xTaskNotifyGive((TaskHandle_t)arg);
}

/** \brief Direction was applied once by Control. This maps only the socket. */
static bool write_wheel(void* ctx, unsigned wheel, double duty) {
    if (s_owner.state != FB_RUN || !s_owner.local_control ||
        !s_owner.arm_epoch || fb_mailbox_cancelled(ctx))
        return false;
    return fb_drive_commit(fb_map_socket(&s_board_mapping, wheel), duty,
                           s_owner.arm_epoch, s_owner.deadline);
}

static const fb_actuator_t s_actuator = {NULL, clock_us, fb_mailbox_cancelled,
                                         write_wheel, fb_drive_off};

/** \brief Copy calibrated vertical rotation only when the axes are known. */
static void append_imu(fb_feedback_t* sample, int axis) {
    if (axis) {
        fb_readings_t r;
        fb_chassis_sensors(&r);
        if (r.imu_status == FB_SAMPLE_OK) {
            sample->imu_us = r.imu_us;
            sample->imu_seq = r.imu_seq;
            sample->yaw_radps =
                axis > 0 ? r.gyro[axis - 1] : -r.gyro[-axis - 1];
        }
    }
}

/** \brief One sample per wake. Discard backlog, never iterate older ticks. */
static uint64_t run_once(uint64_t release, uint32_t wakes, fb_boot_t boot) {
    fb_feedback_t raw = {.release = release, .missed = wakes != 1};
    fb_drive_sample(&raw);
    fb_feedback_t sample = raw;
    fb_map_feedback(&s_board_mapping, &sample);
    append_imu(&sample, s_owner.cfg.imu_axis);

    /* A delayed timer task may have collapsed several callback invocations.
     * Keep the original release for the deadline and advance in O(1). */
    uint64_t lag = sample.start > release ? sample.start - release : 0;
    uint64_t missed = lag / FB_PERIOD_US;
    uint32_t backlog = wakes ? wakes - 1 : 1;
    if (backlog > missed)
        missed = backlog;
    sample.missed |= missed != 0;
    /* A lost watchdog subscription is itself a timing fault, but does not
     * turn a received notification into a fictitious missed period. */
    sample.missed |= boot == FB_WDT_FAILED && s_owner.state != FB_FAULT;
    uint64_t prior = s_owner.previous;
    fb_mailbox_t commands;
    fb_mailbox_take(&commands);
    fb_control_step(&s_owner, &sample, &commands, &s_actuator);
    fb_chassis_publish(&s_owner, &sample, &raw, &s_actuator, wakes,
                       missed > UINT32_MAX ? UINT32_MAX : (uint32_t)missed,
                       prior, boot);
    /* A callback for a release already denied by timeout must not shift
     * the phase forward again. The faulted worker still commands off. */
    if (sample.start < release)
        return release;
    uint64_t steps = wakes ? missed + 1 : missed;
    if (steps > (UINT64_MAX - release) / FB_PERIOD_US)
        return UINT64_MAX;
    return release + steps * FB_PERIOD_US;
}

/** \brief Retain failed handles. Continue issuing off even without a timer. */
static void failed_clock(fb_boot_t boot, esp_err_t cause, bool watchdog) {
    esp_err_t cleanup = ESP_OK;
    if (s_timer) {
        cleanup = esp_timer_delete(s_timer);
        if (cleanup == ESP_OK)
            s_timer = NULL;
    }
    fb_chassis_clock_failure(cause, cleanup, ESP_OK);
    for (;;) {
        run_once(clock_us(NULL), 0, boot);
        if (watchdog) {
            esp_err_t status = esp_task_wdt_reset();
            if (status != ESP_OK) {
                fb_chassis_clock_failure(cause, cleanup, status);
                watchdog = false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(FB_PERIOD_US / 1000));
    }
}

void fb_chassis_worker(void* arg) {
    (void)arg;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    esp_err_t status = esp_task_wdt_add(NULL);
    if (status != ESP_OK)
        failed_clock(FB_WDT_FAILED, status, false);
    const esp_timer_create_args_t args = {
        .callback = release_control,
        .arg = xTaskGetCurrentTaskHandle(),
        .dispatch_method = ESP_TIMER_TASK,
        .skip_unhandled_events = true,
        .name = "drive_tick",
    };
    status = esp_timer_create(&args, &s_timer);
    if (status != ESP_OK)
        failed_clock(FB_TIMER_FAILED, status, true);

    /* The baseline consumes no motion permission. Start the absolute grid
     * only once the controller has observed its first encoder sample. */
    uint64_t release = run_once(clock_us(NULL), 1, FB_WORKER_READY);
    status = esp_timer_start_periodic_at(s_timer, FB_PERIOD_US, release);
    if (status != ESP_OK)
        failed_clock(FB_TIMER_FAILED, status, true);

    fb_boot_t boot = FB_READY;
    for (;;) {
        uint32_t wakes = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(15));
        if (boot != FB_WDT_FAILED) {
            status = esp_task_wdt_reset();
            if (status != ESP_OK) {
                fb_chassis_clock_failure(status, ESP_OK, ESP_OK);
                boot = FB_WDT_FAILED;
            }
        }
        release = run_once(release, wakes, boot);
    }
}
