/**
 * \file snapshot.c
 * \brief Double-buffered cycle publication and low-rate diagnostics.
 */
#include "chassis_internal.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fishbot/drive.h"
#include "mailbox.h"
#include <string.h>

typedef struct {
    uint32_t cycle, wakes;
    uint64_t release, start, end, prior, done;
} fb_fault_trace_t;

typedef struct {
    uint32_t histogram[101];
    uint32_t wake, span, compute, commit, copy;
    fb_fault_trace_t first;
    bool fault;
    int cause, cleanup, watchdog;
} fb_timing_t;

/* Hold this lock only for fixed-size copies, arithmetic and the publication
 * clock check. No calls to logs, peripherals or other task locks. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static fb_timing_t s_timing;
static fb_snapshot_t s_slots[2];
static uint64_t s_epochs[2];
static unsigned s_visible;
static fb_readings_t s_values = {.imu_status = FB_NO_DEVICE,
                                 .sonar_status = FB_NO_DEVICE,
                                 .battery_status = FB_NO_DEVICE,
                                 .led_failed = true};

/** \brief Keep the port's physical evidence distinct from logical writes. */
static void driver_status(fb_snapshot_t* out, const fb_drive_faults_t* f) {
    out->driver_off_failures = f->off_failures;
    out->off_failed_mask = f->off_failed_mask;
    out->write_failed_mask = f->write_failed_mask;
    memcpy(out->applied_ticks, f->applied_ticks, sizeof out->applied_ticks);
}

void fb_chassis_boot(fb_boot_t stage) {
    fb_drive_faults_t f = fb_drive_faults();
    portENTER_CRITICAL(&s_lock);
    s_slots[s_visible].boot = stage;
    driver_status(&s_slots[s_visible], &f);
    portEXIT_CRITICAL(&s_lock);
}

void fb_chassis_measurements(const fb_readings_t* values) {
    portENTER_CRITICAL(&s_lock);
    s_values = *values;
    portEXIT_CRITICAL(&s_lock);
}

void fb_chassis_sensors(fb_readings_t* out) {
    portENTER_CRITICAL(&s_lock);
    *out = s_values;
    portEXIT_CRITICAL(&s_lock);
    uint64_t now = esp_timer_get_time();
    out->imu_status =
        fb_sample_status(out->imu_status, out->imu_us, now, FB_IMU_AGE_US);
    out->sonar_status = fb_sample_status(out->sonar_status, out->sonar_us, now,
                                         FB_SONAR_AGE_US);
    out->battery_status = fb_sample_status(out->battery_status, out->battery_us,
                                           now, FB_BATTERY_AGE_US);
}

bool fb_chassis_read(fb_snapshot_t* out) {
    if (!out)
        return false;
    portENTER_CRITICAL(&s_lock);
    *out = s_slots[s_visible];
    uint64_t epoch = s_epochs[s_visible];
    portEXIT_CRITICAL(&s_lock);
    fb_chassis_sensors(&out->sensors);
    uint64_t now = esp_timer_get_time();
    bool fresh = fb_sample_status(FB_SAMPLE_OK, out->sample_us, now,
                                  FB_SNAPSHOT_AGE_US) == FB_SAMPLE_OK;
    if (!fresh) {
        out->valid = 0;
        out->odom_valid = out->imu_fused = false;
    }
    out->permitted = fresh && out->commissioned && out->arm_epoch &&
                     (out->state == FB_RUN || out->state == FB_ARMED) &&
                     now < out->deadline && fb_mailbox_current(epoch);
    return fresh;
}

void fb_chassis_clock_failure(int cause, int cleanup, int watchdog) {
    portENTER_CRITICAL(&s_lock);
    s_timing.cause = cause;
    s_timing.cleanup = cleanup;
    s_timing.watchdog = watchdog;
    portEXIT_CRITICAL(&s_lock);
}

/** \brief Preserve peak values across saturation. Ignore inverted spans. */
static void record_max(uint32_t* peak, uint64_t start, uint64_t end) {
    if (end >= start && end - start > *peak)
        *peak = end - start > UINT32_MAX ? UINT32_MAX : (uint32_t)(end - start);
}

/** \brief Refresh fields that may change at the publication deadline. */
static void status(fb_snapshot_t* out, const fb_controller_t* c, uint64_t now) {
    out->sample_us = now;
    out->deadline = c->deadline;
    out->idle_token = c->idle_token;
    out->arm_epoch = c->arm_epoch;
    out->state = c->state;
    out->reason = c->reason;
    out->faults = c->faults;
    out->worst_us = c->worst_us;
    out->fault_write_mask = c->fault_write_mask;
    out->off_failed = c->off_failed;
    out->off_failures = c->off_failures;
    out->timing_failed = c->timing_failed;
    out->timing_faults = c->timing_faults;
    out->off_requested = c->disabled || c->off_failed;
    out->disabled = c->disabled;
    out->odom_valid = c->odom_valid;
    out->imu_fused = c->odom_valid && c->estimate.imu_fused;
    if (!c->odom_valid)
        out->valid = 0;
}

void fb_chassis_publish(fb_controller_t* c, const fb_feedback_t* sample,
                        const fb_actuator_t* actuator, uint32_t wakes,
                        uint32_t missed, uint64_t prior, fb_boot_t boot) {
    uint64_t begin = esp_timer_get_time();
    bool handled = c->timing_failed;
    bool valid = fb_control_checkpoint(c, sample, begin);
    fb_snapshot_t next = {
        .boot = boot,
        .previous = c->previous,
        .session = c->session,
        .request_id = c->request_id,
        .last_seq = c->last_seq,
        .cycle = c->cycle,
        .channel_mask = c->cfg.channel_mask,
        .failed_wheel = c->failed_wheel,
        .write_mask = c->write_mask,
        .valid = c->odom_valid ? sample->valid : 0,
        .commissioned = c->cfg.commissioned,
        .pose = c->pose,
        .twist = c->twist,
    };
    memcpy(next.pose_cov, c->estimate.pose_cov, sizeof next.pose_cov);
    memcpy(next.twist_cov, c->estimate.twist_cov, sizeof next.twist_cov);
    memcpy(next.counts, c->counts, sizeof next.counts);
    memcpy(next.measured, c->measured, sizeof next.measured);
    fb_drive_faults_t f = fb_drive_faults();
    driver_status(&next, &f);
    uint64_t epoch = fb_mailbox_epoch();

    /* The unseen slot remains private even if the copy or its unlock
     * crosses the deadline. The second lock commits the validated slot. */
    portENTER_CRITICAL(&s_lock);
    valid &= fb_control_checkpoint(c, sample, esp_timer_get_time());
    unsigned slot = s_visible ^ 1u;
    uint32_t old = s_slots[s_visible].missed;
    next.missed = missed > UINT32_MAX - old ? UINT32_MAX : old + missed;
    s_slots[slot] = next;
    s_epochs[slot] = epoch;
    portEXIT_CRITICAL(&s_lock);

    portENTER_CRITICAL(&s_lock);
    uint64_t done = esp_timer_get_time();
    valid &= fb_control_checkpoint(c, sample, done);
    status(&s_slots[slot], c, done);
    s_visible = slot;
    uint64_t commit = c->commit_us;
    if (!valid && !handled) {
        /* Permission is already withdrawn. Never request off under lock. */
        portEXIT_CRITICAL(&s_lock);
        fb_control_off(c, actuator);
        uint64_t after = esp_timer_get_time();
        fb_control_checkpoint(c, sample, after);
        if (after >= done)
            commit += after - done;
        f = fb_drive_faults();
        portENTER_CRITICAL(&s_lock);
        done = esp_timer_get_time();
        fb_control_checkpoint(c, sample, done);
        status(&s_slots[slot], c, done);
        driver_status(&s_slots[slot], &f);
    }
    record_max(&s_timing.wake, sample->release, sample->start);
    record_max(&s_timing.span, sample->start, sample->end);
    if (c->commit_valid) {
        record_max(&s_timing.commit, 0, commit);
        if (begin >= c->commit_us)
            record_max(&s_timing.compute, sample->end, begin - c->commit_us);
        record_max(&s_timing.copy, begin, done);
    }
    if (!c->timing_failed || c->overrun) {
        unsigned bucket =
            c->overrun ? 100u : (unsigned)((done - sample->release) / 100);
        if (s_timing.histogram[bucket] != UINT32_MAX)
            ++s_timing.histogram[bucket];
    }
    if (!s_timing.fault && c->state == FB_FAULT) {
        s_timing.fault = true;
        s_timing.first = (fb_fault_trace_t){
            c->cycle,    wakes, sample->release, sample->start,
            sample->end, prior, c->checked_us};
    }
    portEXIT_CRITICAL(&s_lock);
}

/** \brief Use inclusive rank and exclusive 100 us bucket upper bounds. */
static void report_timing(void) {
    static fb_timing_t s_copy;
    portENTER_CRITICAL(&s_lock);
    s_copy = s_timing;
    portEXIT_CRITICAL(&s_lock);
    uint64_t total = 0, cumulative = 0;
    unsigned p50 = 0, p95 = 0, p99 = 0;
    for (unsigned i = 0; i <= 100; ++i)
        total += s_copy.histogram[i];
    for (unsigned i = 0; total && i <= 100; ++i) {
        cumulative += s_copy.histogram[i];
        unsigned upper = i == 100 ? UINT32_MAX : (i + 1) * 100;
        if (!p50 && 2 * cumulative >= total)
            p50 = upper;
        if (!p95 && 20 * cumulative >= 19 * total)
            p95 = upper;
        if (cumulative >= total - total / 100) {
            p99 = upper;
            break;
        }
    }
    ESP_LOGI("timing",
             "observations=%llu p50_us=%u p95_us=%u p99_us=%u "
             "overrun=%u",
             (unsigned long long)total, p50, p95, p99,
             (unsigned)s_copy.histogram[100]);
    ESP_LOGI("timing",
             "wake_us=%u sample_us=%u compute_us=%u commit_us=%u "
             "copy_us=%u",
             (unsigned)s_copy.wake, (unsigned)s_copy.span,
             (unsigned)s_copy.compute, (unsigned)s_copy.commit,
             (unsigned)s_copy.copy);
    if (s_copy.cause)
        ESP_LOGE("timing", "clock failure=%d timer cleanup=%d wdt_reset=%d",
                 s_copy.cause, s_copy.cleanup, s_copy.watchdog);
    if (s_copy.fault) {
        const fb_fault_trace_t* f = &s_copy.first;
        ESP_LOGE("timing",
                 "first=%u wake=%u release=%llu start=%llu "
                 "end=%llu prior=%llu done=%llu",
                 (unsigned)f->cycle, (unsigned)f->wakes,
                 (unsigned long long)f->release, (unsigned long long)f->start,
                 (unsigned long long)f->end, (unsigned long long)f->prior,
                 (unsigned long long)f->done);
    }
}

void fb_chassis_report(TaskHandle_t worker) {
    static fb_snapshot_t s_view;
    bool fresh = fb_chassis_read(&s_view);
    const fb_snapshot_t* c = &s_view;
    ESP_LOGI("chassis",
             "boot=%u n=%u fresh=%d missed=%u max_us=%u "
             "stack=%u heap_min=%u largest=%u",
             (unsigned)c->boot, (unsigned)c->cycle, fresh, (unsigned)c->missed,
             (unsigned)c->worst_us,
             worker ? (unsigned)uxTaskGetStackHighWaterMark(worker) : 0u,
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    ESP_LOGI("control",
             "state=%u reason=%u wheel=%u commissioned=%d "
             "write=%u first_write=%u timing_faults=%u",
             (unsigned)c->state, (unsigned)c->reason, c->failed_wheel,
             c->commissioned, c->write_mask, c->fault_write_mask,
             (unsigned)c->timing_faults);
    ESP_LOGI("drive",
             "off_requested=%d disabled=%d off_failed=%d "
             "off_failures=%u hw_api_failures=%u "
             "off_mask=%u write_fail_mask=%u",
             c->off_requested, c->disabled, c->off_failed,
             (unsigned)c->off_failures, (unsigned)c->driver_off_failures,
             c->off_failed_mask, c->write_failed_mask);
    ESP_LOGI("sensing", "imu=%u kind=%u sonar=%u battery=%u led_failed=%d",
             (unsigned)c->sensors.imu_status, (unsigned)c->sensors.imu_kind,
             (unsigned)c->sensors.sonar_status,
             (unsigned)c->sensors.battery_status, c->sensors.led_failed);
    report_timing();
}
