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

/* Leave time for FB1 transmission, the ARM reply and its next release. */
enum { FB_ARM_GUARD_US = 80000 };

/* Hold this lock only for fixed-size copies, queue updates, arithmetic and
 * the clock check. No calls to logs, peripherals or other task locks. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static fb_diag_health_t s_timing;
static uint32_t s_histogram[101];
static fb_snapshot_t s_slots[2];
static uint64_t s_epochs[2];
static unsigned s_visible;
static bool s_retrying;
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

/** \brief Evaluate each source independently at the requested instant. */
static void age_readings(fb_readings_t* out, uint64_t now) {
    out->imu_status =
        fb_sample_status(out->imu_status, out->imu_us, now, FB_IMU_AGE_US);
    out->sonar_status = fb_sample_status(out->sonar_status, out->sonar_us, now,
                                         FB_SONAR_AGE_US);
    out->battery_status = fb_sample_status(out->battery_status, out->battery_us,
                                           now, FB_BATTERY_AGE_US);
}

void fb_chassis_measurements(const fb_readings_t* values) {
    fb_readings_t assessed = *values;
    uint64_t now = esp_timer_get_time();
    age_readings(&assessed, now);
    portENTER_CRITICAL(&s_lock);
    s_values = *values;
    fb_events_sensors(&assessed, now);
    portEXIT_CRITICAL(&s_lock);
}

void fb_chassis_sensors(fb_readings_t* out) {
    portENTER_CRITICAL(&s_lock);
    *out = s_values;
    portEXIT_CRITICAL(&s_lock);
    age_readings(out, esp_timer_get_time());
}

void fb_chassis_record_off(uint32_t cycle, uint8_t phase, uint8_t mask,
                           int32_t error) {
    uint64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    fb_events_off(now, cycle, phase, mask, error);
    portEXIT_CRITICAL(&s_lock);
}

bool fb_chassis_next_event(fb_diag_event_t* out) {
    if (!out)
        return false;
    portENTER_CRITICAL(&s_lock);
    bool present = fb_events_take(out);
    portEXIT_CRITICAL(&s_lock);
    return present;
}

bool fb_chassis_read(fb_snapshot_t* out) {
    if (!out)
        return false;
    portENTER_CRITICAL(&s_lock);
    *out = s_slots[s_visible];
    uint64_t epoch = s_epochs[s_visible];
    bool retrying = s_retrying;
    portEXIT_CRITICAL(&s_lock);
    fb_chassis_sensors(&out->sensors);
    uint64_t now = esp_timer_get_time();
    bool fresh = fb_sample_status(FB_SAMPLE_OK, out->sample_us, now,
                                  FB_SNAPSHOT_AGE_US) == FB_SAMPLE_OK;
    if (!fresh) {
        out->valid = 0;
        out->odom_valid = out->imu_fused = false;
    }
    out->permitted =
        !retrying && fresh && (out->commissioned || out->local_control) &&
        out->arm_epoch && (out->state == FB_RUN || out->state == FB_ARMED) &&
        now < out->deadline && fb_mailbox_current(epoch);
    out->after_grant = out->after_grant && out->permitted;
    out->arm_deferred = out->arm_deferred && fresh && out->boot == FB_READY &&
                        out->raw_valid == 15 && out->valid == 15;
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
    out->after_grant =
        c->local_control && c->state == FB_ARMED && out->end > c->armed_since;
    out->arm_deferred =
        c->local_control && c->state == FB_IDLE && c->idle_token &&
        c->disabled &&
        (out->end <= c->idle_since ||
         out->end - c->idle_since >= FB_IDLE_TOKEN_US - FB_ARM_GUARD_US);
    out->reason = c->reason;
    out->faults = c->faults;
    out->worst_us = c->worst_us;
    out->commit_valid = c->commit_valid;
    out->commit_us = c->commit_valid ? c->commit_us : 0;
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
                        const fb_feedback_t* raw, const fb_actuator_t* actuator,
                        uint32_t wakes, uint32_t missed, uint64_t prior,
                        fb_boot_t boot) {
    uint64_t begin = esp_timer_get_time();
    bool handled = c->timing_failed;
    bool valid = fb_control_checkpoint(c, sample, begin);
    fb_snapshot_t next = {
        .boot = boot,
        .release = sample->release,
        .start = raw->start,
        .end = raw->end,
        .raw_valid = raw->valid,
        .wakes = wakes,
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
        .local_control = c->local_control,
        .pose = c->pose,
        .twist = c->twist,
    };
    memcpy(next.pose_cov, c->estimate.pose_cov, sizeof next.pose_cov);
    memcpy(next.twist_cov, c->estimate.twist_cov, sizeof next.twist_cov);
    memcpy(next.counts, c->counts, sizeof next.counts);
    memcpy(next.raw_counts, raw->count, sizeof next.raw_counts);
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
    uint64_t commit = c->commit_us;
    if (!valid && !handled) {
        /* Hide permission immediately. Readers keep the previous complete
         * cycle until this off retry and its accounting are both finished. */
        s_retrying = true;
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
        driver_status(&s_slots[slot], &f);
        s_retrying = false;
    }
    status(&s_slots[slot], c, done);
    record_max(&s_timing.wake_us, sample->release, sample->start);
    record_max(&s_timing.span_us, sample->start, sample->end);
    if (c->commit_valid) {
        record_max(&s_timing.commit_peak_us, 0, commit);
        if (begin >= c->commit_us)
            record_max(&s_timing.compute_us, sample->end, begin - c->commit_us);
        record_max(&s_timing.copy_us, begin, done);
    }
    if (!c->timing_failed || c->overrun) {
        unsigned bucket =
            c->overrun ? 100u : (unsigned)((done - sample->release) / 100);
        if (s_histogram[bucket] != UINT32_MAX)
            ++s_histogram[bucket];
    }
    if (!s_timing.first_fault && c->state == FB_FAULT) {
        s_timing.first_fault = true;
        s_timing.first_reason = (uint8_t)c->reason;
        s_timing.first_cycle = c->cycle;
        s_timing.first_wakes = wakes;
        s_timing.first_release = sample->release;
        s_timing.first_start = raw->start;
        s_timing.first_end = raw->end;
        s_timing.first_prior = prior;
        s_timing.first_done = c->checked_us;
        s_timing.first_valid = (uint8_t)raw->valid;
        memcpy(s_timing.first_counts, raw->count, sizeof s_timing.first_counts);
    }
    fb_events_control(&s_slots[slot ^ 1u], &s_slots[slot]);
    s_visible = slot;
    portEXIT_CRITICAL(&s_lock);
}

/** \brief Copy control totals and histogram together. Diagnostics only. */
static void read_health(fb_diag_health_t* out, fb_snapshot_t* view,
                        TaskHandle_t worker) {
    static uint32_t s_bins[101];
    portENTER_CRITICAL(&s_lock);
    *out = s_timing;
    memcpy(s_bins, s_histogram, sizeof s_bins);
    const fb_snapshot_t* current = &s_slots[s_visible];
    out->cycle = current->cycle;
    out->missed = current->missed;
    out->worst_us = current->worst_us;
    out->off_failures = current->off_failures;
    out->driver_off_failures = current->driver_off_failures;
    out->timing_faults = current->timing_faults;
    out->faults = current->faults;
    fb_events_stats(out);
    if (view)
        *view = *current;
    portEXIT_CRITICAL(&s_lock);

    /* Inclusive rank and exclusive 100 us bucket upper bounds. */
    uint64_t total = 0, cumulative = 0;
    for (unsigned i = 0; i <= 100; ++i)
        total += s_bins[i];
    out->observations = total;
    out->overrun = s_bins[100];
    for (unsigned i = 0; total && i <= 100; ++i) {
        cumulative += s_bins[i];
        unsigned upper = i == 100 ? UINT32_MAX : (i + 1) * 100;
        if (!out->p50_us && 2 * cumulative >= total)
            out->p50_us = upper;
        if (!out->p95_us && 20 * cumulative >= 19 * total)
            out->p95_us = upper;
        if (cumulative >= total - total / 100) {
            out->p99_us = upper;
            break;
        }
    }
    out->stack = worker ? uxTaskGetStackHighWaterMark(worker) : 0;
    out->heap_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    out->largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
}

void fb_chassis_health(fb_diag_health_t* out, TaskHandle_t worker,
                       TaskHandle_t service) {
    read_health(out, NULL, worker);
    out->service_stack = service ? uxTaskGetStackHighWaterMark(service) : 0;
    out->diag_stack = uxTaskGetStackHighWaterMark(NULL);
}

/** \brief Error lines belong to the same immutable copy as its histogram. */
static void report_faults(const fb_diag_health_t* h) {
    if (h->cause)
        ESP_LOGE("timing", "clock failure=%d timer cleanup=%d wdt_reset=%d",
                 (int)h->cause, (int)h->cleanup, (int)h->watchdog);
    if (h->first_fault)
        ESP_LOGE("timing",
                 "first=%u wake=%u release=%llu start=%llu "
                 "end=%llu prior=%llu done=%llu",
                 (unsigned)h->first_cycle, (unsigned)h->first_wakes,
                 (unsigned long long)h->first_release,
                 (unsigned long long)h->first_start,
                 (unsigned long long)h->first_end,
                 (unsigned long long)h->first_prior,
                 (unsigned long long)h->first_done);
}

void fb_chassis_report_part(TaskHandle_t worker, unsigned part) {
    static fb_snapshot_t s_view;
    static fb_diag_health_t s_summary;
    const fb_snapshot_t* c = &s_view;
    const fb_diag_health_t* h = &s_summary;
    if (part == 0) {
        read_health(&s_summary, &s_view, worker);
        fb_chassis_sensors(&s_view.sensors);
        uint64_t now = esp_timer_get_time();
        bool fresh = fb_sample_status(FB_SAMPLE_OK, c->sample_us, now,
                                      FB_SNAPSHOT_AGE_US) == FB_SAMPLE_OK;
        ESP_LOGI("chassis",
                 "boot=%u n=%u fresh=%d missed=%u max_us=%u "
                 "stack=%u heap_min=%u largest=%u",
                 (unsigned)c->boot, (unsigned)c->cycle, fresh,
                 (unsigned)c->missed, (unsigned)c->worst_us, (unsigned)h->stack,
                 (unsigned)h->heap_min, (unsigned)h->largest);
    } else if (part == 1) {
        ESP_LOGI("control",
                 "state=%u reason=%u wheel=%u commissioned=%d "
                 "write=%u first_write=%u timing_faults=%u",
                 (unsigned)c->state, (unsigned)c->reason, c->failed_wheel,
                 c->commissioned, c->write_mask, c->fault_write_mask,
                 (unsigned)c->timing_faults);
    } else if (part == 2) {
        ESP_LOGI("drive",
                 "off_requested=%d disabled=%d off_failed=%d "
                 "off_failures=%u hw_api_failures=%u "
                 "off_mask=%u write_fail_mask=%u",
                 c->off_requested, c->disabled, c->off_failed,
                 (unsigned)c->off_failures, (unsigned)c->driver_off_failures,
                 c->off_failed_mask, c->write_failed_mask);
    } else if (part == 3) {
        ESP_LOGI("sensing", "imu=%u kind=%u sonar=%u battery=%u led_failed=%d",
                 (unsigned)c->sensors.imu_status, (unsigned)c->sensors.imu_kind,
                 (unsigned)c->sensors.sonar_status,
                 (unsigned)c->sensors.battery_status, c->sensors.led_failed);
    } else if (part == 4) {
        ESP_LOGI("timing",
                 "observations=%llu p50_us=%u p95_us=%u p99_us=%u "
                 "overrun=%u",
                 (unsigned long long)h->observations, (unsigned)h->p50_us,
                 (unsigned)h->p95_us, (unsigned)h->p99_us,
                 (unsigned)h->overrun);
    } else if (part == 5) {
        ESP_LOGI("timing",
                 "wake_us=%u sample_us=%u compute_us=%u commit_us=%u "
                 "copy_us=%u",
                 (unsigned)h->wake_us, (unsigned)h->span_us,
                 (unsigned)h->compute_us, (unsigned)h->commit_peak_us,
                 (unsigned)h->copy_us);
        report_faults(h);
    }
}

void fb_chassis_report(TaskHandle_t worker) {
    for (unsigned part = 0; part < 6; ++part)
        fb_chassis_report_part(worker, part);
}
