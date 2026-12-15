/**
 * \file events.c
 * \brief Bounded event history, serialized by the snapshot lock.
 */
#include "events.h"
#include "fishbot/off_event.h"
#include <string.h>

typedef struct {
    uint32_t seq;
    uint64_t at_us;
    bool pending;
} fb_failure_ref_t;

typedef struct {
    uint8_t imu, sonar, battery, echo_reason, mask;
    bool led_failed, seen;
} fb_quality_t;

static fb_diag_event_t s_ring[FB_EVENT_CAPACITY];
static uint32_t s_front, s_count, s_peak, s_dropped, s_seq;
static fb_failure_ref_t s_pending[3];
static fb_quality_t s_quality;

/** \brief Account for missing sequence numbers, never alias earlier IDs. */
static void append(fb_diag_event_t* event) {
    if (s_seq != UINT32_MAX)
        event->event_seq = ++s_seq;
    if (!event->event_seq || s_count == FB_EVENT_CAPACITY) {
        if (s_dropped != UINT32_MAX)
            ++s_dropped;
        return;
    }
    s_ring[(s_front + s_count) % FB_EVENT_CAPACITY] = *event;
    if (++s_count > s_peak)
        s_peak = s_count;
}

bool fb_events_take(fb_diag_event_t* out) {
    if (!s_count)
        return false;
    *out = s_ring[s_front];
    s_front = (s_front + 1) % FB_EVENT_CAPACITY;
    --s_count;
    return true;
}

void fb_events_stats(fb_diag_health_t* out) {
    out->queue_peak = s_peak;
    out->events_dropped = s_dropped;
}

void fb_events_off(uint64_t at_us, uint32_t cycle, uint8_t phase, uint8_t mask,
                   int32_t error) {
    unsigned domain = phase <= FB_OFF_BOARD_RELEASE ? 0
                      : phase == FB_OFF_RESTORE     ? 2
                                                    : 1;
    fb_failure_ref_t* previous = &s_pending[domain];
    fb_diag_event_t event = {
        .at_us = at_us,
        .cycle = cycle,
        .source = mask ? FB_EVENT_OFF_FAILURE : FB_EVENT_OFF_RECOVERY,
        .phase = phase,
        .mask = mask,
        .error = error,
    };
    if (!mask) {
        if (!previous->pending)
            return;
        event.related_seq = previous->seq;
        event.related_us = previous->at_us;
    }
    append(&event);
    /* Keep the foreign key even if its failure did not fit in the FIFO. */
    *previous = mask ? (fb_failure_ref_t){event.event_seq, at_us, true}
                     : (fb_failure_ref_t){0};
}

void fb_events_control(const fb_snapshot_t* previous,
                       const fb_snapshot_t* current) {
    if (!previous->cycle) {
        if (current->raw_valid == 15 && current->state == FB_IDLE &&
            !current->timing_failed && !current->off_failed)
            return;
    } else if (previous->raw_valid == current->raw_valid &&
               previous->state == current->state &&
               previous->reason == current->reason &&
               previous->timing_failed == current->timing_failed &&
               previous->off_failed == current->off_failed) {
        return;
    }
    fb_diag_event_t event = {.at_us = current->sample_us,
                             .cycle = current->cycle,
                             .source = FB_EVENT_CONTROL,
                             .phase = (uint8_t)current->state,
                             .mask = (uint8_t)current->raw_valid,
                             .status = (uint8_t)current->reason,
                             .source_seq = current->wakes,
                             .source_us = current->release};
    if (current->timing_failed)
        event.error |= FB_EVENT_TIMING_FAILED;
    if (current->off_failed)
        event.error |= FB_EVENT_OFF_FAILED;
    memcpy(event.raw_counts, current->raw_counts, sizeof event.raw_counts);
    append(&event);
}

void fb_events_sensors(const fb_readings_t* values, uint64_t at_us) {
    uint8_t mask = values->raw_valid;
    unsigned changed = s_quality.seen ? s_quality.mask ^ mask : 0;
    if (values->imu_status != s_quality.imu || (changed & FB_RAW_IMU)) {
        fb_diag_event_t event = {.at_us = at_us,
                                 .source = FB_EVENT_IMU,
                                 .mask = mask,
                                 .status = values->imu_status,
                                 .source_seq = values->imu_seq,
                                 .source_us = values->imu_us};
        memcpy(event.accel_raw, values->accel_raw, sizeof event.accel_raw);
        memcpy(event.gyro_raw, values->gyro_raw, sizeof event.gyro_raw);
        append(&event);
    }
    if (values->sonar_status != s_quality.sonar || (changed & FB_RAW_ECHO) ||
        (s_quality.seen && values->echo_reason != s_quality.echo_reason)) {
        fb_diag_event_t event = {.at_us = at_us,
                                 .source = FB_EVENT_SONAR,
                                 .mask = mask,
                                 .status = values->sonar_status,
                                 .source_seq = values->sonar_seq,
                                 .source_us = values->sonar_us,
                                 .echo_us = values->echo_us,
                                 .echo_reason = values->echo_reason};
        append(&event);
    }
    if (values->battery_status != s_quality.battery ||
        (changed & (FB_RAW_ADC | FB_RAW_ADC_MV | FB_RAW_UNFILTERED))) {
        fb_diag_event_t event = {.at_us = at_us,
                                 .source = FB_EVENT_BATTERY,
                                 .mask = mask,
                                 .status = values->battery_status,
                                 .source_seq = values->battery_seq,
                                 .source_us = values->battery_us,
                                 .adc_raw = values->adc_raw,
                                 .adc_mv = values->adc_mv};
        append(&event);
    }
    if (values->led_failed != s_quality.led_failed) {
        fb_diag_event_t event = {.at_us = at_us,
                                 .source = FB_EVENT_LED,
                                 .status = values->led_failed};
        append(&event);
    }
    s_quality = (fb_quality_t){.imu = values->imu_status,
                               .sonar = values->sonar_status,
                               .battery = values->battery_status,
                               .echo_reason = values->echo_reason,
                               .mask = mask,
                               .led_failed = values->led_failed,
                               .seen = true};
}
