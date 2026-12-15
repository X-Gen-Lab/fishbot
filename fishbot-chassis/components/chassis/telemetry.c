/**
 * \file telemetry.c
 * \brief FB1 little-endian encoding, CRC-32/ISO-HDLC and Base64 framing.
 */
#include "telemetry.h"
#include <float.h>
#include <math.h>
#include <string.h>

enum {
    FB_HEADER_BYTES = 24,
    FB_IDENTITY_BYTES = 174,
    FB_SAMPLE_BYTES = 207,
    FB_HEALTH_BYTES = 183,
    FB_EVENT_BYTES = 89,
    FB_CRC_BYTES = 4
};
typedef char fb_binary32_check_t[sizeof(float) == sizeof(uint32_t) &&
                                         FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
                                         FLT_MAX_EXP == 128
                                     ? 1
                                     : -1];

typedef struct {
    size_t used;
    uint8_t data[FB_HEADER_BYTES + FB_SAMPLE_BYTES + FB_CRC_BYTES];
    bool invalid;
} fb_packet_t;

/* Count attempted writes even on overflow. The final length check prevents
 * a changed field list from emitting a partial or mislabelled frame. */
static void put_byte(fb_packet_t* p, unsigned value) {
    if (value > UINT8_MAX)
        p->invalid = true;
    if (p->used < sizeof p->data)
        p->data[p->used] = (uint8_t)value;
    ++p->used;
}

static void put_u16(fb_packet_t* p, uint16_t value) {
    put_byte(p, (uint8_t)value);
    put_byte(p, (uint8_t)(value >> 8));
}

static void put_u32(fb_packet_t* p, uint32_t value) {
    put_u16(p, (uint16_t)value);
    put_u16(p, (uint16_t)(value >> 16));
}

static void put_u64(fb_packet_t* p, uint64_t value) {
    put_u32(p, (uint32_t)value);
    put_u32(p, (uint32_t)(value >> 32));
}

static void put_f32(fb_packet_t* p, float value) {
    uint32_t bits = UINT32_C(0x7fc00000);
    if (!isnan(value))
        memcpy(&bits, &value, sizeof bits);
    put_u32(p, bits);
}

static bool put_text(fb_packet_t* p, const char* text, size_t width) {
    if (!text || !*text)
        return false;
    for (size_t i = 0; i < width; ++i) {
        uint8_t c = (uint8_t)*text;
        if (c && (c < 32 || c > 126))
            return false;
        put_byte(p, c);
        if (c)
            ++text;
    }
    return *text == '\0';
}

static void put_axes(fb_packet_t* p, const int16_t axes[3]) {
    for (unsigned i = 0; i < 3; ++i)
        put_u16(p, (uint16_t)axes[i]);
}

static void put_counts(fb_packet_t* p, const uint32_t counts[4]) {
    for (unsigned i = 0; i < 4; ++i)
        put_u32(p, counts[i]);
}

static bool begin(fb_packet_t* p, const fb_telemetry_header_t* header,
                  uint8_t kind, uint16_t length) {
    if (!header || !header->boot_id)
        return false;
    p->used = 0;
    p->invalid = false;
    put_byte(p, 1);
    put_byte(p, kind);
    put_u16(p, length);
    put_u64(p, header->boot_id);
    put_u32(p, header->frame_seq);
    put_u64(p, header->tx_us);
    return true;
}

static uint32_t crc32(const fb_packet_t* p) {
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < p->used; ++i) {
        crc ^= p->data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
    }
    return ~crc;
}

static size_t finish(fb_packet_t* p, char* out, size_t capacity) {
    static const char s_alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t length = p->data[2] + 256u * p->data[3];
    if (!out || p->invalid || p->used != FB_HEADER_BYTES + length ||
        p->used + FB_CRC_BYTES > sizeof p->data)
        return 0;
    put_u32(p, crc32(p));
    if (capacity < 5 + 4 * ((p->used + 2) / 3) + 2)
        return 0;
    memcpy(out, "@FB1 ", 5);
    size_t n = 5;
    for (size_t i = 0; i < p->used; i += 3) {
        size_t remaining = p->used - i;
        uint32_t block = (uint32_t)p->data[i] << 16;
        if (remaining > 1)
            block |= (uint32_t)p->data[i + 1] << 8;
        if (remaining > 2)
            block |= p->data[i + 2];
        out[n++] = s_alphabet[block >> 18];
        out[n++] = s_alphabet[(block >> 12) & 63u];
        out[n++] = remaining > 1 ? s_alphabet[(block >> 6) & 63u] : '=';
        out[n++] = remaining > 2 ? s_alphabet[block & 63u] : '=';
    }
    out[n++] = '\n';
    out[n] = '\0';
    return n;
}

size_t fb_telemetry_identity(char* out, size_t capacity,
                             const fb_telemetry_header_t* header,
                             const fb_telemetry_identity_t* value) {
    fb_packet_t p;
    if (!value || !begin(&p, header, 1, FB_IDENTITY_BYTES))
        return 0;
    for (size_t i = 0; i < sizeof value->device_id; ++i)
        put_byte(&p, value->device_id[i]);
    if (!put_text(&p, value->git, 40) || !put_text(&p, value->config, 64) ||
        !put_text(&p, value->fw, 12) || !put_text(&p, value->sdk, 24) ||
        !put_text(&p, value->board, 12))
        return 0;
    put_u32(&p, value->period_us);
    put_byte(&p, value->mode);
    put_byte(&p, value->commissioned);
    return finish(&p, out, capacity);
}

static uint16_t sample_flags(const fb_snapshot_t* v, bool fresh) {
    bool after_grant =
        fresh && v->permitted && v->state == FB_ARMED && v->after_grant;
    bool arm_deferred = fresh && v->local_control && v->state == FB_IDLE &&
                        v->disabled && !v->permitted && v->arm_deferred;
    return (uint16_t)(fresh | v->commit_valid << 1 | v->odom_valid << 2 |
                      v->imu_fused << 3 | v->off_requested << 4 |
                      v->disabled << 5 | v->off_failed << 6 |
                      v->timing_failed << 7 | v->commissioned << 8 |
                      v->permitted << 9 | v->physical_off_confirmed << 10 |
                      after_grant << 11 | arm_deferred << 12);
}

static void put_readings(fb_packet_t* p, const fb_readings_t* r) {
    put_u64(p, r->imu_us);
    put_u64(p, r->sonar_us);
    put_u64(p, r->battery_us);
    put_u32(p, r->imu_seq);
    put_u32(p, r->sonar_seq);
    put_u32(p, r->battery_seq);
    put_axes(p, r->accel_raw);
    put_axes(p, r->gyro_raw);
    put_u32(p, (uint32_t)r->adc_raw);
    put_u32(p, (uint32_t)r->adc_mv);
    put_u32(p, r->echo_us);
    for (unsigned i = 0; i < 3; ++i)
        put_f32(p, r->accel[i]);
    for (unsigned i = 0; i < 3; ++i)
        put_f32(p, r->gyro[i]);
    put_f32(p, r->range_m);
    put_f32(p, r->unfiltered_v);
    put_f32(p, r->voltage_v);
    put_byte(p, r->raw_valid);
    put_byte(p, r->echo_reason);
    put_byte(p, r->imu_status);
    put_byte(p, r->sonar_status);
    put_byte(p, r->battery_status);
    put_byte(p, r->imu_kind);
    put_byte(p, r->led_failed);
}

size_t fb_telemetry_sample(char* out, size_t capacity,
                           const fb_telemetry_header_t* header,
                           const fb_snapshot_t* value, bool fresh) {
    fb_packet_t p;
    if (!value || !begin(&p, header, 2, FB_SAMPLE_BYTES))
        return 0;
    put_u32(&p, value->cycle);
    put_u64(&p, value->release);
    put_u64(&p, value->start);
    put_u64(&p, value->end);
    put_u64(&p, value->sample_us);
    put_u64(&p, value->previous);
    put_counts(&p, value->raw_counts);
    for (unsigned i = 0; i < 4; ++i) {
        double speed = value->measured[i];
        if (!(speed >= -FLT_MAX && speed <= FLT_MAX))
            return 0;
        put_f32(&p, (float)speed);
    }
    put_u32(&p, value->commit_us);
    put_u32(&p, value->wakes);
    put_byte(&p, value->raw_valid);
    put_byte(&p, value->valid);
    put_byte(&p, value->boot);
    put_byte(&p, value->state);
    put_byte(&p, value->reason);
    put_u16(&p, sample_flags(value, fresh));
    put_byte(&p, value->failed_wheel);
    put_byte(&p, value->write_mask);
    put_byte(&p, value->fault_write_mask);
    put_byte(&p, value->off_failed_mask);
    put_byte(&p, value->write_failed_mask);
    for (unsigned i = 0; i < 4; ++i)
        put_u16(&p, (uint16_t)value->applied_ticks[i]);
    put_readings(&p, &value->sensors);
    return finish(&p, out, capacity);
}

size_t fb_telemetry_health(char* out, size_t capacity,
                           const fb_telemetry_header_t* header,
                           const fb_diag_health_t* value) {
    fb_packet_t p;
    if (!value || !begin(&p, header, 3, FB_HEALTH_BYTES))
        return 0;
    put_u32(&p, value->cycle);
    put_u32(&p, value->missed);
    put_u32(&p, value->worst_us);
    put_u64(&p, value->observations);
    put_u32(&p, value->p50_us);
    put_u32(&p, value->p95_us);
    put_u32(&p, value->p99_us);
    put_u32(&p, value->overrun);
    put_u32(&p, value->wake_us);
    put_u32(&p, value->span_us);
    put_u32(&p, value->compute_us);
    put_u32(&p, value->commit_peak_us);
    put_u32(&p, value->copy_us);
    put_u32(&p, value->off_failures);
    put_u32(&p, value->driver_off_failures);
    put_u32(&p, value->timing_faults);
    put_u32(&p, value->faults);
    put_u32(&p, value->events_dropped);
    put_u32(&p, value->samples_dropped);
    put_u32(&p, value->queue_peak);
    put_u32(&p, value->stack);
    put_u32(&p, value->service_stack);
    put_u32(&p, value->diag_stack);
    put_u32(&p, value->heap_min);
    put_u32(&p, value->largest);
    put_u32(&p, value->first_cycle);
    put_u32(&p, value->first_wakes);
    put_u64(&p, value->first_release);
    put_u64(&p, value->first_start);
    put_u64(&p, value->first_end);
    put_u64(&p, value->first_prior);
    put_u64(&p, value->first_done);
    put_u32(&p, (uint32_t)value->cause);
    put_u32(&p, (uint32_t)value->cleanup);
    put_u32(&p, (uint32_t)value->watchdog);
    put_counts(&p, value->first_counts);
    put_byte(&p, value->first_valid);
    put_byte(&p, value->first_reason);
    put_byte(&p, value->first_fault);
    return finish(&p, out, capacity);
}

size_t fb_telemetry_event(char* out, size_t capacity,
                          const fb_telemetry_header_t* header,
                          const fb_diag_event_t* value) {
    fb_packet_t p;
    if (!value || !begin(&p, header, 4, FB_EVENT_BYTES))
        return 0;
    put_u32(&p, value->event_seq);
    put_u64(&p, value->at_us);
    put_u32(&p, value->cycle);
    put_byte(&p, value->source);
    put_byte(&p, value->phase);
    put_byte(&p, value->mask);
    put_byte(&p, value->status);
    put_u32(&p, (uint32_t)value->error);
    put_u32(&p, value->related_seq);
    put_u64(&p, value->related_us);
    put_counts(&p, value->raw_counts);
    put_u32(&p, value->source_seq);
    put_u64(&p, value->source_us);
    put_axes(&p, value->accel_raw);
    put_axes(&p, value->gyro_raw);
    put_u32(&p, (uint32_t)value->adc_raw);
    put_u32(&p, (uint32_t)value->adc_mv);
    put_u32(&p, value->echo_us);
    put_byte(&p, value->echo_reason);
    return finish(&p, out, capacity);
}
