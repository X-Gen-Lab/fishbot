/**
 * \file diagnostics.c
 * \brief Bounded diagnostic workload, independent of the control clock.
 */
#include "diagnostics.h"
#include "chassis_internal.h"
#include "esp_app_desc.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "profile.h"
#include "psa/crypto.h"
#include "telemetry.h"
#include <stdio.h>
#include <string.h>

enum { FB_SLOT_US = 50000, FB_SLOTS = 20 };

/* Only the diagnostics task writes after startup. The large value copies
 * and line buffer do not consume the diagnostic task's 3072-byte stack. */
static fb_telemetry_identity_t s_identity;
static fb_telemetry_header_t s_header;
static char s_line[FB_TELEMETRY_CAPACITY];
static uint32_t s_lost_samples, s_lost_events;

void fb_chassis_identify(void) {
    const esp_app_desc_t* app = esp_app_get_description();
    s_identity = (fb_telemetry_identity_t){
        .git = FB_SOURCE_COMMIT,
        .config = FB_CONFIG_SHA256,
        .fw = app->version,
        .sdk = app->idf_ver,
        .board = "4WD V2",
        .period_us = FB_PERIOD_US,
        .commissioned = s_board_profile.commissioned,
    };
    /* Bound to this boot. Never publish the internal controller tokens. */
    uint64_t high = esp_random();
    s_header.boot_id = (high << 32) | esp_random();
    if (s_header.boot_id <= 1) {
        s_header.boot_id = 1;
        return;
    }

    /* Do the one-time SDK work on the startup stack. Never print the MAC. */
    uint8_t mac[6], digest[32];
    if (esp_efuse_mac_get_default(mac) != ESP_OK)
        return;
    unsigned any = 0, all = 255;
    for (unsigned i = 0; i < sizeof mac; ++i) {
        any |= mac[i];
        all &= mac[i];
    }
    if (!any || all == 255 || psa_crypto_init() != PSA_SUCCESS)
        return;
    size_t length = 0;
    if (psa_hash_compute(PSA_ALG_SHA_256, mac, sizeof mac, digest,
                         sizeof digest, &length) == PSA_SUCCESS &&
        length == sizeof digest)
        memcpy(s_identity.device_id, digest, sizeof s_identity.device_id);
}

uint64_t fb_chassis_link_id(void) {
    unsigned known = 0;
    for (unsigned i = 0; i < sizeof s_identity.device_id; ++i)
        known |= s_identity.device_id[i];
    return known && s_header.boot_id != 1 ? s_header.boot_id : 0;
}

static uint32_t add_losses(uint32_t count, uint64_t lost) {
    return lost > UINT32_MAX - count ? UINT32_MAX : count + (uint32_t)lost;
}

/* Timestamp after obtaining the value, before encoding or console I/O. */
static const fb_telemetry_header_t* next_header(void) {
    ++s_header.frame_seq;
    s_header.tx_us = esp_timer_get_time();
    return &s_header;
}

static bool send_line(size_t length) {
    return length && fwrite(s_line, 1, length, stdout) == length;
}

static void sample(void) {
    static fb_snapshot_t s_view;
    bool fresh = fb_chassis_read(&s_view);
    if (!s_view.cycle)
        return;
    if (!send_line(fb_telemetry_sample(s_line, sizeof s_line, next_header(),
                                       &s_view, fresh)))
        s_lost_samples = add_losses(s_lost_samples, 1);
}

/* One additional record at most per 50 ms slot. A lost identity or
 * health record is visible via frame_seq and repeated the next second. */
static void extra(unsigned slot, TaskHandle_t worker, TaskHandle_t service) {
    static fb_diag_health_t s_health;
    static fb_diag_event_t s_event;
    switch (slot) {
        case 0:
            if (!send_line(fb_telemetry_identity(s_line, sizeof s_line,
                                                 next_header(), &s_identity)))
                return;
            break;
        case 6:
            fb_chassis_health(&s_health, worker, service);
            s_health.samples_dropped = s_lost_samples;
            s_health.events_dropped =
                add_losses(s_health.events_dropped, s_lost_events);
            if (!send_line(fb_telemetry_health(s_line, sizeof s_line,
                                               next_header(), &s_health)))
                return;
            break;
        case 2:
        case 7:
        case 11:
        case 16:
            if (fb_chassis_next_event(&s_event) &&
                !send_line(fb_telemetry_event(s_line, sizeof s_line,
                                              next_header(), &s_event)))
                s_lost_events = add_losses(s_lost_events, 1);
            break;
        default:
            /* Text parts use slots 12, 13, 14, 15, 17 and 19. */
            fb_chassis_report_part(worker,
                                   slot < 16 ? slot - 12 : (slot - 9) / 2);
            break;
    }
}

void fb_chassis_diagnostics(TaskHandle_t worker, TaskHandle_t service,
                            bool serial_ready) {
    s_identity.mode = serial_ready && worker && service;
    static const uint8_t s_slots[] = {0,  2,  6,  7,  11, 12,
                                      13, 14, 15, 16, 17, 19};
    /* The worker starts just before diagnostics. Stagger the first slot
     * by half a control period to reduce overlap with encoder capture.
     * No synchronization with the worker is required or assumed. */
    uint64_t next = esp_timer_get_time() + FB_PERIOD_US / 2;
    uint64_t second = next;
    unsigned index = 0;
    for (;;) {
        uint64_t now = esp_timer_get_time();
        if (now < next) {
            unsigned ms = (unsigned)((next - now + 999) / 1000);
            vTaskDelay(pdMS_TO_TICKS(ms > 10 ? 10 : ms));
            continue;
        }
        /* Use absolute deadlines. Never replay expired sample slots.
         * Retain auxiliary order, even if output blocks mid-report. */
        uint64_t skipped = (now - next) / FB_SLOT_US;
        s_lost_samples = add_losses(s_lost_samples, skipped);
        next += (skipped + 1) * FB_SLOT_US;
        if (now >= second + s_slots[index] * FB_SLOT_US) {
            extra(s_slots[index], worker, service);
            if (++index == sizeof s_slots / sizeof s_slots[0]) {
                index = 0;
                uint64_t elapsed = (now - second) / (FB_SLOT_US * FB_SLOTS);
                second += (elapsed + 1) * (FB_SLOT_US * FB_SLOTS);
            }
        }
        sample();
    }
}
