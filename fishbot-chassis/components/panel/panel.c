/**
 * \file            panel.c
 * \brief           Read-only presentation and bounded display transactions.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/panel.h"
#include <math.h>
#include <string.h>

fb_view_t fb_panel_view(const fb_snapshot_t* in, uint64_t now) {
    const fb_readings_t* r = &in->sensors;
    fb_view_t v = {.input = in, .now = now};
    v.fresh = fb_sample_status(FB_SAMPLE_OK, in->sample_us, now,
                               FB_SNAPSHOT_AGE_US) == FB_SAMPLE_OK;
    v.odom = v.fresh && in->odom_valid && isfinite(in->pose.x) &&
             isfinite(in->pose.y) && isfinite(in->pose.yaw) &&
             isfinite(in->twist.x) && isfinite(in->twist.y) &&
             isfinite(in->twist.yaw);
    v.imu = fb_sample_status(r->imu_status, r->imu_us, now, FB_IMU_AGE_US);
    v.sonar =
        fb_sample_status(r->sonar_status, r->sonar_us, now, FB_SONAR_AGE_US);
    v.battery = fb_sample_status(r->battery_status, r->battery_us, now,
                                 FB_BATTERY_AGE_US);
    if (v.battery == FB_SAMPLE_OK &&
        (!isfinite(r->voltage_v) || r->voltage_v < 0))
        v.battery = FB_OUT_OF_RANGE;
    if (v.imu == FB_SAMPLE_OK && !isfinite(r->gyro[2]))
        v.imu = FB_BUS_ERROR;
    if (v.sonar == FB_SAMPLE_OK &&
        (!isfinite(r->range_m) || r->range_m < .02f || r->range_m > 4.f))
        v.sonar = FB_OUT_OF_RANGE;
    return v;
}

/** \brief           Identify state edges that must preempt a partial frame. */
static uint32_t priority(const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;
    if (i->state == FB_FAULT || i->boot >= FB_DRIVE_FAILED)
        return 0x80000000u |
               (unsigned)(i->off_failures || i->driver_off_failures) << 24 |
               (unsigned)(i->timing_faults != 0) << 23 |
               (unsigned)i->reason << 8 | (unsigned)i->boot << 1 | i->disabled;
    return (unsigned)i->boot << 20 | (unsigned)i->state << 16 |
           (unsigned)v->fresh << 7 | (unsigned)i->disabled << 6 |
           (unsigned)i->permitted << 5 | (unsigned)i->commissioned << 4;
}

/** \brief           Rotate diagnostics only when the drive is inactive. */
static fb_page_t select_page(const fb_view_t* v, uint64_t elapsed) {
    const fb_snapshot_t* i = v->input;
    if (i->state == FB_FAULT || i->boot >= FB_DRIVE_FAILED)
        return FB_PAGE_FAULT;
    if (i->boot != FB_READY || (i->state == FB_BOOT && !i->cycle))
        return FB_PAGE_BOOT;
    if (!v->fresh || i->state != FB_IDLE || i->permitted || !i->disabled)
        return FB_PAGE_DASH;
    /* Use actual state edges as the anchor. Active driving never rotates. */
    static const fb_page_t s_pages[] = {
        FB_PAGE_DASH, FB_PAGE_DASH, FB_PAGE_WHEELS, FB_PAGE_SENSORS,
        FB_PAGE_DASH, FB_PAGE_ODOM, FB_PAGE_SYSTEM};
    return s_pages[(elapsed / 5000000u) % (sizeof s_pages / sizeof *s_pages)];
}

bool fb_panel_begin(fb_panel_t* p, fb_panel_tx_t tx) {
    /* Page addressing, SEG remap and descending COM. Blank until all pages
     * land. */
    static const uint8_t s_init[] = {0x00, 0xae, 0xd5, 0x80, 0xa8, 0x3f, 0xd3,
                                     0x00, 0x40, 0x8d, 0x14, 0x20, 0x02, 0xa1,
                                     0xc8, 0xda, 0x12, 0x81, 0x6f, 0xd9, 0xf1,
                                     0xdb, 0x40, 0xa4, 0xa6, 0x2e};
    memset(p, 0, sizeof *p);
    p->active = tx(s_init, sizeof s_init);
    p->transfers = 1;
    return p->active;
}

bool fb_panel_update(fb_panel_t* p, const fb_snapshot_t* in, uint64_t now) {
    if (!p->active)
        return false;
    fb_view_t v = fb_panel_view(in, now);
    uint32_t key = priority(&v);
    bool changed = key != p->priority || now < p->sampled || now < p->changed;
    if (changed) {
        p->changed = now;
        p->priority = key;
    }
    fb_page_t target = select_page(&v, now - p->changed);
    if (!p->started && target != FB_PAGE_FAULT) {
        if (p->busy)
            return false;
        target = FB_PAGE_BOOT;
    }
    bool urgent = changed || target != p->target;
    if (!urgent && (p->busy || now - p->sampled < 125000))
        return false;
    p->sampled = now;
    p->target = target;
    fb_panel_draw(p->image, &v, target);
    p->page = p->col = 0;
    p->positioned = false;
    p->busy = true;
    return true;
}

/* A known bit describes exactly one successful 16-byte write, even when a
 * newer frame preempts a partially sent one. No unchanged block is resent. */

/** \brief           Require successful transfer of this exact block. */
static bool clean(const fb_panel_t* p) {
    return (p->known[p->page] & (1u << (p->col / 16))) &&
           !memcmp(&p->sent[p->page][p->col], &p->image[p->page][p->col], 16);
}

bool fb_panel_step(fb_panel_t* p, fb_panel_tx_t tx) {
    if (!p->active)
        return false;
    if (!p->busy)
        return true;
    while (p->page < 8) {
        if (p->col == 128) {
            p->page++;
            p->col = 0;
            p->positioned = false;
            continue;
        }
        if (!clean(p))
            break;
        p->positioned = false;
        p->col += 16;
    }
    if (p->page == 8) {
        if (!p->started) {
            const uint8_t on[] = {0, 0xaf};
            if (p->transfers != UINT32_MAX)
                ++p->transfers;
            if (!tx(on, sizeof on))
                goto fail;
            p->started = true;
        }
        p->busy = false;
        if (p->frames != UINT32_MAX)
            ++p->frames;
    } else if (!p->positioned) {
        const uint8_t cursor[] = {0, (uint8_t)(0xb0 + p->page),
                                  (uint8_t)(p->col & 15),
                                  (uint8_t)(0x10 + (p->col >> 4))};
        if (p->transfers != UINT32_MAX)
            ++p->transfers;
        if (!tx(cursor, sizeof cursor))
            goto fail;
        p->positioned = true;
    } else {
        uint8_t data[17] = {0x40};
        memcpy(data + 1, &p->image[p->page][p->col], 16);
        if (p->transfers != UINT32_MAX)
            ++p->transfers;
        if (!tx(data, sizeof data))
            goto fail;
        memcpy(&p->sent[p->page][p->col], data + 1, 16);
        p->known[p->page] |= (uint8_t)(1u << (p->col / 16));
        p->col += 16;
    }
    return true;
fail:
    p->active = p->busy = false;
    return false;
}
