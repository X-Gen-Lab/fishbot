/**
 * \file            panel.h
 * \brief           Read-only presentation and bounded display transactions.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_PANEL_H
#define FISHBOT_PANEL_H

#include "fishbot/snapshot.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { FB_PANEL_W = 128, FB_PANEL_PAGES = 8 };
typedef enum {
    FB_PAGE_BOOT,
    FB_PAGE_DASH,
    FB_PAGE_WHEELS,
    FB_PAGE_SENSORS,
    FB_PAGE_ODOM,
    FB_PAGE_FAULT,
    FB_PAGE_SYSTEM,
    FB_PAGE_COUNT
} fb_page_t;

/* Short-lived projection. The renderer never retains the input address. */
typedef struct {
    const fb_snapshot_t* input;
    uint64_t now;
    bool fresh, odom;
    uint8_t imu, sonar, battery;
} fb_view_t;
typedef uint8_t fb_frame_t[FB_PANEL_PAGES][FB_PANEL_W];
typedef bool (*fb_panel_tx_t)(const uint8_t* bytes, unsigned size);
typedef struct {
    fb_frame_t image, sent;
    uint8_t known[FB_PANEL_PAGES];
    unsigned page, col, frames, transfers;
    bool active, started, busy, positioned;
    uint64_t sampled, changed;
    uint32_t priority;
    fb_page_t target;
} fb_panel_t;

/**
 * \brief           Derive freshness from monotonic microseconds, without I/O.
 * \param[in]       input: Immutable, live until drawing completes.
 * \param[in]       now: Monotonic microseconds including any queue age.
 * \return          View with separate control and sensor validity.
 */
fb_view_t fb_panel_view(const fb_snapshot_t* input, uint64_t now);

/**
 * \brief           Paint an entire 128 by 64 monochrome image synchronously.
 * \param[out]      frame: Eight writable rows of 128 vertical byte columns.
 * \param[in]       view: Borrowed projection with live input.
 * \param[in]       page: One of the seven defined layouts.
 * \note            No bus access. The runtime selects pages through update.
 */
void fb_panel_draw(fb_frame_t frame, const fb_view_t* view, fb_page_t page);

/**
 * \brief           Start blank after address probe, before the first frame.
 * \param[out]      p: Exclusive display storage owned by the sensing task.
 * \param[in]       tx: One synchronous transaction, no retained buffer.
 * \return          False leaves writes disabled until a fresh initialization.
 */
bool fb_panel_begin(fb_panel_t* p, fb_panel_tx_t tx);

/**
 * \brief           Select and draw a page. Never performs a bus transaction.
 * \param[in,out]   p: Sensing task display storage.
 * \param[in]       input: Value snapshot, borrowed for this call only.
 * \param[in]       now: Monotonic microseconds.
 * \return          True on redraw, including urgent in-flight replacement.
 */
bool fb_panel_update(fb_panel_t* p, const fb_snapshot_t* input, uint64_t now);

/**
 * \brief           Send at most one command or 16 image bytes synchronously.
 * \param[in,out]   p: Same exclusive state used for update.
 * \param[in]       tx: Consumes its borrowed buffer before returning.
 * \return          False permanently inhibits writes on this display session.
 */
bool fb_panel_step(fb_panel_t* p, fb_panel_tx_t tx);

/**
 * \brief           Probe, configure or transmit one bounded I2C transaction.
 * \param[in]       snapshot: Service-owned, borrowed for this call only.
 * \param[in]       deadline_us: Absolute end of service tick, in us.
 * \note            CPU0 service only, after IMU. Disables a failed screen
 *                  until reboot. Returns false once disabled.
 */
bool fb_panel_service(const fb_snapshot_t* snapshot, uint64_t deadline_us);

#ifdef __cplusplus
}
#endif
#endif
