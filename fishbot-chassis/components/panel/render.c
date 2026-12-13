/**
 * \file            render.c
 * \brief           Seven layouts for the 128 by 64 page-addressed display.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/panel.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const uint8_t s_font[][5] = {
    {62, 65, 65, 65, 62},  {0, 66, 127, 64, 0},   {98, 81, 73, 73, 70},
    {34, 65, 73, 73, 54},  {24, 20, 18, 127, 16}, {39, 69, 69, 69, 57},
    {60, 74, 73, 73, 48},  {1, 113, 9, 5, 3},     {54, 73, 73, 73, 54},
    {6, 73, 73, 41, 30},   {126, 9, 9, 9, 126},   {127, 73, 73, 73, 54},
    {62, 65, 65, 65, 34},  {127, 65, 65, 34, 28}, {127, 73, 73, 73, 65},
    {127, 9, 9, 9, 1},     {62, 65, 73, 73, 58},  {127, 8, 8, 8, 127},
    {0, 65, 127, 65, 0},   {32, 64, 65, 63, 1},   {127, 8, 20, 34, 65},
    {127, 64, 64, 64, 64}, {127, 2, 12, 2, 127},  {127, 4, 8, 16, 127},
    {62, 65, 65, 65, 62},  {127, 9, 9, 9, 6},     {62, 65, 81, 33, 94},
    {127, 9, 25, 41, 70},  {38, 73, 73, 73, 50},  {1, 1, 127, 1, 1},
    {63, 64, 64, 64, 63},  {31, 32, 64, 32, 31},  {127, 32, 24, 32, 127},
    {99, 20, 8, 20, 99},   {7, 8, 112, 8, 7},     {97, 81, 73, 69, 67},
    {0, 96, 96, 0, 0},     {8, 8, 8, 8, 8},       {0, 0, 0, 0, 0},
    {32, 16, 8, 4, 2},     {0, 54, 54, 0, 0},     {8, 8, 62, 8, 8},
    {0, 0, 95, 0, 0},      {0, 65, 34, 20, 8},    {0, 6, 1, 81, 14},
    {0, 8, 20, 34, 65}};

/** \brief           Invert a clipped pixel rectangle. */
static void box(fb_frame_t f, int x, int y, int w, int h) {
    for (int i = x; i < x + w && i < 128; i++)
        for (int j = y; j < y + h && j < 64; j++)
            if (i >= 0 && j >= 0)
                f[j / 8][i] ^= (uint8_t)(1u << (j % 8));
}

/** \brief           Draw a one-pixel outline. */
static void border(fb_frame_t f, int x, int y, int w, int h) {
    box(f, x, y, w, h);
    box(f, x + 1, y + 1, w - 2, h - 2);
}

/** \brief           Return the font index with a question-mark fallback. */
static unsigned glyph(char c) {
    if (c >= '0' && c <= '9')
        return (unsigned)(c - '0');
    if (c >= 'A' && c <= 'Z')
        return (unsigned)(c - 'A') + 10;
    static const char s_marks[] = ".- /:+!>?<";
    const char* p = strchr(s_marks, c);
    return p ? 36u + (unsigned)(p - s_marks) : 44u;
}

/** \brief           Measure the rendered pixel span without trailing space. */
static int width(const char* s, int scale) {
    int w = 0;
    for (; *s; s++)
        w += *s == '.' ? 3 : 6;
    return w ? scale * (w - 1) : 0;
}

/** \brief           Paint scaled glyphs with a compact decimal separator. */
static void type(fb_frame_t f, int x, int y, const char* s, int scale) {
    for (; *s; ++s) {
        const uint8_t* g = s_font[glyph(*s)];
        int n = *s == '.' ? 2 : 5;
        for (int a = 0; a < n; a++) {
            uint8_t bits = g[a + (n == 2)];
            for (int b = 0; b < 7; ++b)
                if (bits & (1u << b))
                    box(f, x + a * scale, y + b * scale, scale, scale);
        }
        x += (n + 1) * scale;
    }
}

/** \brief           Draw a single line at the base font size. */
static void text(fb_frame_t f, int x, int y, const char* s) {
    type(f, x, y, s, 1);
}

/** \brief           Align a label to the right content edge. */
static void right(fb_frame_t f, int y, const char* s) {
    text(f, 127 - width(s, 1), y, s);
}

/** \brief           Align a scaled label to the panel centre. */
static void center(fb_frame_t f, int y, const char* s, int scale) {
    type(f, (128 - width(s, scale)) / 2, y, s, scale);
}

/** \brief           Reserve a fixed row for the page and health tag. */
static void header(fb_frame_t f, const char* name, const char* tag) {
    text(f, 1, 1, name);
    right(f, 1, tag);
    box(f, 1, 10, 126, 1);
}

/** \brief           Invert one status strip with a centred label. */
static void stripe(fb_frame_t f, int y, const char* s) {
    box(f, 0, y, 128, 11);
    center(f, y + 2, s, 1);
}

/* Bounded fixed-point conversion avoids printf floating-point formatting. */

/** \brief           Format signed values and fit a bounded pixel column. */
static void number(fb_frame_t f, int x, int y, int space, double value,
                   int digits, int size) {
    char s[16] = "--";
    if (isfinite(value)) {
        unsigned unit = digits == 2 ? 100 : 10;
        if (fabs(value) > 9999.99)
            strcpy(s, "OVR");
        else {
            unsigned n = (unsigned)(fabs(value) * unit + .5);
            snprintf(s, sizeof s, "%s%u.%0*u", value < 0 && n ? "-" : "",
                     n / unit, digits, n % unit);
        }
    }
    if (width(s, 1) > space)
        strcpy(s, "OVR");
    while (size > 1 && width(s, size) > space)
        size--;
    type(f, x, y, s, size);
}

/** \brief           Translate a measurement quality code. */
static const char* health(uint8_t s) {
    static const char* const s_labels[] = {
        "OK", "MISSING", "BUS ERR", "NO ECHO", "RANGE", "STALE", "INIT"};
    return s < sizeof s_labels / sizeof *s_labels ? s_labels[s] : "UNKNOWN";
}

/** \brief           Describe software permission without claiming rest. */
static const char* permit(const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;
    if (!v->fresh)
        return "CTRL STALE";
    if (i->state == FB_STOP)
        return i->disabled ? "STOP / SW OFF" : "STOP / CHECK";
    if (!i->permitted)
        return i->disabled ? "NO PERMIT / SW OFF" : "NO PERMIT / CHECK";
    if (i->state == FB_ARMED)
        return i->disabled ? "ARMED / SW OFF" : "ARMED / CHECK";
    return i->state == FB_RUN && !i->disabled ? "RUN / PERMITTED"
                                              : "CHECK STATE";
}

/** \brief           Draw a top view with the forward axis pointing up. */
static void robot(fb_frame_t f, int x, int y, int h) {
    border(f, x - 12, y, 25, h);
    for (int k = -1; k <= 1; k += 2) {
        border(f, x + 16 * k - 2, y + 1, 5, h / 2 - 2);
        border(f, x + 16 * k - 2, y + h / 2 + 1, 5, h / 2 - 2);
    }
    box(f, x, y + 4, 1, h - 8);
    for (int j = 1; j <= 5; j++) {
        box(f, x - j, y + 4 + j, 1, 1);
        box(f, x + j, y + 4 + j, 1, 1);
    }
}

/** \brief           Display only the last completed startup milestone. */
static void boot(fb_frame_t f, const fb_view_t* v) {
    unsigned stage = v->input->boot;
    static const char* const s_stages[] = {"STARTING", "DRIVE INIT",
                                           "TASKS READY", "INIT COMPLETE"};
    if (stage > FB_READY)
        stage = 0;
    robot(f, 63, 1, 18);
    center(f, 22, "FISHBOT", 2);
    center(f, 39, "4WD / V2", 1);
    border(f, 15, 48, 98, 5);
    box(f, 17, 50, (int)(stage * 94 / 3), 1);
    center(f, 56, s_stages[stage], 1);
}

/** \brief           Give measured speed and permission visual priority. */
static void dash(fb_frame_t f, const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;
    header(f, "FISHBOT", "LOCAL");
    text(f, 1, 13, "LINEAR M/S");
    text(f, 74, 13, "RAD/S");
    box(f, 70, 13, 1, 29);
    number(f, 1, 22, 68, v->odom ? i->twist.x : NAN, 2, 3);
    number(f, 74, 24, 54, v->odom ? i->twist.yaw : NAN, 2, 2);
    stripe(f, 44, permit(v));
    text(f, 1, 56, "IMU");
    text(f, 25, 56, health(v->imu));
    text(f, 74, 56, v->sonar == FB_SAMPLE_OK ? "US+" : "US!");
    right(f, 56, i->commissioned ? "CAL" : "UNCAL");
}

static const char* const s_wheel[] = {"M1", "M2", "M3", "M4",
                                      "FL", "FR", "RL", "RR"};

/** \brief           Label connector order until mapping is verified. */
static void wheels(fb_frame_t f, const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;

    header(f, "CHASSIS", i->commissioned ? "WHEELS" : "PORTS");
    robot(f, 63, 17, 31);
    for (int k = 0; k < 4; k++) {
        int x = k % 2 ? 86 : 1, y = k < 2 ? 14 : 35;
        bool ok =
            v->fresh && (i->valid & (1u << k)) && isfinite(i->measured[k]);
        text(f, x, y, s_wheel[k + (i->commissioned ? 4 : 0)]);
        const char* status = i->failed_wheel == (unsigned)k + 1 ? "ERR"
                             : !ok                              ? "--"
                             : (i->write_mask & (1u << k))      ? "OUT"
                                                                : "ENC";
        text(f, x + 19, y, status);
        double speed = i->measured[k];
        text(f, x, y + 9, !ok ? "!" : speed > 0 ? "+" : speed < 0 ? "-" : " ");
        number(f, x + 7, y + 9, 34, ok ? fabs(speed) : NAN, 2, 1);
    }
    box(f, 1, 53, 126, 1);
    text(f, 1, 56, "M/S");
    right(f, 56, i->commissioned ? "CAL" : "UNCAL / PORTS");
}

/** \brief           Keep no echo, failure and missing data distinct. */
static void sense(fb_frame_t f, const fb_view_t* v) {
    const fb_readings_t* r = &v->input->sensors;
    bool ok = v->sonar == FB_SAMPLE_OK;
    header(f, "SONAR CM", health(v->sonar));
    number(f, 2, 14, 87, ok ? (double)r->range_m * 100 : NAN, 1, 3);
    /* Three expanding echo fronts and a transducer. */
    for (int a = 4; a <= 12; a += 4)
        for (int j = -a; j <= a; j++)
            box(f, 108 + j, 27 - a + j * j / (2 * a), 1, 1);
    border(f, 105, 29, 7, 6);
    for (int j = 0; j < 16; j++) {
        int x = 1 + 8 * j;
        if (ok && r->range_m * 4 > j)
            box(f, x, 39, 6, 5);
        else
            border(f, x, 39, 6, 5);
    }
    text(f, 1, 47, "IMU");
    right(f, 47, health(v->imu));

    text(f, 1, 56, "GYRO Z RAD/S");
    number(f, 80, 56, 47, v->imu == FB_SAMPLE_OK ? r->gyro[2] : NAN, 2, 1);
}

/** \brief           Display signed SI pose and velocity in fixed rows. */
static void odom(fb_frame_t f, const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;
    header(f, "ODOM",
           !v->odom ? (i->commissioned ? "INVALID" : "UNCAL / BAD")
                    : (i->commissioned ? "VALID" : "UNCAL"));
    static const char* const s_names[] = {"X M", "Y M", "YAW RAD", "VX M/S",
                                          "W RAD/S"};
    double data[] = {i->pose.x, i->pose.y, i->pose.yaw, i->twist.x,
                     i->twist.yaw};
    for (int k = 0; k < 5; k++) {
        text(f, 1, 14 + k * 10, s_names[k]);
        number(f, 66, 14 + k * 10, 61, v->odom ? data[k] : NAN, 2, 1);
    }
}

/** \brief           Keep the first fault and current output result visible. */
static void fault(fb_frame_t f, const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;
    static const char* const s_reason[] = {
        "UNKNOWN", "REVOKED",  "LINK LOST", "EXPIRED", "BAD CMD",
        "CONFIG",  "TIMING",   "SAMPLE",    "STALL",   "E STOP",
        "WRITE",   "OFF FAIL", "STOP TIME", "MATH"};
    unsigned code = i->reason;
    const char* name =
        code < sizeof s_reason / sizeof *s_reason ? s_reason[code] : "UNKNOWN";
    bool control = i->state == FB_FAULT;
    if (control && i->boot == FB_TIMER_FAILED && i->reason == FB_TIMING)
        name = "TIMER";
    if (control && i->boot == FB_WDT_FAILED && i->reason == FB_TIMING)
        name = "WATCHDOG";
    if (!control) {
        code = 100u + (unsigned)i->boot;
        name = i->boot == FB_WDT_FAILED     ? "WATCHDOG"
               : i->boot == FB_DRIVE_FAILED ? "DRIVER"
               : i->boot == FB_TIMER_FAILED ? "TIMER"
                                            : "WORKER";
    }
    char s[18];
    snprintf(s, sizeof s, "F%03u", code % 1000);
    box(f, 0, 0, 128, 14);
    text(f, 3, 3, "! FAULT");
    right(f, 3, control ? "LATCHED" : "STARTUP");
    center(f, 18, name, 2);
    text(f, 1, 36, s);
    text(f, 36, 36, control ? "CONTROL" : "STARTUP");
    if (i->failed_wheel > 0 && i->failed_wheel <= 4) {

        right(f, 36, s_wheel[i->failed_wheel - 1 + (i->commissioned ? 4 : 0)]);
    }
    text(f, 1, 46, i->disabled ? "NO PERMIT / SW OFF" : "NO PERMIT / CHECK");
    text(f, 1, 56,
         i->off_failures || i->driver_off_failures
             ? (i->timing_faults ? "OFF FAIL + TIMING" : "OFF FAIL RECORDED")
         : i->timing_faults ? "TIMING RECORDED"
                            : "CHECK DIAGNOSTICS");
}

/** \brief           Report source counters without adding polling. */
static void system_page(fb_frame_t f, const fb_view_t* v) {
    const fb_snapshot_t* i = v->input;
    char s[20];
    if (v->battery == FB_SAMPLE_OK) {
        header(f, "SYSTEM", "V EST");
        number(f, 58, 1, 34, i->sensors.voltage_v, 2, 1);
    } else {
        header(f, "SYSTEM", health(v->battery));
        text(f, 58, 1, "VIN");
    }
    text(f, 1, 14, "UP");
    snprintf(s, sizeof s, "%lu S", (unsigned long)(v->now / 1000000));
    right(f, 14, s);
    text(f, 1, 24, "CYCLE");
    snprintf(s, sizeof s, "%lu", (unsigned long)i->cycle);
    right(f, 24, s);
    text(f, 1, 34, "PEAK");
    snprintf(s, sizeof s, "%lu US", (unsigned long)i->worst_us);
    right(f, 34, s);
    text(f, 1, 44, "MISSED");
    snprintf(s, sizeof s, "%lu", (unsigned long)i->missed);
    right(f, 44, s);
    text(f, 1, 55, "IMU");
    text(f, 25, 55, health(v->imu));
    right(f, 55, i->sensors.led_failed ? "LED ERR" : "LED OK");
}

void fb_panel_draw(fb_frame_t f, const fb_view_t* v, fb_page_t page) {
    memset(f, 0, sizeof(fb_frame_t));
    switch (page) {
        case FB_PAGE_BOOT:
            boot(f, v);
            break;
        case FB_PAGE_WHEELS:
            wheels(f, v);
            break;
        case FB_PAGE_SENSORS:
            sense(f, v);
            break;
        case FB_PAGE_ODOM:
            odom(f, v);
            break;
        case FB_PAGE_FAULT:
            fault(f, v);
            break;
        case FB_PAGE_SYSTEM:
            system_page(f, v);
            break;
        default:
            dash(f, v);
            break;
    }
}
