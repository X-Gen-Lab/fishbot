/**
 * \file startup_test.c
 * \brief Exercise real startup, service, controller, mailbox and publication.
 */
#define _POSIX_C_SOURCE 200809L
#include "chassis_internal.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "fishbot/panel.h"
#include "fishbot/sensing.h"
#include "mailbox.h"
#include "mock_sdk.h"
#include "profile.h"
#include <setjmp.h>
#include <stdarg.h>
#include <string.h>

void app_main(void);

typedef void (*fb_task_t)(void*);
static fb_task_t s_worker, s_service, s_diag;
static const char* s_case;
static jmp_buf s_yield;
static uint64_t s_now = 500000;
static unsigned s_board_open, s_board_close, s_opens, s_closes;
static unsigned s_init, s_cleanup, s_ticks, s_polls, s_probe, s_tx, s_led;
static unsigned s_off, s_writes, s_logs, s_first_reports, s_clock_reports;
static unsigned s_service_cost, s_histograms;
static unsigned s_deletes, s_wakes, s_notifies, s_feeds, s_samples;
static bool s_in_worker, s_in_service, s_timer_leak_reported;
static esp_timer_create_args_t s_timer;
static fb_drive_faults_t s_driver;

/** \brief Each scenario runs in its own fresh process. */
static bool fail(const char* name) {
    return strcmp(s_case, name) == 0;
}

void fb_test_log(const char* tag, const char* format, ...) {
    assert(!s_in_worker && tag && format);
    ++s_logs;
    va_list args;
    va_start(args, format);
    if (strstr(format, "first=%u")) {
        if (fail("cycle-saturated"))
            assert(va_arg(args, unsigned) == UINT32_MAX);
        ++s_first_reports;
    }
    if (strstr(format, "clock failure=")) {
        assert(va_arg(args, int) < 0);
        s_timer_leak_reported = va_arg(args, int) < 0;
        assert((va_arg(args, int) < 0) == fail("watchdog-retry"));
        ++s_clock_reports;
    }
    if (fail("histogram") && strstr(format, "observations=")) {
        assert(va_arg(args, unsigned long long) == 100);
        assert(va_arg(args, unsigned) == 100);
        assert(va_arg(args, unsigned) == 200);
        assert(va_arg(args, unsigned) == 300);
        assert(va_arg(args, unsigned) == 1);
        ++s_histograms;
    }
    va_end(args);
}

const esp_app_desc_t* esp_app_get_description(void) {
    static const esp_app_desc_t s_app = {"test", "mock"};
    return &s_app;
}

bool fb_board_open(void) {
    assert(!s_board_open && !s_opens && !s_init);
    ++s_board_open;
    if (fail("board")) {
        s_driver.off_failed_mask |= 4u;
        ++s_driver.off_failures;
        return false;
    }
    return true;
}

bool fb_board_close(void) {
    assert(!s_worker && !s_service && !s_board_close);
    if (s_opens)
        assert(s_closes && s_cleanup);
    ++s_board_close;
    if (fail("board-close")) {
        s_driver.off_failed_mask |= 4u;
        ++s_driver.off_failures;
    }
    return !fail("board-close");
}

bool fb_drive_open(void) {
    assert(s_board_open == 1 && !s_opens);
    ++s_opens;
    return !fail("drive") && !fail("close") && !fail("combined") &&
           !fail("board-close");
}

bool fb_drive_close(void) {
    assert(!s_worker && !s_closes);
    ++s_closes;
    if (fail("close")) {
        s_driver.cleanup_failed = true;
        s_driver.off_failed_mask = 8;
        ++s_driver.off_failures;
        return false;
    }
    return true;
}

bool fb_drive_off(void* ctx) {
    assert(!ctx && s_in_worker);
    ++s_off;
    if (fail("off") || (fail("retry") && s_off == 1)) {
        ++s_driver.off_failures;
        s_driver.off_failed_mask = 2;
        return false;
    }
    return true;
}

fb_drive_faults_t fb_drive_faults(void) {
    assert(!s_in_service);
    return s_driver;
}

bool fb_drive_write(void* ctx, unsigned socket, double duty) {
    assert(!ctx && s_in_worker && socket < 4 && duty >= -1 && duty <= 1);
    assert(fail("session")); /* No writes in any device-profile scenario. */
    ++s_writes;
    if (s_writes == 2)
        fb_chassis_stop(false);
    return true;
}

void fb_drive_sample(fb_feedback_t* sample) {
    assert(s_in_worker && !s_closes);
    ++s_samples;
    sample->start = s_now;
    sample->end = s_now + 20;
    s_now += 30;
    sample->count[1] = 100;
    sample->valid = fail("partial") ? 13 : 15;
}

bool fb_sensors_open(void) {
    assert(s_opens && !s_init);
    ++s_init;
    return !fail("prepare");
}

bool fb_sensors_close(void) {
    assert(!s_service && s_init && !s_cleanup);
    ++s_cleanup;
    return !fail("cleanup");
}

void fb_sensors_step(fb_readings_t* out) {
    assert(s_in_service && !s_cleanup && s_polls == s_ticks);
    ++s_polls;
    if (fail("slow-sensors"))
        s_service_cost = 4001;
    *out = (fb_readings_t){
        .imu_us = s_now,
        .imu_seq = s_polls,
        .imu_status = fail("i2c") ? FB_NO_DEVICE : FB_SAMPLE_OK,
        .sonar_status = FB_NO_ECHO,
        .battery_status = fail("prepare") ? FB_BUS_ERROR : FB_SAMPLE_OK,
        .voltage_v = 12.5f,
        .battery_us = s_now};
}

bool fb_board_i2c_ready(void) {
    return !fail("i2c");
}

bool fb_board_led(bool high) {
    (void)high;
    assert(s_in_service && s_polls == s_led + 1);
    ++s_led;
    return !fail("gpio");
}

bool fb_board_probe(uint8_t address, unsigned timeout_ms) {
    assert(s_in_service && s_polls == 1 && !s_probe && !fail("i2c"));
    assert(address == 0x3c && timeout_ms == 5);
    ++s_probe;
    return !fail("probe");
}

bool fb_board_transfer(uint8_t address, const uint8_t* bytes, size_t count,
                       uint8_t* rx, size_t rx_len, unsigned timeout_ms) {
    assert(s_in_service && s_probe == 1 && s_polls > s_tx + 1);
    assert(address == 0x3c && timeout_ms == 5 && !rx && !rx_len);
    ++s_tx;
    if (s_tx == 1) {
        assert(count == 26 && bytes[0] == 0 && bytes[1] == 0xae);
        return !fail("init");
    }
    if (bytes[0] == 0x40) {
        assert(count == 17);
        return !fail("transfer");
    }
    assert(bytes[0] == 0 && (count == 2 || count == 4));
    return true;
}

int xTaskCreatePinnedToCore(fb_task_t task, const char* name, int stack,
                            void* arg, int priority, TaskHandle_t* handle,
                            int cpu) {
    assert(task && !arg && s_init);
    if (!strcmp(name, "service")) {
        assert(cpu == 0 && priority == 4 && stack == 6144 && !s_service);
        if (fail("sensors") || fail("cleanup") || fail("combined") ||
            fail("board-close"))
            return -1;
        s_service = task;
    } else if (!strcmp(name, "control")) {
        assert(cpu == 1 && priority == 18 && stack == 8192 && !s_worker);
        if (fail("worker"))
            return -1;
        s_worker = task;
        *handle = &s_worker;
    } else {
        assert(!strcmp(name, "diagnostics") && cpu == 0 && priority == 2);
        assert(!s_diag && stack == 3072);
        if (fail("diagnostics"))
            return -1;
        s_diag = task;
    }
    return pdPASS;
}

TaskHandle_t xTaskGetCurrentTaskHandle(void) {
    assert(s_in_worker);
    return &s_worker;
}

void xTaskNotifyGive(TaskHandle_t task) {
    assert(s_worker && task == &s_worker);
    ++s_notifies;
}

unsigned ulTaskNotifyTake(int clear, unsigned wait) {
    assert(clear == pdTRUE && s_in_worker);
    if (!s_wakes++) {
        assert(wait == portMAX_DELAY && s_notifies == 1);
        return 1;
    }
    assert(wait == 15 && s_timer.callback);
    if (fail("late-callback") && s_wakes >= 3 && s_wakes <= 4) {
        s_now = s_wakes == 3 ? 515500 : 520000;
        s_timer.callback(s_timer.arg);
        return 1;
    }
    if (s_wakes > 2)
        longjmp(s_yield, 1);
    fb_snapshot_t first;
    assert(fb_chassis_read(&first));
    assert(first.cycle == 1 && !first.valid && !first.odom_valid);
    assert(first.boot == FB_WORKER_READY && !first.permitted);
    s_now = 510000;
    if (fail("timeout") || fail("late-callback")) {
        s_now += 5000;
        return 0;
    }
    if (fail("delay"))
        s_now += 30000;
    s_timer.callback(s_timer.arg);
    if (fail("skipped")) {
        s_timer.callback(s_timer.arg);
        return 2;
    }
    return 1;
}

void vTaskDelay(unsigned ms) {
    assert(ms == (s_in_worker ? 10u : 1000u));
    if (s_in_worker && s_samples < 2) {
        s_now += 10000;
        return;
    }
    longjmp(s_yield, 1);
}

int xTaskDelayUntil(TickType_t* last, unsigned ms) {
    assert(s_in_service && ms == 10 && s_polls == s_ticks + 1);
    *last += ms;
    s_service_cost = 0;
    if (++s_ticks == 80)
        longjmp(s_yield, 1);
    return s_ticks != 8;
}

TickType_t xTaskGetTickCount(void) {
    return 10 * s_ticks;
}

int64_t esp_timer_get_time(void) {
    static int s_reads;
    if (s_in_worker && s_now >= 510030) {
        ++s_reads;
        if (fail("publish-late") && s_reads == 3)
            s_now = 520000;
        if (fail("late-rewind"))
            s_now = s_reads == 3 ? 520010 : s_reads > 3 ? 519900 : s_now;
        if (fail("copy-late") && s_reads == 5)
            s_now = 520001;
        if (fail("copy-rewind") && s_reads == 5)
            s_now = 510029;
    }
    return (int64_t)(s_now + s_service_cost);
}

esp_err_t esp_task_wdt_add(TaskHandle_t task) {
    assert(s_in_worker && !task && !s_timer.callback);
    return fail("wdt-add") ? -2 : ESP_OK;
}

esp_err_t esp_task_wdt_reset(void) {
    assert(s_in_worker && !fail("wdt-add"));
    ++s_feeds;
    return fail("wdt-reset") || fail("watchdog-retry") ? -3 : ESP_OK;
}

esp_err_t esp_timer_create(const esp_timer_create_args_t* args,
                           esp_timer_handle_t* timer) {
    assert(args->dispatch_method == ESP_TIMER_TASK);
    assert(args->skip_unhandled_events && args->arg == &s_worker);
    if (fail("timer-create"))
        return -1;
    s_timer = *args;
    *timer = &s_timer;
    return ESP_OK;
}

esp_err_t esp_timer_start_periodic_at(esp_timer_handle_t timer, uint64_t period,
                                      uint64_t release) {
    assert(timer == &s_timer && period == 10000 && release == 510000);
    assert(s_samples == 1);
    return fail("timer-start") || fail("timer-delete") || fail("watchdog-retry")
               ? -1
               : ESP_OK;
}

esp_err_t esp_timer_delete(esp_timer_handle_t timer) {
    assert(timer == &s_timer && !s_deletes);
    ++s_deletes;
    return fail("timer-delete") ? -1 : ESP_OK;
}

unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task) {
    assert(!s_in_worker && (s_in_service ? !task : task == &s_worker));
    return 1;
}

unsigned heap_caps_get_minimum_free_size(int caps) {
    assert(caps == MALLOC_CAP_INTERNAL && !s_in_worker);
    return 1;
}

unsigned heap_caps_get_largest_free_block(int caps) {
    return heap_caps_get_minimum_free_size(caps);
}

/** \brief Race an urgent stop with pending and already-consumed commands. */
static void check_mailbox(void) {
    fb_request_t r = {.session = 1, .token = 3, .seq = 4};
    fb_mailbox_t m;
    fb_chassis_session(1);
    fb_mailbox_take(&m);
    assert(m.revoke && m.session == 1);
    fb_chassis_enable(&r);
    fb_chassis_drive(&r);
    ++r.seq;
    fb_chassis_drive(&r);
    fb_mailbox_take(&m);
    assert(m.has_enable && m.has_drive && m.enable.seq == 4 &&
           m.drive.seq == 5);
    assert(!fb_mailbox_cancelled(NULL));
    fb_chassis_stop(false);
    fb_chassis_enable(&r);
    fb_chassis_drive(&r);
    assert(fb_mailbox_cancelled(NULL));
    fb_mailbox_take(&m);
    assert(m.revoke && !m.has_drive && !m.has_enable);
    for (int i = 0; i < 3; ++i) {
        fb_request_t changed = r;
        changed.seq += i != 0;
        changed.session += i == 1;
        changed.token += i == 2;
        fb_chassis_drive(&r);
        fb_chassis_drive(&changed);
        assert(fb_mailbox_cancelled(NULL));
        fb_mailbox_take(&m);
        assert(m.revoke);
    }
    fb_chassis_enable(&r);
    fb_chassis_enable(&r);
    fb_mailbox_take(&m);
    assert(!m.has_enable && m.revoke);
    fb_chassis_drive(&r);
    fb_chassis_session(0);
    fb_mailbox_take(&m);
    assert(!m.session && m.revoke && !m.has_drive);
    fb_chassis_session(0);
    fb_mailbox_take(&m);
    assert(!m.session && !m.revoke);
    fb_chassis_stop(false);
    fb_chassis_session(0);
    fb_mailbox_take(&m);
    assert(m.revoke);
    fb_chassis_session(1);
    fb_mailbox_take(&m);
    assert(m.revoke && !m.session);
    fb_chassis_stop(true);
    fb_chassis_session(2);
    fb_mailbox_take(&m);
    assert(m.emergency && m.session == 2 && m.revoke);
    fb_mailbox_take(&m);
    assert(m.emergency && !m.has_enable && !m.has_drive);
}

static uint64_t local_time(void* ctx) {
    assert(!ctx);
    return s_now;
}

/** \brief Inject synthetic signed calibration only in this host process. */
static void check_session(void) {
    fb_controller_t c;
    fb_calibration_t cfg = s_board_profile;
    cfg.commissioned = true;
    fb_control_init(&c, &cfg, 1);
    fb_chassis_session(1);
    const fb_actuator_t a = {NULL, local_time, fb_mailbox_cancelled,
                             fb_drive_write, fb_drive_off};
    s_in_worker = true;
    for (int i = 0; i <= 13; ++i) {
        fb_feedback_t f = {
            .release = s_now, .start = s_now, .end = s_now, .valid = 15};
        fb_request_t r = {.session = 1,
                          .seq = 1,
                          .received = s_now,
                          .deadline = s_now + 100000};
        if (i == 12) {
            r.token = c.idle_token;
            assert(r.token);
            fb_chassis_enable(&r);
        } else if (i == 13) {
            r.token = c.arm_epoch;
            assert(r.token);
            r.velocity.x = 0.1;
            fb_chassis_drive(&r);
        }
        fb_mailbox_t m;
        fb_mailbox_take(&m);
        uint64_t prior = c.previous;
        fb_control_step(&c, &f, &m, &a);
        fb_chassis_publish(&c, &f, &a, 1, 0, prior, FB_READY);
        fb_snapshot_t view;
        assert(fb_chassis_read(&view));
        if (i == 12)
            assert(view.state == FB_ARMED && view.permitted && !s_writes);
        if (i == 12) {
            fb_frame_t frame;
            fb_view_t display = fb_panel_view(&view, s_now);
            fb_panel_draw(frame, &display, FB_PAGE_DASH);
            s_in_worker = false;
            fb_chassis_report(NULL);
            s_in_worker = true;
            fb_snapshot_t after;
            assert(fb_chassis_read(&after) && after.permitted);
            assert(after.arm_epoch == view.arm_epoch);
            if (!fail("session")) {
                uint64_t epoch = fb_mailbox_epoch();
                assert(fb_mailbox_current(epoch));
                if (fail("renew"))
                    fb_chassis_session(2);
                else
                    fb_chassis_stop(fail("emergency"));
                assert(fb_chassis_read(&after) && !after.permitted);
                assert(!fb_mailbox_current(epoch));
                fb_mailbox_take(&m);
                assert(m.revoke && m.emergency == fail("emergency"));
                assert(fb_chassis_read(&after) && !after.permitted);
                assert(after.cycle == view.cycle && !fb_mailbox_current(epoch));
                assert(fb_mailbox_epoch() != epoch);
                return;
            }
        }
        if (i == 13) {
            assert(view.state == FB_STOP && !view.permitted && !view.arm_epoch);
            assert(view.reason == FB_REVOKED && s_writes == 2 && view.disabled);
            assert(view.write_mask == 3);
        }
        s_now += 10000;
    }
}

/** \brief Check that saturated cycle indices never erase the first fault. */
static void check_saturation(void) {
    fb_controller_t c;
    fb_control_init(&c, &s_board_profile, 0);
    c.cycle = UINT32_MAX - 1;
    const fb_actuator_t a = {NULL, local_time, fb_mailbox_cancelled,
                             fb_drive_write, fb_drive_off};
    for (unsigned i = 0; i < 2; ++i) {
        fb_feedback_t f = {.release = s_now,
                           .start = s_now,
                           .end = s_now,
                           .valid = i ? 15 : 13};
        s_in_worker = true;
        fb_control_step(&c, &f, &(fb_mailbox_t){0}, &a);
        fb_chassis_publish(&c, &f, &a, 1, UINT32_MAX, 0, FB_READY);
        s_in_worker = false;
        fb_snapshot_t view;
        assert(fb_chassis_read(&view) && view.cycle == UINT32_MAX);
        assert(view.missed == UINT32_MAX && view.reason == FB_BAD_SAMPLE);
        assert(view.failed_wheel == 2 && view.state == FB_FAULT);
        fb_chassis_report(NULL);
        assert(s_first_reports == i + 1);
        s_now += 10000;
    }
}

/** \brief Observe bucket edges, a deadline equality and an invalid clock. */
static void check_histogram(void) {
    fb_controller_t c;
    fb_control_init(&c, &s_board_profile, 0);
    const fb_actuator_t a = {NULL, local_time, fb_mailbox_cancelled,
                             fb_drive_write, fb_drive_off};
    s_in_worker = true;
    for (unsigned i = 1; i <= 101; ++i) {
        uint64_t release = 500000 + i * 10000;
        fb_feedback_t f = {
            .release = release, .start = release, .end = release, .valid = 15};
        s_now = release + (i <= 50   ? 99
                           : i <= 95 ? 100
                           : i <= 99 ? 200
                                     : 10000);
        if (i == 101)
            s_now = release - 1;
        uint64_t prior = c.previous;
        fb_control_step(&c, &f, &(fb_mailbox_t){0}, &a);
        fb_chassis_publish(&c, &f, &a, 1, 0, prior, FB_READY);
    }
    s_in_worker = false;
    fb_chassis_report(NULL);
    assert(s_histograms == 1 && c.timing_faults == 2);
}

static pthread_barrier_t s_phase;

/** \brief Do not allow an entire run with a descheduled reader. */
static void rendezvous(void) {
    int result = pthread_barrier_wait(&s_phase);
    assert(result == 0 || result == PTHREAD_BARRIER_SERIAL_THREAD);
}

/** \brief Read from another thread while CPU1 alternates the slots. */
static void* reader(void* arg) {
    (void)arg;
    uint32_t previous = 0;
    for (unsigned i = 1; i <= 20000; ++i) {
        rendezvous();
        fb_snapshot_t v;
        bool fresh = fb_chassis_read(&v);
        assert(fresh || i == 1);
        if (fresh) {
            assert(v.cycle == i || v.cycle == i - 1);
            assert(v.cycle >= previous && v.counts[1] == v.cycle);
            assert(v.pose.x == v.cycle && v.measured[3] == v.cycle);
            assert(v.sensors.imu_seq == v.sensors.sonar_seq);
            assert(v.sensors.imu_seq >= v.cycle);
            previous = v.cycle;
        }
        rendezvous();
    }
    return NULL;
}

static void check_concurrency(void) {
    fb_controller_t c;
    fb_control_init(&c, &s_board_profile, 0);
    fb_feedback_t f = {.release = s_now, .start = s_now, .end = s_now};
    pthread_t peer;
    assert(pthread_barrier_init(&s_phase, NULL, 2) == 0);
    assert(pthread_create(&peer, NULL, reader, NULL) == 0);
    for (unsigned i = 1; i <= 20000; ++i) {
        rendezvous();
        c.cycle = i;
        c.counts[1] = i;
        c.measured[3] = c.pose.x = i;
        fb_readings_t r = {.imu_seq = i, .sonar_seq = i};
        fb_chassis_measurements(&r);
        fb_chassis_publish(&c, &f, NULL, 1, 0, 0, FB_READY);
        rendezvous();
    }
    assert(pthread_join(peer, NULL) == 0);
    assert(pthread_barrier_destroy(&s_phase) == 0);
    fb_snapshot_t last;
    assert(fb_chassis_read(&last) && last.cycle == 20000);
}

/** \brief Stop a task only at a real RTOS wait point. */
static void run(fb_task_t task) {
    if (!setjmp(s_yield)) {
        task(NULL);
        assert(false);
    }
}

static void check_service(void) {
    s_in_service = true;
    run(s_service);
    s_in_service = false;
    assert(s_ticks == 80 && s_led == s_ticks && s_polls == s_ticks);
    assert(s_probe == (unsigned)(!fail("i2c") && !fail("slow-sensors")));
    if (fail("probe") || fail("i2c") || fail("slow-sensors"))
        assert(!s_tx);
    else if (fail("init"))
        assert(s_tx == 1);
    else if (fail("transfer"))
        assert(s_tx == 3);
    else
        assert(s_tx >= 74);
    fb_readings_t values;
    fb_chassis_sensors(&values);
    assert(values.led_failed == fail("gpio"));
    assert(values.imu_status == (fail("i2c") ? FB_NO_DEVICE : FB_SAMPLE_OK));
    assert(values.battery_status ==
           (fail("prepare") ? FB_BUS_ERROR : FB_SAMPLE_OK));
}

/** \brief Check actual timer callbacks, safety records and age boundaries. */
static void check_worker(void) {
    fb_snapshot_t v;
    assert(!fb_chassis_read(&v));
    assert(v.boot == FB_WORKER_READY && !v.permitted);
    s_in_worker = true;
    run(s_worker);
    s_in_worker = false;
    if (s_diag)
        run(s_diag);
    assert(fb_chassis_read(&v));
    assert(v.sample_us == s_now && !v.commissioned && !v.write_mask);
    assert(!v.permitted && !s_writes && v.off_requested &&
           !v.physical_off_confirmed);
    assert(v.disabled != fail("off"));
    bool timer = fail("timer-create") || fail("timer-start") ||
                 fail("timer-delete") || fail("watchdog-retry");
    bool watchdog = fail("wdt-add") || fail("wdt-reset");
    bool timing = timer || watchdog || fail("late-callback") ||
                  fail("timeout") || fail("skipped") || fail("delay");
    assert(v.boot == (timer      ? FB_TIMER_FAILED
                      : watchdog ? FB_WDT_FAILED
                                 : FB_READY));
    bool publication = fail("publish-late") || fail("late-rewind") ||
                       fail("copy-late") || fail("copy-rewind");
    if (fail("late-callback")) {
        assert(s_samples == 4 && s_off == 4);
        assert(v.timing_faults == 2 && !v.timing_failed);
    } else {
        assert(s_samples == 2 && s_off == (publication ? 3u : 2u));
    }
    assert(v.off_failures == (fail("off") ? 2u : fail("retry") ? 1u : 0u));
    assert(v.driver_off_failures == v.off_failures);
    assert(v.off_failed_mask == (v.off_failures ? 2u : 0u));
    assert(v.off_failed == fail("off"));
    if (publication) {
        assert(v.timing_faults == 1 && v.timing_failed);
        assert(!v.odom_valid && !v.valid && !v.arm_epoch);
    }
    assert(s_deletes == (unsigned)(timer && !fail("timer-create")));
    assert(s_timer_leak_reported == fail("timer-delete"));
    assert(s_clock_reports == (unsigned)(timer || watchdog));
    assert(s_feeds == (fail("late-callback")  ? 3u
                       : fail("wdt-add")      ? 0u
                       : fail("timer-create") ? 2u
                                              : 1u));
    unsigned loss = fail("delay")                             ? 3u
                    : fail("timer-create") || fail("wdt-add") ? 2u
                    : timing                                  ? 1u
                                                              : 0u;
    assert(v.missed == (fail("wdt-reset") ? 0u : loss));
    if (publication) {
        assert(v.state == FB_FAULT && v.reason == FB_TIMING && v.disabled);
        assert(v.worst_us == (fail("late-rewind")    ? 10010u
                              : fail("copy-late")    ? 10001u
                              : fail("publish-late") ? 10000u
                                                     : 30u));
    } else if (timing || fail("partial") || fail("off") || fail("retry")) {
        assert(v.state == FB_FAULT && !v.valid);
        assert(v.reason == (timing            ? FB_TIMING
                            : fail("partial") ? FB_BAD_SAMPLE
                                              : FB_OFF_FAILED));
        if (fail("partial"))
            assert(v.failed_wheel == 2);
    } else {
        assert(v.state == FB_IDLE && v.valid == 15);
        assert(v.counts[1] == 100 && v.cycle == 2);
        v.counts[1] = 0;
        assert(fb_chassis_read(&v) && v.counts[1] == 100);
    }
    fb_drive_reason_t reason = v.reason;
    s_now += 149999;
    assert(fb_chassis_read(&v));
    if (s_service && !fail("i2c"))
        assert(v.sensors.imu_status == FB_STALE);
    ++s_now;
    assert(!fb_chassis_read(&v));
    assert(v.reason == reason && !v.valid && !v.odom_valid && !v.permitted);
    s_now = v.sample_us - 1;
    assert(!fb_chassis_read(&v));
}

static void check_startup(void) {
    app_main();
    app_main();
    assert(s_board_open == 1 && s_logs && !fb_chassis_read(NULL));
    if (fail("board")) {
        assert(s_board_close && !s_opens && !s_service && !s_worker && !s_diag);
        fb_snapshot_t v;
        assert(!fb_chassis_read(&v) && !v.permitted && !v.valid);
        assert(v.boot == FB_DRIVE_FAILED);
        assert(v.off_failed_mask == 4 && v.driver_off_failures == 1);
        return;
    }
    assert(s_opens == 1 && s_init == 1 &&
           s_notifies == (unsigned)(s_worker != NULL));
    assert((s_diag == NULL) == fail("diagnostics"));
    assert((s_service == NULL) == (fail("sensors") || fail("cleanup") ||
                                   fail("combined") || fail("board-close")));
    assert(s_cleanup == (unsigned)(!s_service));
    if (s_service)
        check_service();
    if (fail("drive") || fail("close") || fail("worker") || fail("combined") ||
        fail("board-close")) {
        assert(!s_worker && s_closes == 1);
        assert(s_board_close == (unsigned)(!s_service));
        fb_snapshot_t v;
        assert(!fb_chassis_read(&v));
        assert(v.boot == (fail("worker") ? FB_WORKER_FAILED : FB_DRIVE_FAILED));
        assert(!v.permitted && !v.valid);
        unsigned mask = fail("close") ? 8u : fail("board-close") ? 4u : 0u;
        assert(v.off_failed_mask == mask);
        assert(v.driver_off_failures == (unsigned)(mask != 0));
        run(s_diag);
    } else {
        assert(!s_closes && !s_board_close && s_worker);
        check_worker();
    }
}

int main(int argc, char** argv) {
    assert(argc == 2);
    s_case = argv[1];
    if (fail("mailbox"))
        check_mailbox();
    else if (fail("session") || fail("renew") || fail("withdraw") ||
             fail("emergency"))
        check_session();
    else if (fail("race"))
        check_concurrency();
    else if (fail("cycle-saturated"))
        check_saturation();
    else if (fail("histogram"))
        check_histogram();
    else
        check_startup();
    printf("PASS chassis %s\n", s_case);
    return 0;
}
