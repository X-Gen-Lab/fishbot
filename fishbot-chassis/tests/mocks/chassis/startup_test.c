/**
 * \file startup_test.c
 * \brief Exercise real startup, service, controller, mailbox and publication.
 */
#define _POSIX_C_SOURCE 200809L
#include "chassis_internal.h"
#include "diagnostics_test.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "fishbot/panel.h"
#include "fishbot/sensing.h"
#include "mailbox.h"
#include "mock_sdk.h"
#include "profile.h"
#include "serial.h"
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
static bool s_in_diag, s_stream, s_exit, s_retry, s_overlap;
static uint64_t s_release, s_diag_start;
static unsigned s_diag_cost;
static pthread_key_t s_held;
static fb_off_observer_t s_observer;
static esp_timer_create_args_t s_timer;
static fb_drive_faults_t s_driver;

static void rendezvous(void);

/** \brief Each scenario runs in its own fresh process. */
static bool fail(const char* name) {
    return strcmp(s_case, name) == 0;
}

void fb_test_unlocked(void) {
    assert(pthread_getspecific(s_held) == NULL);
}

void fb_test_enter(portMUX_TYPE* lock) {
    fb_test_unlocked();
    assert(pthread_mutex_lock(lock) == 0);
    assert(pthread_setspecific(s_held, lock) == 0);
}

void fb_test_leave(portMUX_TYPE* lock) {
    assert(pthread_getspecific(s_held) == lock);
    assert(pthread_setspecific(s_held, NULL) == 0);
    assert(pthread_mutex_unlock(lock) == 0);
}

void fb_test_diagnostic_context(void) {
    fb_test_unlocked();
    assert(s_in_diag && !s_in_worker && !s_in_service);
}

void fb_test_log(const char* tag, const char* format, ...) {
    fb_test_unlocked();
    assert(!s_in_worker && tag && format);
    if (s_in_diag)
        fb_test_line(format);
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
    static const esp_app_desc_t s_app = {"1.1.0", "mock"};
    return &s_app;
}

void fb_drive_set_observer(fb_off_observer_t observer) {
    assert(observer && !s_observer && !s_board_open && !s_opens);
    s_observer = observer;
}

static bool off_failure(uint8_t phase, uint8_t mask, int32_t error) {
    ++s_driver.off_failures;
    s_driver.off_failed_mask |= mask;
    s_observer(phase, mask, error);
    return false;
}

bool fb_board_open(void) {
    assert(s_observer && !s_board_open && !s_opens && !s_init);
    ++s_board_open;
    if (fail("board"))
        return off_failure(FB_OFF_BOARD_OPEN, 4, -1);
    return true;
}

bool fb_board_close(void) {
    assert(!s_worker && !s_service && !s_board_close);
    if (s_opens)
        assert(s_closes && s_cleanup);
    ++s_board_close;
    if (fail("board-close"))
        return off_failure(FB_OFF_BOARD_CLOSE, 4, -2);
    return true;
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
        return off_failure(FB_OFF_DRIVE_CLOSE, 8, -3);
    }
    return true;
}

bool fb_drive_off(void* ctx) {
    fb_test_unlocked();
    assert(!ctx && s_in_worker);
    ++s_off;
    if (fail("publish-overlap") && s_off == 15) {
        /* Emulate a CPU0 reader right inside the extra shutdown. The new
         * cycle and fault counters are not committed yet. Even the last
         * complete, fresh and armed snapshot must now deny permission. */
        s_in_worker = false;
        fb_snapshot_t v;
        fb_diag_health_t h;
        assert(fb_chassis_read(&v));
        fb_chassis_health(&h, NULL, NULL);
        assert(v.cycle == 13 && h.cycle == v.cycle);
        assert(v.state == FB_ARMED && v.arm_epoch && v.deadline > s_now);
        assert(!v.permitted && h.observations == 13 && !h.first_fault);
        assert(!h.timing_faults && !h.overrun && !v.timing_failed);
        s_now += 7;
        s_overlap = true;
        s_in_worker = true;
    }
    if (fail("late-retry") && s_off == 2)
        s_now = 520000;
    if (fail("off") || (fail("retry") && s_off == 1) ||
        (fail("late-retry") && s_off >= 2) ||
        (fail("retries") && (s_samples == 21 || s_samples == 22)) ||
        (fail("overflow") && s_samples >= 21)) {
        s_retry = true;
        uint8_t mask = (fail("late-retry") && s_off == 3) ||
                               (fail("retries") && s_samples == 22)
                           ? 8u
                           : 2u;
        return off_failure(FB_OFF_CONTROL, mask, -1000 - (int32_t)s_samples);
    }
    if (s_retry) {
        s_retry = false;
        s_observer(FB_OFF_CONTROL, 0, 0);
    }
    return true;
}

fb_drive_faults_t fb_drive_faults(void) {
    fb_test_unlocked();
    assert(!s_in_service);
    return s_driver;
}

bool fb_serial_start(uint64_t boot_id) {
    /* No serial input in these startup cases. Exercise idle boot only. */
    if (fail("rx-start"))
        return false;
    if (boot_id)
        fb_chassis_session(boot_id);
    return true;
}

bool fb_drive_commit(unsigned socket, double duty, uint64_t arm_epoch,
                     uint64_t deadline_us) {
    (void)socket;
    (void)duty;
    (void)arm_epoch;
    (void)deadline_us;
    assert(false && "unsolicited output on a silent serial link");
    return false;
}

bool fb_drive_write(void* ctx, unsigned socket, double duty) {
    fb_test_unlocked();
    assert(!ctx && s_in_worker && socket < 4 && duty >= -1 && duty <= 1);
    assert(fail("session")); /* No writes in any device-profile scenario. */
    ++s_writes;
    if (s_writes == 2)
        fb_chassis_stop(false);
    return true;
}

void fb_drive_sample(fb_feedback_t* sample) {
    fb_test_unlocked();
    assert(s_in_worker && !s_closes);
    ++s_samples;
    sample->start = s_now;
    sample->end = s_now + 20;
    s_now += 30;
    sample->count[1] = 100;
    sample->valid = fail("partial") ? 13 : 15;
    if (s_stream) {
        sample->count[0] = fail("wrap") ? s_samples - 22u : 1000 + s_samples;
        sample->count[2] = 2000 + s_samples;
        sample->count[3] = 3000 + s_samples;
        if ((fail("retries") && s_samples == 21) ||
            (!strncmp(s_case, "missing", 7) && s_case[7] >= '0' &&
             s_case[7] <= '4' && s_samples == 21u + (s_case[7] - '0'))) {
            sample->count[1] = 0;
            sample->valid = 13;
        }
    }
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
        assert(handle);
        *handle = &s_service;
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
    fb_test_unlocked();
    assert(clear == pdTRUE && s_in_worker);
    if (!s_wakes++) {
        assert(wait == portMAX_DELAY && s_notifies == 1);
        return 1;
    }
    assert(wait == 15 && s_timer.callback);
    if (s_stream) {
        s_in_worker = false;
        rendezvous();
        rendezvous();
        if (s_exit)
            pthread_exit(NULL);
        s_in_worker = true;
        s_timer.callback(s_timer.arg);
        if (fail("backlog") && s_samples == 20) {
            s_timer.callback(s_timer.arg);
            return 2;
        }
        return 1;
    }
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
    assert(first.raw_valid == (fail("partial") ? 13u : 15u));
    assert(first.release == 500000 && first.start == 500000);
    assert(first.end == 500020 && first.wakes == 1);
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
    fb_test_unlocked();
    if (!s_in_worker) {
        fb_test_diagnostic_context();
        if ((uint64_t)esp_timer_get_time() == s_diag_start)
            assert(ms == 5);
        else
            assert(ms == 10 || (fail("slow-uart") && ms > 0 && ms < 10));
        if (s_stream)
            fb_test_block(ms * 1000);
        else
            s_diag_cost += ms * 1000;
        if (esp_timer_get_time() <
            (int64_t)(s_diag_start + (s_stream ? 3000000 : 1000000)))
            return;
        longjmp(s_yield, 1);
    }
    assert(ms == 10);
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
    return (int64_t)(s_now + s_service_cost + s_diag_cost);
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
    fb_test_unlocked();
    assert(!s_in_worker && (!s_in_service || !task));
    if (!task)
        return 333;
    assert(task == &s_worker || task == &s_service);
    return task == &s_worker ? 777 : 555;
}

unsigned heap_caps_get_minimum_free_size(int caps) {
    fb_test_unlocked();
    assert(caps == MALLOC_CAP_INTERNAL && !s_in_worker);
    return 12345;
}

unsigned heap_caps_get_largest_free_block(int caps) {
    fb_test_unlocked();
    assert(caps == MALLOC_CAP_INTERNAL && !s_in_worker);
    return 8765;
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
        } else if (i == 13 && !fail("publish-overlap")) {
            r.token = c.arm_epoch;
            assert(r.token);
            r.velocity.x = 0.1;
            fb_chassis_drive(&r);
        }
        fb_mailbox_t m;
        fb_mailbox_take(&m);
        uint64_t prior = c.previous;
        fb_control_step(&c, &f, &m, &a);
        if (i == 13 && fail("publish-overlap")) {
            assert(c.state == FB_ARMED && c.cycle == 14 && !s_writes);
            s_now += FB_PERIOD_US;
        }
        fb_chassis_publish(&c, &f, &f, &a, 1, 0, prior, FB_READY);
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
            if (!fail("session") && !fail("publish-overlap")) {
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
        if (i == 13 && fail("publish-overlap")) {
            s_in_worker = false;
            fb_diag_health_t h;
            fb_chassis_health(&h, NULL, NULL);
            assert(s_overlap && !view.permitted && !view.arm_epoch);
            assert(view.state == FB_FAULT && view.reason == FB_TIMING);
            assert(view.cycle == 14 && h.cycle == 14 && h.observations == 14);
            assert(h.first_fault && h.first_cycle == 14 && h.overrun == 1);
            assert(h.first_done == view.sample_us && h.first_done == 640007);
            assert(h.timing_faults == 1 && h.first_reason == FB_TIMING);
            return;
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
    /* Even a fault that cannot fit in the event queue must remain in the
     * health record. Its subsequent raw recovery must not replace it. */
    for (unsigned i = 0; i < FB_EVENT_CAPACITY; ++i)
        fb_chassis_record_off(i, FB_OFF_CONTROL, 1, -1);
    const fb_actuator_t a = {NULL, local_time, fb_mailbox_cancelled,
                             fb_drive_write, fb_drive_off};
    for (unsigned i = 0; i < 2; ++i) {
        fb_feedback_t f = {.release = s_now,
                           .start = s_now,
                           .end = s_now,
                           .valid = i ? 15 : 13};
        s_in_worker = true;
        fb_control_step(&c, &f, &(fb_mailbox_t){0}, &a);
        fb_chassis_publish(&c, &f, &f, &a, 1, UINT32_MAX, 0, FB_READY);
        s_in_worker = false;
        fb_snapshot_t view;
        assert(fb_chassis_read(&view) && view.cycle == UINT32_MAX);
        assert(view.missed == UINT32_MAX && view.reason == FB_BAD_SAMPLE);
        assert(view.failed_wheel == 2 && view.state == FB_FAULT);
        fb_diag_health_t h;
        fb_chassis_health(&h, NULL, NULL);
        assert(h.first_cycle == UINT32_MAX && h.first_valid == 13);
        assert(h.first_fault && h.first_reason == FB_BAD_SAMPLE);
        assert(h.first_start == 500000 && h.first_release == 500000);
        assert(h.first_end == 500000 && h.first_done == 500000);
        assert(h.missed == UINT32_MAX);
        assert(h.queue_peak == FB_EVENT_CAPACITY && h.events_dropped == i + 1);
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
        fb_chassis_publish(&c, &f, &f, &a, 1, 0, prior, FB_READY);
    }
    s_in_worker = false;
    fb_chassis_report(NULL);
    assert(s_histograms == 1 && c.timing_faults == 2);
    fb_diag_health_t h;
    fb_chassis_health(&h, NULL, NULL);
    assert(h.observations == 100 && h.overrun == 1);
    assert(h.p50_us == 100 && h.p95_us == 200 && h.p99_us == 300);
    assert(h.first_fault && h.first_cycle == 100 && h.first_wakes == 1);
    assert(h.first_valid == 15 && h.first_reason == FB_TIMING);
    assert(h.first_release == 1500000 && h.first_done == 1510000);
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
            assert(v.raw_counts[2] == 20000u - v.cycle);
            assert(v.raw_valid == 15 && v.wakes == 1);
            assert(v.pose.x == v.cycle && v.measured[3] == v.cycle);
            assert(v.sensors.imu_seq == v.sensors.sonar_seq);
            assert(v.sensors.imu_seq >= v.cycle);
            assert(v.sensors.adc_raw == (int32_t)v.sensors.imu_seq);
            previous = v.cycle;
        }
        rendezvous();
    }
    return NULL;
}

static void check_concurrency(void) {
    fb_controller_t c;
    fb_control_init(&c, &s_board_profile, 0);
    fb_feedback_t f = {
        .release = s_now, .start = s_now, .end = s_now, .valid = 15};
    pthread_t peer;
    assert(pthread_barrier_init(&s_phase, NULL, 2) == 0);
    assert(pthread_create(&peer, NULL, reader, NULL) == 0);
    for (unsigned i = 1; i <= 20000; ++i) {
        rendezvous();
        c.cycle = i;
        c.counts[1] = i;
        c.measured[3] = c.pose.x = i;
        fb_readings_t r = {.imu_seq = i, .sonar_seq = i, .adc_raw = (int32_t)i};
        fb_chassis_measurements(&r);
        f.count[2] = 20000u - i;
        fb_chassis_publish(&c, &f, &f, NULL, 1, 0, 0, FB_READY);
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

static void diagnostics(void) {
    s_in_diag = true;
    /* Late CPU0 startup plus the first 5 ms delay puts the stale
     * scenario exactly on a 50 ms slot and the 150 ms expiry edge.
     * The control worker continues to run throughout this delay. */
    if (s_stream && fail("stale"))
        fb_test_block(45000);
    s_diag_start = s_now;
    run(s_diag);
    s_in_diag = false;
    s_diag_cost = 0;
    fb_test_schedule(s_stream, s_worker != NULL);
}

/** \brief One complete CPU0 publication, no new IMU frame on bus error. */
static void publish_sensors(void) {
    static const uint8_t s_frame[] = {0, 1,    0xff, 0xfe, 1, 44,   0,
                                      0, 0xff, 0xfc, 0,    5, 0xff, 0xfa};
    bool error = fail("sensor") && s_samples == 21;
    bool lost = fail("sensor") && s_samples >= 21;
    fb_readings_t values = {.imu_us = s_now - 30 - (error ? FB_PERIOD_US : 0),
                            .battery_us = s_now - 30,
                            .sonar_us = s_now - 30,
                            .imu_seq = s_samples - lost,
                            .battery_seq = s_samples,
                            .sonar_seq = s_samples,
                            .imu_kind = FB_MPU6050,
                            .imu_status = error ? FB_BUS_ERROR : FB_SAMPLE_OK,
                            .adc_raw = 2123,
                            .adc_mv = 2020,
                            .echo_us = 2000,
                            .raw_valid = FB_RAW_ADC | FB_RAW_ADC_MV |
                                         FB_RAW_ECHO | FB_RAW_UNFILTERED,
                            .echo_reason = FB_ECHO_OK,
                            .voltage_v = 10.14f,
                            .unfiltered_v = 10.1404f};
    assert(fb_six_axis(FB_MPU6050, s_frame, sizeof s_frame, &values));
    if (error)
        values.raw_valid &= (uint8_t)~FB_RAW_IMU;
    if (fail("sensor") && s_samples == 31) {
        values.echo_reason = FB_ECHO_OUT_OF_RANGE;
        values.echo_us = 29000;
    }
    values.sonar_status = fb_echo_range(values.echo_us, &values.range_m);
    if (fail("sensor") && s_samples == 41) {
        values.battery_status = FB_OUT_OF_RANGE;
        values.adc_raw = 4095;
        values.adc_mv = 3100;
        values.unfiltered_v = 15.562f;
    }
    fb_chassis_measurements(&values);
}

/** \brief Run each due CPU1 release once, even during a stalled UART. */
void fb_test_block(unsigned us) {
    fb_test_diagnostic_context();
    assert(s_stream);
    uint64_t until = s_now + us;
    while (s_release <= until && !(fail("stale") && s_samples == 21)) {
        s_now = s_release;
        rendezvous();
        rendezvous();
        assert(s_now == s_release + 30 && s_now <= until);
        publish_sensors();
        s_release += FB_PERIOD_US;
        if (fail("backlog") && s_samples == 21)
            s_release += FB_PERIOD_US;
    }
    s_now = until;
}

static void* worker(void* unused) {
    s_in_worker = true;
    s_worker(unused);
    assert(false);
    return NULL;
}

/** \brief Interleave the real control and diagnostics tasks deterministically.
 *
 * CPU1 hands back control only at ulTaskNotifyTake. CPU0 yields at its RTOS
 * delay or simulated UART wait. A starved CPU1 must produce stale snapshots.
 */
static void check_stream(void) {
    s_stream = true;
    app_main();
    assert(s_worker && s_service && s_diag && s_observer);
    pthread_t peer;
    assert(pthread_barrier_init(&s_phase, NULL, 2) == 0);
    assert(pthread_create(&peer, NULL, worker, NULL) == 0);
    rendezvous();
    assert(s_samples == 1 && s_now == 500030);
    s_release = 510000;
    publish_sensors();
    diagnostics();
    s_exit = true;
    rendezvous();
    assert(pthread_join(peer, NULL) == 0);
    assert(pthread_barrier_destroy(&s_phase) == 0);
    assert(!s_writes && s_off == s_samples);
    fb_snapshot_t v;
    bool fresh = fb_chassis_read(&v);
    assert(!v.permitted && !v.physical_off_confirmed && !v.commissioned);
    assert(v.cycle == s_samples && fresh != fail("stale"));
    assert(s_samples == (fail("stale") ? 21u : fail("backlog") ? 300u : 301u));
    fb_diag_health_t h;
    fb_chassis_health(&h, &s_worker, &s_service);
    assert(h.cycle == v.cycle && h.missed == (unsigned)fail("backlog"));
    assert(h.stack == 777 && h.service_stack == 555 && h.diag_stack == 333);
    assert(h.heap_min == 12345 && h.largest == 8765);
    if (fail("overflow")) {
        assert(h.first_reason == FB_OFF_FAILED && h.first_cycle == 21);
        /* 281 off failures and one fault, 11 sent, 32 still queued. */
        assert(h.queue_peak == 32 && h.events_dropped == 239);
        assert(!v.disabled && h.off_failures == 281);
    } else {
        assert(h.events_dropped == 0);
        if (fail("retries") ||
            (!strncmp(s_case, "missing", 7) && !fail("missing-id"))) {
            unsigned offset =
                fail("retries") ? 0u : (unsigned)(s_case[7] - '0');
            assert(h.first_cycle == 21u + offset && h.first_valid == 13);
            assert(h.first_counts[0] == 1021u + offset && !h.first_counts[1]);
            assert(h.first_reason == FB_BAD_SAMPLE && v.failed_wheel == 2);
            assert(v.disabled && !v.off_failed && v.raw_valid == 15);
            assert(v.off_failures == (fail("retries") ? 2u : 0u));
            assert(v.off_failed_mask == (fail("retries") ? 10u : 0u));
        } else if (fail("backlog")) {
            assert(h.first_cycle == 21 && h.first_reason == FB_TIMING);
            assert(h.first_wakes == 2 && h.first_valid == 15);
        } else {
            assert(!h.first_fault && v.state == FB_IDLE);
            assert(v.raw_counts[1] == 100 && v.raw_valid == 15);
            assert(v.valid == (fresh ? 15u : 0u));
        }
    }
}

/** \brief Crossing a deadline during off retries twice on that same cycle. */
static void check_late_retry(void) {
    app_main();
    s_in_worker = true;
    run(s_worker);
    s_in_worker = false;
    assert(s_samples == 2 && s_off == 3 && !s_writes);
    fb_snapshot_t v;
    assert(fb_chassis_read(&v) && v.cycle == 2);
    assert(v.reason == FB_OFF_FAILED && v.state == FB_FAULT);
    assert(v.off_failed && !v.disabled && v.timing_failed);
    assert(v.off_failures == 2 && v.driver_off_failures == 2);
    assert(v.off_failed_mask == 10 && !v.physical_off_confirmed);
    fb_diag_event_t e;
    for (unsigned i = 1; i <= 2; ++i) {
        assert(fb_chassis_next_event(&e));
        assert(e.event_seq == i && e.source == FB_EVENT_OFF_FAILURE);
        assert(e.phase == FB_OFF_CONTROL && e.cycle == 2);
        assert(e.mask == (i == 1 ? 2 : 8) && e.error == -1002);
    }
    assert(fb_chassis_next_event(&e));
    assert(e.source == FB_EVENT_CONTROL && e.status == FB_OFF_FAILED);
    assert(e.error == (FB_EVENT_TIMING_FAILED | FB_EVENT_OFF_FAILED));
    assert(e.source_seq == 1 && e.source_us == 510000);
    assert(e.cycle == 2 && e.mask == 15 && !fb_chassis_next_event(&e));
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
        diagnostics();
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
    assert(v.raw_valid == (fail("partial") ? 13u : 15u));
    assert(v.end == v.start + 20 && v.raw_counts[1] == 100);
    if (fail("none")) {
        assert(v.release == 510000 && v.start == v.release && v.wakes == 1);
        assert(v.commit_valid && !v.commit_us);
        assert(v.previous == v.end && v.sample_us - v.release == 30);
    }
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
    assert(v.raw_counts[1] == 100 &&
           v.raw_valid == (fail("partial") ? 13u : 15u));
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
        fb_diag_event_t e;
        assert(fb_chassis_next_event(&e));
        assert(e.phase == FB_OFF_BOARD_OPEN &&
               e.source == FB_EVENT_OFF_FAILURE);
        assert(e.error == -1 && e.mask == 4 && !e.cycle);
        assert(!fb_chassis_next_event(&e));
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
        diagnostics();
    } else {
        assert(!s_closes && !s_board_close && s_worker);
        check_worker();
    }
}

static bool stream_case(void) {
    return fail("zero") || !strncmp(s_case, "missing", 7) || fail("stale") ||
           fail("backlog") || fail("retries") || fail("overflow") ||
           fail("wrap") || fail("sensor") || fail("slow-uart") ||
           fail("short-write") || fail("hash-init") || fail("hash-failed") ||
           fail("rx-start");
}

int main(int argc, char** argv) {
    assert(argc == 2 || (argc == 3 && !strcmp(argv[2], "--frames")));
    s_case = argv[1];
    assert(argc == 2 || stream_case());
    assert(pthread_key_create(&s_held, NULL) == 0);
    fb_test_output(s_case, argc == 3);
    if (stream_case())
        check_stream();
    else if (fail("event-ring") || fail("event-domains"))
        fb_test_off_events(fail("event-ring"));
    else if (fail("sensor-events"))
        fb_test_sensor_events();
    else if (fail("late-retry"))
        check_late_retry();
    else if (fail("mailbox"))
        check_mailbox();
    else if (fail("session") || fail("renew") || fail("withdraw") ||
             fail("emergency") || fail("publish-overlap"))
        check_session();
    else if (fail("race"))
        check_concurrency();
    else if (fail("cycle-saturated"))
        check_saturation();
    else if (fail("histogram"))
        check_histogram();
    else
        check_startup();
    fb_test_unlocked();
    assert(pthread_key_delete(s_held) == 0);
    if (argc == 2)
        printf("PASS chassis %s\n", s_case);
    return 0;
}
