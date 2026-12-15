/**
 * \file serial_test.c
 * \brief Deterministic UART, mailbox, snapshot and controller integration.
 */
#include "chassis_internal.h"
#include "command.h"
#include "fishbot/drive.h"
#include "mailbox.h"
#include "mapping_profile.h"
#include "mock_sdk.h"
#include "profile.h"
#include "serial.h"
#include <setjmp.h>
#include <string.h>

static const uint64_t s_boot = UINT64_C(0x0102030405060708);
static fb_controller_t s_control;
static fb_snapshot_t s_view;
static uint64_t s_now;
static double s_duty[4];
static void (*s_receiver)(void*);
static const uint8_t* s_bytes;
static size_t s_remaining, s_fragment;
static jmp_buf s_empty;
static unsigned s_errors, s_yields;
static bool s_deleted;

void fb_test_enter(portMUX_TYPE* lock) {
    assert(!pthread_mutex_lock(lock));
}

void fb_test_leave(portMUX_TYPE* lock) {
    assert(!pthread_mutex_unlock(lock));
}

void fb_test_log(const char* tag, const char* format, ...) {
    assert(!strcmp(tag, "serial") && format);
    ++s_errors;
}

unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task) {
    (void)task;
    return 0;
}

unsigned heap_caps_get_minimum_free_size(int caps) {
    (void)caps;
    return 0;
}

unsigned heap_caps_get_largest_free_block(int caps) {
    (void)caps;
    return 0;
}

fb_drive_faults_t fb_drive_faults(void) {
    return (fb_drive_faults_t){0};
}

int64_t esp_timer_get_time(void) {
    return (int64_t)s_now;
}

esp_err_t uart_driver_install(int port, int rx, int tx, int queue_size,
                              void* queue, int flags) {
    assert(port == UART_NUM_0 && rx >= 2 * FB_CMD_BYTES && !tx);
    assert(!queue_size && !queue && !flags);
    return ESP_OK;
}

esp_err_t uart_driver_delete(int port) {
    (void)port;
    assert(false);
    return -1;
}

esp_err_t uart_flush_input(int port) {
    assert(port == UART_NUM_0 && !s_receiver);
    return ESP_OK;
}

int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, TaskHandle_t* handle,
                            int cpu) {
    assert(task && name && stack > 0 && !arg && priority > 0 && !handle);
    assert(!s_receiver && cpu == 0);
    s_receiver = task;
    return pdPASS;
}

void vTaskDelete(TaskHandle_t task) {
    assert(!task && !s_deleted);
    s_deleted = true;
}

void vTaskDelay(unsigned ticks) {
    assert(ticks == 1);
    ++s_yields;
}

int uart_read_bytes(int port, void* buffer, uint32_t length, TickType_t wait) {
    assert(port == UART_NUM_0 && length == 2 * FB_CMD_BYTES);
    assert(wait == 1);
    if (!s_bytes)
        return -1;
    if (!s_remaining)
        longjmp(s_empty, 1);
    size_t n = s_fragment < s_remaining ? s_fragment : s_remaining;
    assert(n && n <= length);
    memcpy(buffer, s_bytes, n);
    s_bytes += n;
    s_remaining -= n;
    return (int)n;
}

/** \brief Yield at a blocking read. No task stack or lock spans a pause. */
static void feed(const uint8_t* bytes, size_t count, size_t fragment) {
    assert(s_receiver && !s_deleted && bytes);
    s_bytes = bytes;
    s_remaining = count;
    s_fragment = fragment;
    if (!setjmp(s_empty)) {
        s_receiver(NULL);
        assert(false);
    }
    s_bytes = NULL;
}

static uint64_t clock_us(void* ctx) {
    (void)ctx;
    return s_now;
}

static bool apply(void* ctx, unsigned wheel, double duty) {
    (void)ctx;
    assert(wheel < 4 && duty >= -1 && duty <= 1);
    assert(s_control.state == FB_RUN && s_control.arm_epoch);
    assert(s_now < s_control.deadline && !fb_mailbox_cancelled(NULL));
    s_duty[wheel] = duty;
    return true;
}

static bool off(void* ctx) {
    (void)ctx;
    memset(s_duty, 0, sizeof s_duty);
    return true;
}

/** \brief Run the next release with four stationary encoder inputs. */
static void tick(unsigned n) {
    const fb_actuator_t actuator = {NULL, clock_us, fb_mailbox_cancelled, apply,
                                    off};
    while (n--) {
        uint64_t release = 1000000 + (uint64_t)s_control.cycle * FB_PERIOD_US;
        fb_feedback_t sample = {.release = release,
                                .start = release + 80,
                                .end = release + 130,
                                .valid = 15};
        s_now = sample.end + 50;
        uint64_t prior = s_control.previous;
        fb_mailbox_t commands;
        fb_mailbox_take(&commands);
        fb_control_step(&s_control, &sample, &commands, &actuator);
        fb_chassis_publish(&s_control, &sample, &sample, &actuator, 1, 0, prior,
                           FB_READY);
        assert(fb_chassis_read(&s_view));
        assert(s_view.local_control && !s_view.commissioned);
        if (s_view.state != FB_RUN) {
            assert(s_view.disabled);
            for (unsigned i = 0; i < 4; ++i)
                assert(s_duty[i] == 0);
        }
    }
}

static void put(uint8_t* bytes, uint64_t value, unsigned size) {
    for (unsigned i = 0; i < size; ++i)
        bytes[i] = (uint8_t)(value >> (8 * i));
}

/** \brief Construct the host wire layout independently of the decoder. */
static void encode(uint8_t* frame, uint8_t op, uint64_t echo, uint32_t seq) {
    memset(frame, 0, FB_CMD_BYTES);
    memcpy(frame, "FBV1", 4);
    put(frame + 4, s_boot, 8);
    put(frame + 12, echo, 8);
    put(frame + 20, seq, 4);
    frame[24] = op == FB_CMD_DRIVE ? 100 : 0;
    frame[30] = op;
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < 32; ++i) {
        crc ^= frame[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1) ? UINT32_C(0xedb88320) : 0);
    }
    put(frame + 32, ~crc, 4);
}

/** \brief Check the guard inclusively and retain the 2 s token boundary. */
static void idle_renewal(uint8_t* frame) {
    tick(1);
    uint64_t token = s_view.idle_token;
    assert(token && s_view.end == s_control.idle_since);
    tick(191);
    assert(s_view.end - s_control.idle_since == 1910000);
    assert(!s_view.arm_deferred && s_view.idle_token == token);
    tick(1);
    assert(s_view.end - s_control.idle_since == 1920000);
    assert(s_view.arm_deferred && s_view.idle_token == token);
    tick(7);
    assert(s_view.arm_deferred && s_view.idle_token == token);
    /* A late ARM still names the expiring token. Never carry it over. */
    encode(frame, FB_CMD_ARM, s_view.end, s_view.cycle);
    feed(frame, FB_CMD_BYTES, 1);
    tick(1);
    assert(s_view.state == FB_IDLE && s_view.idle_token != token);
    assert(s_view.arm_deferred && s_view.end == s_control.idle_since);
    tick(1);
    assert(s_view.state == FB_IDLE && !s_view.arm_deferred);
}

static void start_drive(uint8_t* frame) {
    tick(15);
    assert(s_view.state == FB_IDLE && !s_view.permitted && s_view.idle_token);
    encode(frame, FB_CMD_ARM, s_view.end, s_view.cycle);
    feed(frame, FB_CMD_BYTES - 1, 1);
    tick(1);
    assert(s_view.state == FB_IDLE);
    feed(frame + FB_CMD_BYTES - 1, 1, 1);
    tick(1);
    assert(s_view.state == FB_ARMED && s_view.permitted);
    assert(!s_view.after_grant && s_view.end <= s_control.armed_since);
    tick(1);
    assert(s_view.state == FB_ARMED && s_view.permitted);
    assert(s_view.after_grant && s_view.end > s_control.armed_since);
    uint64_t echo = s_view.end;
    encode(frame, FB_CMD_DRIVE, echo, s_view.cycle);
    feed(frame, FB_CMD_BYTES, 7);
    tick(2);
    assert(s_view.state == FB_RUN && s_view.permitted && !s_view.disabled);
    assert(!s_view.after_grant);
    assert(s_view.deadline == echo + FB_CMD_TTL_US);
    for (unsigned i = 0; i < 4; ++i)
        assert(s_duty[i] * s_control.cfg.motor_sign[i] > 0);
}

static void revoked(void) {
    assert(fb_mailbox_cancelled(NULL));
    assert(fb_chassis_read(&s_view) && !s_view.permitted);
    tick(1);
    assert(s_view.state == FB_STOP && s_view.reason == FB_REVOKED);
}

int main(void) {
    fb_calibration_t logical;
    assert(fb_map_calibration(&s_board_mapping, &s_board_profile, &logical));
    fb_control_init_local(&s_control, &logical, (uint32_t)(s_boot >> 32));
    assert(fb_serial_start(s_boot));

    uint8_t frames[2 * FB_CMD_BYTES];
    idle_renewal(frames);
    tick(15);
    encode(frames, FB_CMD_DRIVE, s_view.end, s_view.cycle);
    feed(frames, FB_CMD_BYTES, 3);
    revoked();

    /* An old STOP must still supersede a fresh queued DRIVE. */
    start_drive(frames);
    encode(frames, FB_CMD_DRIVE, s_view.end, s_view.cycle);
    encode(frames + FB_CMD_BYTES, FB_CMD_STOP, 0, 0);
    feed(frames, sizeof frames, sizeof frames);
    assert(s_yields == 1);
    revoked();

    start_drive(frames);
    encode(frames, FB_CMD_DRIVE, s_view.end, s_view.cycle);
    frames[32] ^= 1;
    feed(frames, FB_CMD_BYTES, 1);
    revoked();

    start_drive(frames);
    feed(frames, FB_CMD_BYTES, FB_CMD_BYTES);
    revoked();

    start_drive(frames);
    encode(frames, FB_CMD_DRIVE, s_now - FB_CMD_TTL_US, s_view.cycle);
    feed(frames, FB_CMD_BYTES, 5);
    revoked();

    /* A malformed prefix revokes the grant. The next ARM resynchronizes. */
    start_drive(frames);
    const uint8_t noise[] = {'F', 'B', 'X'};
    feed(noise, sizeof noise, 1);
    revoked();

    /* No RX error or STOP. Silence alone must drop all four outputs. */
    start_drive(frames);
    uint64_t deadline = s_view.end + FB_CMD_TTL_US;
    encode(frames, FB_CMD_DRIVE, s_view.end, s_view.cycle);
    tick(2);
    feed(frames, FB_CMD_BYTES, 4);
    tick(1);
    assert(s_view.state == FB_RUN && s_view.deadline == deadline);
    while (s_view.end + FB_PERIOD_US < deadline) {
        tick(1);
        assert(s_view.state == FB_RUN);
    }
    tick(1);
    assert(s_view.state == FB_STOP && s_view.reason == FB_EXPIRED);

    start_drive(frames);
    s_receiver(NULL);
    assert(s_deleted && s_errors == 1 && fb_mailbox_cancelled(NULL));
    tick(15);
    assert(s_view.state == FB_FAULT && s_view.reason == FB_ESTOP);
    return 0;
}
