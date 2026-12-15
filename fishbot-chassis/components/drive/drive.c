/** \file drive.c
 *  \brief Four physical connectors, derived from FishBot's ESP-IDF port.
 */
#include "fishbot/drive.h"
#include "drive_internal.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "fishbot/board.h"
#include "fishbot/board_config.h"
#include "hal/mcpwm_ll.h"
#include "hal/pcnt_ll.h"
#include <limits.h>
#include <math.h>
#include <stddef.h>

/* IDF v6.1.1 publishes peripheral counts in its target-specific LL headers.
 * The driver never reads or writes peripheral registers directly. */
#if MCPWM_LL_GROUP_NUM < 2 || MCPWM_LL_TIMERS_PER_GROUP < 1 ||                 \
    MCPWM_LL_OPERATORS_PER_GROUP < 2 ||                                        \
    MCPWM_LL_GENERATORS_PER_OPERATOR < 2 ||                                    \
    MCPWM_LL_COMPARATORS_PER_OPERATOR < 1 || PCNT_LL_UNITS_PER_INST < 4 ||     \
    PCNT_LL_CHANS_PER_UNIT < 2 || INT_MAX != INT32_MAX
#error Insufficient PWM or quadrature resources, or unsupported PCNT width
#endif

enum { FB_PWM_PERIOD = FB_DUTY_TICKS, FB_LIMIT = 30000 };
typedef char fb_pwm_check_t[(FB_PWM_CLOCK_HZ == FB_PWM_PERIOD * FB_PWM_HZ &&
                             FB_PWM_HZ == 1000)
                                ? 1
                                : -1];

typedef struct {
    pcnt_unit_handle_t unit;
    pcnt_channel_handle_t input[2];
    mcpwm_oper_handle_t op;
    mcpwm_cmpr_handle_t compare;
    mcpwm_gen_handle_t gen[2];
    bool enabled, running;
    bool restore_gpio[2];
} fb_motor_t;

typedef struct {
    mcpwm_timer_handle_t timer;
    bool enabled, running;
} fb_group_t;

static fb_motor_t s_motors[FB_WHEEL_COUNT];
static fb_group_t s_groups[2];
static const int (*s_pins)[4];
static fb_drive_faults_t s_faults;
static bool s_live, s_interlocked;
static uint64_t s_epoch;
static bool s_epoch_active;
static fb_off_observer_t s_observer;
static bool s_pwm_retry, s_restore_retry;

void fb_drive_set_observer(fb_off_observer_t observer) {
    if (fb_board_set_off_observer(observer))
        s_observer = observer;
}

fb_drive_faults_t fb_drive_faults(void) {
    fb_board_off_history_t gpio = fb_board_off_history();
    fb_drive_faults_t result = s_faults;
    result.off_failed_mask |= gpio.failed_mask;
    if (gpio.failures > UINT32_MAX - result.off_failures)
        result.off_failures = UINT32_MAX;
    else
        result.off_failures += gpio.failures;
    return result;
}

/** \brief Group results by attempt, independently of earlier failed bits.
 *  A successful PWM sweep does not resolve a pending GPIO restore.
 */
static void record_off(uint8_t phase, unsigned failed, int first) {
    bool* retry = phase == FB_OFF_RESTORE ? &s_restore_retry : &s_pwm_retry;
    if (failed) {
        s_faults.off_failed_mask |= failed;
        if (s_faults.off_failures != UINT32_MAX)
            ++s_faults.off_failures;
    }
    if (s_observer && (failed || *retry))
        s_observer(phase, (uint8_t)failed, first);
    *retry = failed != 0;
}

/** \brief Attempt both inputs, even with a partially acquired connector. */
static int low(unsigned i) {
    fb_motor_t* motor = &s_motors[i];
    int first = ESP_OK;
    for (unsigned j = 0; j < 2; ++j) {
        if (motor->gen[j]) {
            int error = mcpwm_generator_set_force_level(motor->gen[j], 0, true);
            if (first == ESP_OK)
                first = error;
        }
    }
    if (first == ESP_OK)
        s_faults.applied_ticks[i] = 0;
    else
        s_interlocked = true;
    return first;
}

/** \brief A single leg held low is itself a shutdown attempt. */
static bool hold_low(unsigned i, unsigned leg, uint8_t phase) {
    int error = mcpwm_generator_set_force_level(s_motors[i].gen[leg], 0, true);
    if (error == ESP_OK)
        return true;
    record_off(phase, 1u << i, error);
    return false;
}

/** \brief Used during startup, teardown and control. No short circuit. */
static bool all_low(uint8_t phase) {
    s_epoch_active = false;
    unsigned failed = 0;
    int first = ESP_OK;
    for (unsigned i = 0; i < FB_WHEEL_COUNT; ++i) {
        int error = low(i);
        if (error != ESP_OK) {
            if (!failed)
                first = error;
            failed |= 1u << i;
        }
    }
    record_off(phase, failed, first);
    return failed == 0;
}

bool fb_drive_off(void* ctx) {
    (void)ctx;
    return all_low(FB_OFF_CONTROL) && s_live;
}

/** \brief The controller proves standstill. Require an intervening zero
 *  even at this boundary before switching active legs. Compare writes
 *  latch on the next timer empty. A force-low takes precedence immediately.
 */
static bool apply(unsigned i, double duty, uint64_t deadline_us) {
    fb_motor_t* motor = &s_motors[i];
    /* UP counts 0..499. Compare 500 has no falling edge at full scale. */
    unsigned ticks = (unsigned)(fabs(duty) * FB_DUTY_TICKS);
    if (!ticks) {
        int error = low(i);
        if (error == ESP_OK)
            return true;
        record_off(FB_OFF_WRITE, 1u << i, error);
        return false;
    }
    unsigned dir = duty < 0;
    int last = s_faults.applied_ticks[i];
    if (last && (last < 0) != dir)
        return false;
    if (!hold_low(i, 1 - dir, FB_OFF_WRITE) ||
        mcpwm_comparator_set_compare_value(motor->compare, ticks) != ESP_OK ||
        (deadline_us && (uint64_t)esp_timer_get_time() >= deadline_us) ||
        mcpwm_generator_set_force_level(motor->gen[dir], -1, true) != ESP_OK)
        return false;
    s_faults.applied_ticks[i] = (int16_t)(dir ? -(int)ticks : (int)ticks);
    return true;
}

/** \brief Failure retires the current permit and latches all outputs off. */
static bool reject(unsigned socket) {
    s_interlocked = true;
    if (socket < FB_WHEEL_COUNT)
        s_faults.write_failed_mask |= 1u << socket;
    /* A failed shutdown is recorded by all_low, independently of the
     * controller's mandatory follow-up shutdown. */
    (void)all_low(FB_OFF_FALLBACK);
    return false;
}

bool fb_drive_write(void* ctx, unsigned socket, double duty) {
    (void)ctx;
    if (s_live && !s_interlocked && socket < FB_WHEEL_COUNT && isfinite(duty) &&
        fabs(duty) <= 1 && fb_drive_accept_duty(duty) && apply(socket, duty, 0))
        return true;
    return reject(socket);
}

bool fb_drive_commit(unsigned socket, double duty, uint64_t arm_epoch,
                     uint64_t deadline_us) {
    if (duty == 0)
        return fb_drive_write(NULL, socket, duty);
    if (!s_live || s_interlocked || socket >= FB_WHEEL_COUNT ||
        !isfinite(duty) || fabs(duty) > 1 ||
        !fb_drive_commit_valid(arm_epoch, deadline_us, esp_timer_get_time()) ||
        (s_epoch_active ? arm_epoch != s_epoch : arm_epoch <= s_epoch))
        return reject(socket);
    s_epoch = arm_epoch;
    s_epoch_active = true;
    if (!apply(socket, duty, deadline_us) ||
        (uint64_t)esp_timer_get_time() >= deadline_us)
        return reject(socket);
    return true;
}

#define FB_CHECK(call)                                                         \
    do {                                                                       \
        if ((call) != ESP_OK)                                                  \
            return false;                                                      \
    } while (0)

/** \brief Count both edges of E1 and E2. No mechanical sign changes here. */
static bool open_encoder(fb_motor_t* motor, const int* pins) {
    pcnt_unit_config_t config = {.high_limit = FB_LIMIT,
                                 .low_limit = -FB_LIMIT,
                                 .flags.accum_count = true};
    FB_CHECK(pcnt_new_unit(&config, &motor->unit));
    FB_CHECK(pcnt_unit_add_watch_point(motor->unit, FB_LIMIT));
    FB_CHECK(pcnt_unit_add_watch_point(motor->unit, -FB_LIMIT));
    pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    FB_CHECK(pcnt_unit_set_glitch_filter(motor->unit, &filter));
    for (unsigned j = 0; j < 2; ++j) {
        pcnt_chan_config_t ch = {.edge_gpio_num = pins[2 + j],
                                 .level_gpio_num = pins[3 - j]};
        FB_CHECK(pcnt_new_channel(motor->unit, &ch, &motor->input[j]));
        FB_CHECK(pcnt_channel_set_edge_action(
            motor->input[j],
            j ? PCNT_CHANNEL_EDGE_ACTION_DECREASE
              : PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            j ? PCNT_CHANNEL_EDGE_ACTION_INCREASE
              : PCNT_CHANNEL_EDGE_ACTION_DECREASE));
        FB_CHECK(pcnt_channel_set_level_action(
            motor->input[j], PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP));
    }
    FB_CHECK(pcnt_unit_enable(motor->unit));
    motor->enabled = true;
    FB_CHECK(pcnt_unit_clear_count(motor->unit));
    FB_CHECK(pcnt_unit_start(motor->unit));
    motor->running = true;
    return true;
}

static bool open_pwm(unsigned i) {
    fb_motor_t* motor = &s_motors[i];
    mcpwm_operator_config_t op = {.group_id = (int)(i / 2)};
    FB_CHECK(mcpwm_new_operator(&op, &motor->op));
    FB_CHECK(mcpwm_operator_connect_timer(motor->op, s_groups[i / 2].timer));
    mcpwm_comparator_config_t cmp = {.flags.update_cmp_on_tez = true};
    FB_CHECK(mcpwm_new_comparator(motor->op, &cmp, &motor->compare));
    FB_CHECK(mcpwm_comparator_set_compare_value(motor->compare, 1));
    for (unsigned j = 0; j < 2; ++j) {
        mcpwm_generator_config_t cfg = {.gen_gpio_num = s_pins[i][j]};
        FB_CHECK(mcpwm_new_generator(motor->op, &cfg, &motor->gen[j]));
        if (!hold_low(i, j, FB_OFF_DRIVE_OPEN))
            return false;
        FB_CHECK(mcpwm_generator_set_action_on_timer_event(
            motor->gen[j],
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                         MCPWM_TIMER_EVENT_EMPTY,
                                         MCPWM_GEN_ACTION_HIGH)));
        FB_CHECK(mcpwm_generator_set_action_on_compare_event(
            motor->gen[j], MCPWM_GEN_COMPARE_EVENT_ACTION(
                               MCPWM_TIMER_DIRECTION_UP, motor->compare,
                               MCPWM_GEN_ACTION_LOW)));
    }
    return true;
}

static bool acquire(void) {
    for (int i = 0; i < 2; ++i) {
        mcpwm_timer_config_t timer = {.group_id = i,
                                      .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
                                      .resolution_hz = FB_PWM_CLOCK_HZ,
                                      .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
                                      .period_ticks = FB_PWM_PERIOD};
        FB_CHECK(mcpwm_new_timer(&timer, &s_groups[i].timer));
    }
    for (unsigned i = 0; i < FB_WHEEL_COUNT; ++i)
        if (!open_encoder(&s_motors[i], s_pins[i]) || !open_pwm(i))
            return false;
    if (!all_low(FB_OFF_DRIVE_OPEN))
        return false;
    for (unsigned i = 0; i < 2; ++i) {
        fb_group_t* group = &s_groups[i];
        FB_CHECK(mcpwm_timer_enable(group->timer));
        group->enabled = true;
        FB_CHECK(
            mcpwm_timer_start_stop(group->timer, MCPWM_TIMER_START_NO_STOP));
        group->running = true;
    }
    return true;
}

bool fb_drive_open(void) {
    if (s_pins)
        return false;
    s_pins = fb_board_claim_drive();
    if (!s_pins)
        return false;
    s_interlocked = false;
    if (acquire()) {
        s_live = true;
        fb_feedback_t probe = {0};
        fb_drive_sample(&probe);
        if (probe.valid == 15)
            return true;
    }
    /* Failed rollback retains the claim. Startup must also check close. */
    (void)fb_drive_close();
    return false;
}

static bool close_motor(unsigned i) {
    fb_motor_t* motor = &s_motors[i];
    for (int j = 1; j >= 0; --j) {
        if (motor->gen[j]) {
            FB_CHECK(mcpwm_del_generator(motor->gen[j]));
            motor->gen[j] = NULL;
            motor->restore_gpio[j] = true;
        }
        /* Generator deletion disables the pad. Restore the low GPIO latch
         * immediately, including on a retry after a direction failure. */
        if (motor->restore_gpio[j]) {
            int error = gpio_set_direction(s_pins[i][j], GPIO_MODE_OUTPUT);
            record_off(FB_OFF_RESTORE, error == ESP_OK ? 0 : 1u << i, error);
            if (error != ESP_OK)
                return false;
            motor->restore_gpio[j] = false;
        }
    }
    if (motor->compare)
        FB_CHECK(mcpwm_del_comparator(motor->compare));
    motor->compare = NULL;
    if (motor->op)
        FB_CHECK(mcpwm_del_operator(motor->op));
    motor->op = NULL;
    if (motor->running) {
        FB_CHECK(pcnt_unit_stop(motor->unit));
        motor->running = false;
    }
    if (motor->enabled) {
        FB_CHECK(pcnt_unit_disable(motor->unit));
        motor->enabled = false;
    }
    for (int j = 1; j >= 0; --j) {
        if (motor->input[j])
            FB_CHECK(pcnt_del_channel(motor->input[j]));
        motor->input[j] = NULL;
    }
    if (motor->unit)
        FB_CHECK(pcnt_del_unit(motor->unit));
    motor->unit = NULL;
    return true;
}

static bool unwind(void) {
    s_live = false;
    if (!s_pins)
        return true;
    if (!all_low(FB_OFF_DRIVE_CLOSE))
        return false;
    for (int i = 1; i >= 0; --i) {
        fb_group_t* group = &s_groups[i];
        if (group->running) {
            FB_CHECK(
                mcpwm_timer_start_stop(group->timer, MCPWM_TIMER_STOP_EMPTY));
            /* Stop takes effect at timer empty. Allow two periods, only
             * during startup rollback, never in the control task. */
            esp_rom_delay_us(2000000u / FB_PWM_HZ);
            group->running = false;
        }
        if (group->enabled) {
            FB_CHECK(mcpwm_timer_disable(group->timer));
            group->enabled = false;
        }
    }
    for (int i = FB_WHEEL_COUNT - 1; i >= 0; --i)
        if (!close_motor((unsigned)i))
            return false;
    for (int i = 1; i >= 0; --i) {
        if (s_groups[i].timer)
            FB_CHECK(mcpwm_del_timer(s_groups[i].timer));
        s_groups[i].timer = NULL;
    }
    if (!fb_board_release_drive())
        return false;
    s_pins = NULL;
    return true;
}

bool fb_drive_close(void) {
    if (unwind())
        return true;
    s_faults.cleanup_failed = true;
    return false;
}

void fb_drive_sample(fb_feedback_t* sample) {
    if (!sample)
        return;
    sample->start = (uint64_t)esp_timer_get_time();
    sample->valid = 0;
    if (s_live) {
        for (unsigned i = 0; i < FB_WHEEL_COUNT; ++i) {
            int count = 0;
            if (pcnt_unit_get_count(s_motors[i].unit, &count) == ESP_OK) {
                /* C99 unsigned conversion is defined modulo 2^32. Control
                 * rejects ambiguous jumps and checks speed and sample span. */
                sample->count[i] = (uint32_t)count;
                sample->valid |= 1u << i;
            }
        }
    }
    sample->end = (uint64_t)esp_timer_get_time();
}
