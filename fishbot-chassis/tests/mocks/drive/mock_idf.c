/** \file mock_idf.c
 *  \brief Independent routing oracle and fallible resource state machine.
 */
#include "mock_idf.h"
#include <assert.h>
#include <string.h>

struct fb_resource {
    int kind, state;
    unsigned index, watches;
    bool valid;
};

fb_mock_t fb_mock;
static struct fb_resource s_handles[36];
static const int s_inputs[] = {4, 5, 15, 16, 8, 3, 46, 9};
static const int s_encoders[] = {6, 7, 17, 18, 20, 19, 10, 11};
static const int s_devices[] = {0x68, 0x69, 0x6a, 0x6b, 0x3c};
static bool s_latch_low[49];
static unsigned s_owned[8];

/** \brief Fail before a state change. A second failure can target rollback. */
static int fail(void) {
    ++fb_mock.calls;
    return fb_mock.calls == fb_mock.fail_at ||
           fb_mock.calls == fb_mock.second_failure;
}

/** \brief Distinguish the first SDK error from any later error in a group. */
static int attempt(void) {
    if (!fail())
        return ESP_OK;
    return fb_mock.calls == fb_mock.fail_at ? FB_FIRST_ERROR : FB_SECOND_ERROR;
}

static int allocate(int kind, fb_resource_t* out) {
    assert(out && !*out && fb_mock.owned < 36);
    if (fail())
        return 1;
    *out = &s_handles[fb_mock.owned++];
    **out = (struct fb_resource){
        .kind = kind, .index = s_owned[kind]++, .valid = true};
    return ESP_OK;
}

static void check(fb_resource_t h, int kind) {
    assert(h && h->valid && h->kind == kind);
}

int fb_mock_delete(fb_resource_t h, int kind) {
    check(h, kind);
    assert(fb_mock.owned && h == &s_handles[fb_mock.owned - 1]);
    assert(h->state == FB_NEW && s_owned[kind]);
    if (kind == FB_GEN)
        assert(!(fb_mock.enabled_outputs & (1u << h->index)));
    if (fail())
        return 1;
    --fb_mock.owned;
    --s_owned[kind];
    h->valid = false;
    return ESP_OK;
}

int fb_mock_state(fb_resource_t h, int kind, int from, int to) {
    check(h, kind);
    assert(h->state == from);
    if (fail())
        return 1;
    h->state = to;
    return ESP_OK;
}

int gpio_set_level(int pin, unsigned level) {
    assert(pin > 0 && pin <= 48 && (!level || pin == 48));
    int error = attempt();
    if (error)
        return error;
    s_latch_low[pin] = !level;
    if (pin == 48)
        fb_mock.led = (int)level;
    return ESP_OK;
}

int gpio_set_direction(int pin, int mode) {
    assert(pin > 0 && pin <= 48 && s_latch_low[pin]);
    assert(mode == GPIO_MODE_OUTPUT);
    return attempt();
}

int64_t esp_timer_get_time(void) {
    return fb_mock.now++;
}

void esp_rom_delay_us(unsigned us) {
    assert(us == 2000 && !fb_mock.enabled_outputs);
    fb_mock.now += us;
}

int i2c_new_master_bus(const i2c_master_bus_config_t* cfg, fb_resource_t* out) {
    for (unsigned i = 0; i < 8; ++i)
        assert(s_latch_low[s_inputs[i]]);
    assert(!s_owned[FB_BUS] && cfg->i2c_port == 0 && cfg->sda_io_num == 12 &&
           cfg->scl_io_num == 13 && cfg->clk_source == I2C_CLK_SRC_DEFAULT);
    return allocate(FB_BUS, out);
}

int i2c_master_bus_add_device(fb_resource_t bus, const i2c_device_config_t* cfg,
                              fb_resource_t* out) {
    check(bus, FB_BUS);
    assert(s_owned[FB_DEV] < 5 && cfg->dev_addr_length == I2C_ADDR_BIT_LEN_7);
    assert(cfg->device_address == s_devices[s_owned[FB_DEV]]);
    assert(cfg->scl_speed_hz == 100000 && cfg->scl_wait_us == 1000);
    return allocate(FB_DEV, out);
}

int i2c_master_probe(fb_resource_t bus, uint8_t address, int timeout) {
    check(bus, FB_BUS);
    assert(address == 0x3c && timeout == 5);
    return fail();
}

int i2c_master_transmit(fb_resource_t dev, const uint8_t* tx, size_t size,
                        int timeout) {
    check(dev, FB_DEV);
    assert(s_devices[dev->index] == 0x3c && tx[0] == 0x40 && size == 17);
    assert(timeout == 4);
    return fail();
}

int i2c_master_transmit_receive(fb_resource_t dev, const uint8_t* tx,
                                size_t size, uint8_t* rx, size_t len,
                                int timeout) {
    check(dev, FB_DEV);
    assert(s_devices[dev->index] == 0x6a && tx[0] == 0x22 && size == 1);
    assert(rx && len == 12 && timeout == 4);
    if (fail())
        return 1;
    memset(rx, 0x51, len);
    return ESP_OK;
}

int pcnt_new_unit(const pcnt_unit_config_t* cfg, fb_resource_t* out) {
    assert(s_owned[FB_UNIT] < 4 && cfg->flags.accum_count);
    assert(cfg->high_limit == 30000 && cfg->low_limit == -30000);
    return allocate(FB_UNIT, out);
}

int pcnt_unit_add_watch_point(fb_resource_t h, int value) {
    check(h, FB_UNIT);
    assert(value == 30000 || value == -30000);
    if (fail())
        return 1;
    h->watches |= value > 0 ? 1u : 2u;
    return ESP_OK;
}

int pcnt_unit_set_glitch_filter(fb_resource_t h,
                                const pcnt_glitch_filter_config_t* cfg) {
    check(h, FB_UNIT);
    assert(h->state == FB_NEW && cfg->max_glitch_ns == 1000);
    return fail();
}

int pcnt_new_channel(fb_resource_t h, const pcnt_chan_config_t* cfg,
                     fb_resource_t* out) {
    check(h, FB_UNIT);
    unsigned i = s_owned[FB_CHANNEL];
    assert(i < 8 && h->index == i / 2 && h->watches == 3);
    assert(cfg->edge_gpio_num == s_encoders[i] &&
           cfg->level_gpio_num == s_encoders[i ^ 1u]);
    return allocate(FB_CHANNEL, out);
}

int pcnt_channel_set_edge_action(fb_resource_t h, int pos, int neg) {
    check(h, FB_CHANNEL);
    bool second = h->index % 2;
    assert((second ? pos : neg) == PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    assert((second ? neg : pos) == PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    return fail();
}

int pcnt_channel_set_level_action(fb_resource_t h, int high, int low) {
    check(h, FB_CHANNEL);
    assert(high == PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    assert(low == PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    return fail();
}

int pcnt_unit_clear_count(fb_resource_t h) {
    check(h, FB_UNIT);
    assert(h->state == FB_ENABLED && h->watches == 3);
    return fail();
}

int pcnt_unit_get_count(fb_resource_t h, int* count) {
    check(h, FB_UNIT);
    assert(h->state == FB_RUNNING && count);
    if (fail())
        return 1;
    *count = fb_mock.counts[h->index];
    return ESP_OK;
}

int mcpwm_new_timer(const mcpwm_timer_config_t* cfg, fb_resource_t* out) {
    assert(s_owned[FB_TIMER] < 2 && cfg->group_id == (int)s_owned[FB_TIMER]);
    assert(cfg->period_ticks == 500 && cfg->resolution_hz == 500000);
    assert(cfg->count_mode == MCPWM_TIMER_COUNT_MODE_UP &&
           cfg->clk_src == MCPWM_TIMER_CLK_SRC_DEFAULT);
    return allocate(FB_TIMER, out);
}

int mcpwm_timer_start_stop(fb_resource_t timer, int cmd) {
    assert(cmd == MCPWM_TIMER_START_NO_STOP || cmd == MCPWM_TIMER_STOP_EMPTY);
    assert(!fb_mock.enabled_outputs && s_owned[FB_GEN] == 8);
    return cmd == MCPWM_TIMER_START_NO_STOP
               ? fb_mock_state(timer, FB_TIMER, FB_ENABLED, FB_RUNNING)
               : fb_mock_state(timer, FB_TIMER, FB_RUNNING, FB_ENABLED);
}

int mcpwm_new_operator(const mcpwm_operator_config_t* cfg, fb_resource_t* out) {
    assert(s_owned[FB_OP] < 4 && cfg->group_id == (int)s_owned[FB_OP] / 2);
    return allocate(FB_OP, out);
}

int mcpwm_operator_connect_timer(fb_resource_t op, fb_resource_t timer) {
    check(op, FB_OP);
    check(timer, FB_TIMER);
    assert(op->index / 2 == timer->index);
    return fail();
}

int mcpwm_new_comparator(fb_resource_t op, const mcpwm_comparator_config_t* cfg,
                         fb_resource_t* out) {
    check(op, FB_OP);
    assert(op->index == s_owned[FB_CMP] && cfg->flags.update_cmp_on_tez);
    return allocate(FB_CMP, out);
}

int mcpwm_comparator_set_compare_value(fb_resource_t h, unsigned ticks) {
    check(h, FB_CMP);
    assert(ticks > 0 && ticks <= 500);
    if (fail())
        return 1;
    fb_mock.ticks[h->index] = (int)ticks;
    return ESP_OK;
}

int mcpwm_new_generator(fb_resource_t op, const mcpwm_generator_config_t* cfg,
                        fb_resource_t* out) {
    check(op, FB_OP);
    unsigned i = s_owned[FB_GEN];
    assert(i < 8 && op->index == i / 2 && cfg->gen_gpio_num == s_inputs[i]);
    return allocate(FB_GEN, out);
}

int mcpwm_generator_set_force_level(fb_resource_t h, int level, bool hold) {
    check(h, FB_GEN);
    assert(hold && (level == 0 || level == -1));
    unsigned mask = 1u << h->index;
    if (!level) {
        ++fb_mock.force_calls;
        fb_mock.low_mask |= mask;
    } else {
        ++fb_mock.release_calls;
        assert(!(fb_mock.enabled_outputs & (1u << (h->index ^ 1u))));
    }
    int error = attempt();
    if (error)
        return error;
    if (level)
        fb_mock.enabled_outputs |= mask;
    else
        fb_mock.enabled_outputs &= ~mask;
    return ESP_OK;
}

int mcpwm_generator_set_action_on_timer_event(fb_resource_t gen,
                                              fb_action_t a) {
    check(gen, FB_GEN);
    assert(a.direction == MCPWM_TIMER_DIRECTION_UP &&
           a.event == MCPWM_TIMER_EVENT_EMPTY &&
           a.action == MCPWM_GEN_ACTION_HIGH);
    return fail();
}

int mcpwm_generator_set_action_on_compare_event(fb_resource_t gen,
                                                fb_action_t a) {
    check(gen, FB_GEN);
    check(a.cmp, FB_CMP);
    assert(a.direction == MCPWM_TIMER_DIRECTION_UP &&
           a.cmp->index == gen->index / 2 && a.action == MCPWM_GEN_ACTION_LOW);
    return fail();
}
