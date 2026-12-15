/** \file mock_idf.h
 *  \brief Only the SDK surface used by Board and Drive.
 */
#ifndef FISHBOT_MOCK_DRIVE_IDF_H
#define FISHBOT_MOCK_DRIVE_IDF_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CONFIG_IDF_TARGET_ESP32S3         1
#define CONFIG_ESP_CONSOLE_UART_DEFAULT   1
#define CONFIG_ESP_CONSOLE_SECONDARY_NONE 1
#define MCPWM_LL_GROUP_NUM                2
#define MCPWM_LL_TIMERS_PER_GROUP         3
#define MCPWM_LL_OPERATORS_PER_GROUP      3
#define MCPWM_LL_COMPARATORS_PER_OPERATOR 2
#define MCPWM_LL_GENERATORS_PER_OPERATOR  2
#define PCNT_LL_UNITS_PER_INST            4
#define PCNT_LL_CHANS_PER_UNIT            2

enum {
    ESP_OK = 0,
    GPIO_MODE_OUTPUT,
    I2C_CLK_SRC_DEFAULT,
    I2C_ADDR_BIT_LEN_7,
    PCNT_CHANNEL_EDGE_ACTION_INCREASE,
    PCNT_CHANNEL_EDGE_ACTION_DECREASE,
    PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
    PCNT_CHANNEL_LEVEL_ACTION_KEEP,
    MCPWM_TIMER_CLK_SRC_DEFAULT,
    MCPWM_TIMER_COUNT_MODE_UP,
    MCPWM_TIMER_START_NO_STOP,
    MCPWM_TIMER_STOP_EMPTY,
    MCPWM_TIMER_DIRECTION_UP,
    MCPWM_TIMER_EVENT_EMPTY,
    MCPWM_GEN_ACTION_HIGH,
    MCPWM_GEN_ACTION_LOW
};

enum { FB_FIRST_ERROR = -1, FB_SECOND_ERROR = 0x102 };

typedef struct {
    unsigned calls, fail_at, second_failure, owned;
    unsigned force_calls, release_calls, low_mask, enabled_outputs;
    unsigned output_refused, invalid_gpio;
    int counts[4], ticks[4], led;
    int64_t now;
} fb_mock_t;

extern fb_mock_t fb_mock;
void fb_mock_board_limits(void);
#define GPIO_IS_VALID_GPIO(pin)                                                \
    ((pin) > 0 && (pin) < 49 && (unsigned)(pin) != fb_mock.invalid_gpio)
#define GPIO_IS_VALID_OUTPUT_GPIO(pin)                                         \
    ((unsigned)(pin) != fb_mock.output_refused)

typedef struct fb_resource* fb_resource_t;
typedef fb_resource_t i2c_master_bus_handle_t, i2c_master_dev_handle_t;
typedef fb_resource_t pcnt_unit_handle_t, pcnt_channel_handle_t;
typedef fb_resource_t mcpwm_oper_handle_t, mcpwm_timer_handle_t;
typedef fb_resource_t mcpwm_cmpr_handle_t, mcpwm_gen_handle_t;
typedef struct {
    int i2c_port, sda_io_num, scl_io_num, clk_source, glitch_ignore_cnt;
    struct {
        bool enable_internal_pullup;
    } flags;
} i2c_master_bus_config_t;
typedef struct {
    int dev_addr_length, device_address, scl_speed_hz, scl_wait_us;
} i2c_device_config_t;
typedef struct {
    int high_limit, low_limit;
    struct {
        bool accum_count;
    } flags;
} pcnt_unit_config_t;
typedef struct {
    int max_glitch_ns;
} pcnt_glitch_filter_config_t;
typedef struct {
    int edge_gpio_num, level_gpio_num;
} pcnt_chan_config_t;
typedef struct {
    int group_id;
} mcpwm_operator_config_t;
typedef struct {
    struct {
        bool update_cmp_on_tez;
    } flags;
} mcpwm_comparator_config_t;
typedef struct {
    int gen_gpio_num;
} mcpwm_generator_config_t;
typedef struct {
    int group_id, clk_src, resolution_hz, count_mode, period_ticks;
} mcpwm_timer_config_t;
typedef struct {
    int direction, event, action;
    fb_resource_t cmp;
} fb_action_t;
#define MCPWM_GEN_TIMER_EVENT_ACTION(dir, event, action)                       \
    ((fb_action_t){dir, event, action, NULL})
#define MCPWM_GEN_COMPARE_EVENT_ACTION(dir, cmp, action)                       \
    ((fb_action_t){dir, 0, action, cmp})

int gpio_set_level(int pin, unsigned level);
int gpio_set_direction(int pin, int mode);
int64_t esp_timer_get_time(void);
void esp_rom_delay_us(unsigned us);
int i2c_new_master_bus(const i2c_master_bus_config_t* cfg, fb_resource_t* out);
int i2c_master_bus_add_device(fb_resource_t bus, const i2c_device_config_t* cfg,
                              fb_resource_t* out);
int i2c_master_probe(fb_resource_t bus, uint8_t address, int timeout);
int i2c_master_transmit(fb_resource_t dev, const uint8_t* tx, size_t size,
                        int timeout);
int i2c_master_transmit_receive(fb_resource_t dev, const uint8_t* tx,
                                size_t size, uint8_t* rx, size_t len,
                                int timeout);
int pcnt_new_unit(const pcnt_unit_config_t* cfg, fb_resource_t* out);
int pcnt_unit_add_watch_point(fb_resource_t h, int value);
int pcnt_unit_set_glitch_filter(fb_resource_t h,
                                const pcnt_glitch_filter_config_t* cfg);
int pcnt_new_channel(fb_resource_t h, const pcnt_chan_config_t* cfg,
                     fb_resource_t* out);
int pcnt_channel_set_edge_action(fb_resource_t h, int pos, int neg);
int pcnt_channel_set_level_action(fb_resource_t h, int high, int low);
int pcnt_unit_clear_count(fb_resource_t h);
int pcnt_unit_get_count(fb_resource_t h, int* count);
int mcpwm_new_timer(const mcpwm_timer_config_t* cfg, fb_resource_t* out);
int mcpwm_timer_start_stop(fb_resource_t timer, int cmd);
int mcpwm_new_operator(const mcpwm_operator_config_t* cfg, fb_resource_t* out);
int mcpwm_operator_connect_timer(fb_resource_t op, fb_resource_t timer);
int mcpwm_new_comparator(fb_resource_t op, const mcpwm_comparator_config_t* cfg,
                         fb_resource_t* out);
int mcpwm_comparator_set_compare_value(fb_resource_t h, unsigned ticks);
int mcpwm_new_generator(fb_resource_t op, const mcpwm_generator_config_t* cfg,
                        fb_resource_t* out);
int mcpwm_generator_set_force_level(fb_resource_t h, int level, bool hold);
int mcpwm_generator_set_action_on_timer_event(fb_resource_t gen,
                                              fb_action_t event);
int mcpwm_generator_set_action_on_compare_event(fb_resource_t gen,
                                                fb_action_t event);

enum { FB_BUS, FB_DEV, FB_UNIT, FB_CHANNEL, FB_TIMER, FB_OP, FB_CMP, FB_GEN };
enum { FB_NEW, FB_ENABLED, FB_RUNNING };
int fb_mock_state(fb_resource_t h, int kind, int from, int to);
int fb_mock_delete(fb_resource_t h, int kind);
#define pcnt_unit_enable(h)  fb_mock_state(h, FB_UNIT, FB_NEW, FB_ENABLED)
#define pcnt_unit_start(h)   fb_mock_state(h, FB_UNIT, FB_ENABLED, FB_RUNNING)
#define pcnt_unit_stop(h)    fb_mock_state(h, FB_UNIT, FB_RUNNING, FB_ENABLED)
#define pcnt_unit_disable(h) fb_mock_state(h, FB_UNIT, FB_ENABLED, FB_NEW)

#define mcpwm_timer_enable(h)  fb_mock_state(h, FB_TIMER, FB_NEW, FB_ENABLED)
#define mcpwm_timer_disable(h) fb_mock_state(h, FB_TIMER, FB_ENABLED, FB_NEW)

#define pcnt_del_unit(h)            fb_mock_delete(h, FB_UNIT)
#define pcnt_del_channel(h)         fb_mock_delete(h, FB_CHANNEL)
#define i2c_master_bus_rm_device(h) fb_mock_delete(h, FB_DEV)
#define i2c_del_master_bus(h)       fb_mock_delete(h, FB_BUS)
#define mcpwm_del_timer(h)          fb_mock_delete(h, FB_TIMER)
#define mcpwm_del_operator(h)       fb_mock_delete(h, FB_OP)
#define mcpwm_del_comparator(h)     fb_mock_delete(h, FB_CMP)
#define mcpwm_del_generator(h)      fb_mock_delete(h, FB_GEN)
#endif
