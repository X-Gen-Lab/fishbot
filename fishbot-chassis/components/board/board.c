/** \file board.c
 *  \brief Own V2 routes, bridge startup levels and CPU0 service peripherals.
 */
#include "fishbot/board.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "fishbot/board_config.h"
#include "fishbot/types.h"
#include "sdkconfig.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3) ||                                     \
    !defined(CONFIG_ESP_CONSOLE_UART_DEFAULT) ||                               \
    !defined(CONFIG_ESP_CONSOLE_SECONDARY_NONE) ||                             \
    defined(CONFIG_USJ_ENABLE_USB_SERIAL_JTAG) ||                              \
    defined(CONFIG_ESP_CONSOLE_USB_CDC) ||                                     \
    defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED)
#error FishBot needs UART0 only. M3 owns the USB pins.
#endif

static const int s_motor[FB_WHEEL_COUNT][4] = FB_MOTOR_PINS;
static const uint8_t s_addresses[] = {0x68, 0x69, FB_IMU_ADDR, 0x6b,
                                      FB_OLED_ADDR};
enum { FB_DEVICE_COUNT = sizeof s_addresses / sizeof s_addresses[0] };
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_devices[FB_DEVICE_COUNT];
static bool s_open, s_drive, s_led, s_closing;
static fb_board_off_history_t s_off;
static fb_off_observer_t s_observer;
static bool s_retry;

bool fb_board_set_off_observer(fb_off_observer_t observer) {
    if (!observer || s_observer || s_open || s_closing)
        return false;
    s_observer = observer;
    return true;
}

/** \brief Check both GPIO capability and exclusive ownership before use. */
static bool reserve(uint64_t* pins, int pin, bool output) {
    if (!GPIO_IS_VALID_GPIO(pin) || (output && !GPIO_IS_VALID_OUTPUT_GPIO(pin)))
        return false;
    uint64_t mask = UINT64_C(1) << pin;
    if (*pins & mask)
        return false;
    *pins |= mask;
    return true;
}

static bool valid_routes(void) {
    uint64_t pins = 1; /* GPIO0 is reserved for boot. */
    for (unsigned i = 0; i < FB_WHEEL_COUNT; ++i)
        for (unsigned j = 0; j < 4; ++j)
            if (!reserve(&pins, s_motor[i][j], j < 2))
                return false;
    return reserve(&pins, FB_SDA_PIN, true) &&
           reserve(&pins, FB_SCL_PIN, true) &&
           reserve(&pins, FB_ADC_PIN, false) &&
           reserve(&pins, FB_TRIG_PIN, true) &&
           reserve(&pins, FB_ECHO_PIN, false) &&
           reserve(&pins, FB_LED_PIN, true) &&
           reserve(&pins, FB_UART_TX, true) &&
           reserve(&pins, FB_UART_RX, false);
}

/** \brief Preload the output latch before routing it to the pad. */
static int low(int pin) {
    int error = gpio_set_level(pin, 0);
    return error == ESP_OK ? gpio_set_direction(pin, GPIO_MODE_OUTPUT) : error;
}

static bool bridges_low(uint8_t phase) {
    unsigned failed = 0;
    int first = ESP_OK;
    for (unsigned i = 0; i < FB_WHEEL_COUNT; ++i) {
        for (unsigned j = 0; j < 2; ++j) {
            int error = low(s_motor[i][j]);
            if (error != ESP_OK) {
                if (!failed)
                    first = error;
                failed |= 1u << i;
            }
        }
    }
    s_off.failed_mask |= failed;
    if (failed && s_off.failures != UINT32_MAX)
        ++s_off.failures;
    if (s_observer && (failed || s_retry))
        s_observer(phase, (uint8_t)failed, first);
    s_retry = failed != 0;
    return failed == 0;
}

fb_board_off_history_t fb_board_off_history(void) {
    return s_off;
}

/** \brief Remove each device before its parent. Never lose a failed handle. */
static bool close_bus(void) {
    for (unsigned i = FB_DEVICE_COUNT; i > 0; --i) {
        i2c_master_dev_handle_t* dev = &s_devices[i - 1];
        if (*dev && i2c_master_bus_rm_device(*dev) != ESP_OK)
            return false;
        *dev = NULL;
    }
    if (s_bus && i2c_del_master_bus(s_bus) != ESP_OK)
        return false;
    s_bus = NULL;
    return true;
}

/** \brief Allocate all candidate addresses at startup, never while polling. */
static bool open_bus(void) {
    i2c_master_bus_config_t bus = {.i2c_port = 0,
                                   .sda_io_num = FB_SDA_PIN,
                                   .scl_io_num = FB_SCL_PIN,
                                   .clk_source = I2C_CLK_SRC_DEFAULT,
                                   .glitch_ignore_cnt = 7,
                                   .flags.enable_internal_pullup = true};
    if (i2c_new_master_bus(&bus, &s_bus) != ESP_OK)
        return false;
    for (unsigned i = 0; i < FB_DEVICE_COUNT; ++i) {
        i2c_device_config_t cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
                                   .device_address = s_addresses[i],
                                   .scl_speed_hz = FB_I2C_HZ,
                                   .scl_wait_us = 1000};
        if (i2c_master_bus_add_device(s_bus, &cfg, &s_devices[i]) != ESP_OK)
            return false;
    }
    return true;
}

bool fb_board_open(void) {
    if (s_open || s_closing || !valid_routes())
        return false;
    s_closing = true;
    if (!bridges_low(FB_OFF_BOARD_OPEN))
        return false;
    if (!open_bus() && !close_bus())
        return false;
    s_led = low(FB_LED_PIN) == ESP_OK;
    s_closing = false;
    s_open = true;
    return true;
}

bool fb_board_close(void) {
    if (s_drive)
        return false;
    if (!s_open && !s_closing)
        return true;
    s_open = false;
    s_closing = true;
    bool idle = bridges_low(FB_OFF_BOARD_CLOSE);
    if (s_led && gpio_set_level(FB_LED_PIN, 0) != ESP_OK)
        return false;
    s_led = false;
    if (!close_bus() || !idle)
        return false;
    s_closing = false;
    return true;
}

const int (*fb_board_claim_drive(void))[4] {
    if (!s_open || s_drive)
        return NULL;
    s_drive = true;
    return s_motor;
}

bool fb_board_release_drive(void) {
    if (!s_drive || !bridges_low(FB_OFF_BOARD_RELEASE))
        return false;
    s_drive = false;
    return true;
}

bool fb_board_i2c_ready(void) {
    return s_open && s_bus;
}

static i2c_master_dev_handle_t device(uint8_t address, unsigned timeout_ms) {
    if (fb_board_i2c_ready() && timeout_ms && timeout_ms <= 10)
        for (unsigned i = 0; i < FB_DEVICE_COUNT; ++i)
            if (address == s_addresses[i])
                return s_devices[i];
    return NULL;
}

bool fb_board_probe(uint8_t address, unsigned timeout_ms) {
    return device(address, timeout_ms) &&
           i2c_master_probe(s_bus, address, (int)timeout_ms) == ESP_OK;
}

bool fb_board_transfer(uint8_t address, const uint8_t* tx, size_t tx_len,
                       uint8_t* rx, size_t rx_len, unsigned timeout_ms) {
    i2c_master_dev_handle_t dev = device(address, timeout_ms);
    if (!dev || !tx || !tx_len || tx_len > 32 || rx_len > 16 ||
        (rx != NULL) != (rx_len != 0))
        return false;
    if (!rx_len)
        return i2c_master_transmit(dev, tx, tx_len, (int)timeout_ms) == ESP_OK;
    return i2c_master_transmit_receive(dev, tx, tx_len, rx, rx_len,
                                       (int)timeout_ms) == ESP_OK;
}

bool fb_board_led(bool on) {
    return s_open && s_led && gpio_set_level(FB_LED_PIN, on) == ESP_OK;
}
