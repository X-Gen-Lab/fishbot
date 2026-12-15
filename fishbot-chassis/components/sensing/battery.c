/** \file battery.c
 *  \brief Estimate divider input at 10 Hz without assuming a battery type.
 */
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "fishbot/board_config.h"
#include "sensing_internal.h"
#include "soc/sens_reg.h"
#include <math.h>
#include <stddef.h>

static adc_oneshot_unit_handle_t s_unit;
static adc_cali_handle_t s_cal;
static uint64_t s_next;
static float s_filtered;

bool fb_battery_close(void) {
    if (s_cal) {
        if (adc_cali_delete_scheme_curve_fitting(s_cal) != ESP_OK)
            return false;
        s_cal = NULL;
    }
    if (s_unit) {
        if (adc_oneshot_del_unit(s_unit) != ESP_OK)
            return false;
        s_unit = NULL;
    }
    return true;
}

bool fb_battery_open(void) {
    adc_unit_t unit;
    adc_channel_t channel;
    if (s_unit ||
        adc_oneshot_io_to_channel(FB_ADC_PIN, &unit, &channel) != ESP_OK ||
        unit != ADC_UNIT_2 || channel != ADC_CHANNEL_3)
        return false;
    const adc_oneshot_unit_init_cfg_t cfg = {.unit_id = unit};
    const adc_oneshot_chan_cfg_t chan = {.bitwidth = ADC_BITWIDTH_DEFAULT,
                                         .atten = ADC_ATTEN_DB_12};
    const adc_cali_curve_fitting_config_t cal = {.unit_id = unit,
                                                 .chan = channel,
                                                 .atten = chan.atten,
                                                 .bitwidth = chan.bitwidth};
    if (adc_oneshot_new_unit(&cfg, &s_unit) != ESP_OK)
        return false;
    /* S3 HAL waits for a conversion event. Never start it on an absent
     * SENS block. Only inspect SAR_DATE once power has been acquired. */
    uint32_t date = REG_GET_FIELD(SENS_SARDATE_REG, SENS_SAR_DATE);
    if (!date || date == SENS_SAR_DATE_V ||
        adc_oneshot_config_channel(s_unit, channel, &chan) != ESP_OK ||
        adc_cali_create_scheme_curve_fitting(&cal, &s_cal) != ESP_OK) {
        /* Retain any unreleased handle for the startup owner's close. */
        (void)fb_battery_close();
        return false;
    }
    s_next = 0;
    s_filtered = NAN;
    return true;
}

void fb_battery_poll(fb_readings_t* r, uint64_t now) {
    if (!s_cal || now < s_next)
        return;
    s_next = now + 100000;
    int raw, mv;
    r->battery_us = now;
    ++r->battery_seq;
    r->battery_status = FB_BUS_ERROR;
    r->raw_valid &= ~(FB_RAW_ADC | FB_RAW_ADC_MV | FB_RAW_UNFILTERED);
    r->adc_raw = r->adc_mv = 0;
    r->unfiltered_v = NAN;
    r->voltage_v = NAN;
    if (adc_oneshot_read(s_unit, ADC_CHANNEL_3, &raw) != ESP_OK) {
        s_filtered = NAN;
        return;
    }
    r->adc_raw = raw;
    r->raw_valid |= FB_RAW_ADC;
    if (adc_cali_raw_to_voltage(s_cal, raw, &mv) != ESP_OK) {
        s_filtered = NAN;
        return;
    }
    r->adc_mv = mv;
    r->raw_valid |= FB_RAW_ADC_MV;
    if (raw <= 0 || raw >= 4095 || mv <= 0 || mv > 3300) {
        r->battery_status = FB_OUT_OF_RANGE;
        s_filtered = NAN;
        return;
    }
    float estimate = (float)(mv * (FB_DIVIDER / 1000.0));
    r->unfiltered_v = estimate;
    r->raw_valid |= FB_RAW_UNFILTERED;
    s_filtered = isfinite(s_filtered)
                     ? s_filtered + 0.25f * (estimate - s_filtered)
                     : estimate;
    r->voltage_v = s_filtered;
    r->battery_status = FB_SAMPLE_OK;
}
