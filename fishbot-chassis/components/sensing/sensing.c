/**
 * \file            sensing.c
 * \brief           Device-independent decoding and measurement quality.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/sensing.h"
#include <math.h>

/** \brief           Convert a big-endian pair without signed overflow. */
static int signed_word(uint8_t hi, uint8_t lo) {
    int v = 256 * (int)hi + lo;
    return v > 32767 ? v - 65536 : v;
}

bool fb_six_axis(fb_imu_kind_t kind, const uint8_t* frame, unsigned size,
                 fb_readings_t* out) {
    const float rad = 0.01745329252f;
    if (!frame || !out)
        return false;
    for (int i = 0; i < 3; ++i) {
        int k = 2 * i;
        if (kind == FB_MPU6050 && size == 14) {
            out->accel_raw[i] = signed_word(frame[k], frame[k + 1]);
            out->gyro_raw[i] = signed_word(frame[k + 8], frame[k + 9]);
            out->accel[i] = out->accel_raw[i] * (9.80665f / 16384);
            out->gyro[i] = out->gyro_raw[i] * (rad / 131);
        } else if (kind == FB_LSM6DS3TR_C && size == 12) {
            out->accel_raw[i] = signed_word(frame[k + 7], frame[k + 6]);
            out->gyro_raw[i] = signed_word(frame[k + 1], frame[k]);
            out->accel[i] = out->accel_raw[i] * (0.000061f * 9.80665f);
            out->gyro[i] = out->gyro_raw[i] * (0.00875f * rad);
        } else
            return false;
    }
    out->raw_valid |= FB_RAW_IMU;
    return true;
}

uint8_t fb_echo_range(uint32_t width_us, float* meters) {
    if (!meters)
        return FB_OUT_OF_RANGE;
    *meters = NAN;
    if (!width_us)
        return FB_NO_ECHO;
    float r = width_us * 0.0001715f;
    if (r < 0.02f || r > 4.0f)
        return FB_OUT_OF_RANGE;
    *meters = r;
    return FB_SAMPLE_OK;
}
