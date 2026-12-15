/** \file types.h
 *  \brief Fixed-size values shared by producers and read-only consumers.
 */
#ifndef FISHBOT_TYPES_H
#define FISHBOT_TYPES_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum {
    FB_WHEEL_COUNT = 4,
    FB_DUTY_TICKS = 500,
    FB_IMU_AGE_US = 50000,
    FB_SONAR_AGE_US = 250000,
    FB_BATTERY_AGE_US = 500000,
    FB_SNAPSHOT_AGE_US = 150000
};
typedef enum { FB_FL, FB_FR, FB_RL, FB_RR } fb_wheel_t;
typedef enum { FB_M1, FB_M2, FB_M3, FB_M4 } fb_socket_t;

/** \brief SI body twist or world pose. Positive yaw is counter-clockwise. */
typedef struct {
    double x, y, yaw;
} fb_planar_t;
typedef enum {
    FB_BOOT,
    FB_IDLE,
    FB_ARMED,
    FB_RUN,
    FB_STOP,
    FB_FAULT
} fb_drive_state_t;
typedef enum {
    FB_OKAY,
    FB_REVOKED,
    FB_DISCONNECTED,
    FB_EXPIRED,
    FB_BAD_COMMAND,
    FB_BAD_CONFIG,
    FB_TIMING,
    FB_BAD_SAMPLE,
    FB_STALLED,
    FB_ESTOP,
    FB_WRITE_FAILED,
    FB_OFF_FAILED,
    FB_STOP_TIMEOUT,
    FB_BAD_MATH
} fb_drive_reason_t;

typedef struct {
    uint64_t release, start, end;
    uint32_t count[4]; /* modulo 2^32 */
    unsigned valid;
    bool missed;
    uint64_t imu_us; /* zero if data status or mounting is unknown */
    uint32_t imu_seq;
    double yaw_radps;
} fb_feedback_t;
typedef struct {
    double pose_cov[9], twist_cov[9];
    uint64_t imu_us;
    uint32_t imu_seq;
    bool imu_fused;
} fb_estimate_t;
enum {
    FB_SAMPLE_OK,
    FB_NO_DEVICE,
    FB_BUS_ERROR,
    FB_NO_ECHO,
    FB_OUT_OF_RANGE,
    FB_STALE,
    FB_NOT_READY
};
typedef enum { FB_UNKNOWN_IMU, FB_MPU6050, FB_LSM6DS3TR_C } fb_imu_kind_t;
/** \brief Captured stages, independent of range checks and freshness. */
enum {
    FB_RAW_IMU = 1u << 0,
    FB_RAW_ADC = 1u << 1,
    FB_RAW_ADC_MV = 1u << 2,
    FB_RAW_ECHO = 1u << 3,
    FB_RAW_UNFILTERED = 1u << 4
};
/** \brief Wire values for the last completed sonar attempt. */
enum {
    FB_ECHO_NOT_READY = 0,
    FB_ECHO_OK = 1,
    FB_ECHO_TIMEOUT = 2, /* includes completions polled past the deadline */
    FB_ECHO_NO_PULSE = 3,
    FB_ECHO_MULTIPLE = 4,
    FB_ECHO_SATURATED = 5,
    FB_ECHO_OUT_OF_RANGE = 6,
    FB_ECHO_RECEIVE_FAILED = 7,
    FB_ECHO_TRIGGER_FAILED = 8,
    FB_ECHO_RESET_FAILED = 9,
    FB_ECHO_OPEN_FAILED = 10,
    FB_ECHO_BUFFER_MISMATCH = 11
};
/**
 * \brief CPU0-owned readings copied by value. Times are monotonic us.
 * IMU time and sequence refer to the last complete frame, even on retry.
 * Battery counts read attempts. Sonar counts results at their trigger time
 * (attempt time if arming or triggering failed). Pending work is unpublished.
 * A clear raw_valid bit means absent data, never a measured zero. Also check
 * each source status for errors and age before using a physical quantity.
 */
typedef struct {
    uint64_t imu_us, sonar_us;
    uint32_t imu_seq, sonar_seq;
    uint8_t imu_status, sonar_status;
    bool led_failed;
    float accel[3], gyro[3], range_m;
    float voltage_v;
    uint64_t battery_us;
    uint32_t battery_seq;
    uint8_t battery_status;
    fb_imu_kind_t imu_kind;
    int16_t accel_raw[3], gyro_raw[3]; /* signed chip X, Y, Z words */
    int32_t adc_raw, adc_mv;           /* counts and calibrated pin mV */
    float unfiltered_v;                /* divider input before filtering */
    uint32_t echo_us;                  /* one high pulse, even out of range */
    uint8_t raw_valid, echo_reason;
} fb_readings_t;

/**
 * \brief           Preserve explicit errors and expire old samples.
 * \param[in]       status: Original quality code.
 * \param[in]       at: Sample timestamp in monotonic microseconds.
 * \param[in]       now: Current time in the same clock domain.
 * \param[in]       max_age: Exclusive freshness limit in microseconds.
 * \return          Missing, future or expired valid stamps become stale.
 */
static inline uint8_t fb_sample_status(uint8_t status, uint64_t at,
                                       uint64_t now, uint32_t max_age) {
    if (status != FB_SAMPLE_OK)
        return status;
    return !at || now < at || now - at >= max_age ? FB_STALE : FB_SAMPLE_OK;
}

#ifdef __cplusplus
}
#endif
#endif
