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
    FB_DUTY_TICKS = 499,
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
