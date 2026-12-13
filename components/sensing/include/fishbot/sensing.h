/**
 * \file            sensing.h
 * \brief           Device-independent decoding and measurement quality.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_SENSING_H
#define FISHBOT_SENSING_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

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
/* Local 3S product admission, not a state-of-charge estimate. */
enum { FB_SUPPLY_MIN_MV = 9000, FB_SUPPLY_STALE_US = 60000 };
typedef struct {
    uint64_t imu_us, sonar_us;
    uint64_t supply_us;
    uint32_t supply_mv; /* Board input estimate. Zero when unknown. */
    bool supply_ready;
    uint32_t imu_seq, sonar_seq;
    uint8_t imu_status, sonar_status;
    bool led_failed;
    float accel[3], gyro[3], range_m;
} fb_readings_t;

/**
 * \brief           Decode one complete raw sample into SI units.
 * \param[in]       kind: Identity confirmed by the bus owner.
 * \param[in]       frame: Borrowed bytes in device register order.
 * \param[in]       size: Exact number of bytes available.
 * \param[in,out]   out: Acceleration in m/s^2 and rotation in rad/s.
 * \return          False leaves all fields unchanged.
 */
bool fb_six_axis(fb_imu_kind_t kind, const uint8_t* frame, unsigned size,
                 fb_readings_t* out);

/**
 * \brief           Classify a high pulse and convert to metres.
 * \param[in]       width_us: Echo width in microseconds. Zero means timeout.
 * \param[out]      meters: Required storage, NaN on failure.
 * \return          Sample status. Only FB_SAMPLE_OK carries distance.
 */
uint8_t fb_echo_range(uint32_t width_us, float* meters);

/**
 * \brief           Preserve explicit errors and expire old samples.
 * \param[in]       status: Original quality code.
 * \param[in]       at: Sample timestamp in monotonic microseconds.
 * \param[in]       now: Current time in the same clock domain.
 * \param[in]       max_age: Exclusive freshness limit in microseconds.
 * \return          Missing, future or expired valid stamps become stale.
 */
uint8_t fb_sample_status(uint8_t status, uint64_t at, uint64_t now,
                         uint32_t max_age);

#ifdef __cplusplus
}
#endif
#endif
