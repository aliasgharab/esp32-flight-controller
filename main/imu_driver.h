/**
 * @file imu_driver.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief IMU driver - pin assignments, register map, data types, and API
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief IMU pin assignments for SDA and SCL
 */
#define IMU_SDA 23  ///< GPIO pin for SDA Pin
#define IMU_SCL 22  ///< GPIO pin for SCL Pin

/**
 * @brief MPU-6050/MPU-6500 register map (subset used by this driver — identical on both chips)
 */
#define MPU6050_ADDR             0x68  ///< 7-bit I2C address with AD0 tied to GND
#define MPU6050_REG_PWR_MGMT1    0x6B  ///< Power management: wake/sleep, clock source
#define MPU6050_REG_WHO_AM_I     0x75  ///< Fixed device-ID register
#define MPU6050_REG_CONFIG       0x1A  ///< Digital low-pass filter configuration
#define MPU6050_REG_SMPLRT_DIV    0x19  ///< Sample rate divider
#define MPU6050_REG_ACCEL_XOUT_H 0x3B  ///< First of 6 burst-read accel bytes

/**
 * @brief Known WHO_AM_I values — cheap "GY-521" boards sold as MPU-6050 are
 *        frequently the pin/register-compatible MPU-6500 instead
 */
#define MPU6050_WHOAMI_6050 0x68  ///< WHO_AM_I value on genuine MPU-6050 silicon
#define MPU6050_WHOAMI_6500 0x70  ///< WHO_AM_I value on MPU-6500 silicon (common clone)

/**
 * @brief Default full-scale sensitivities (PWR_MGMT_1 reset defaults: +-2g, +-250 deg/s)
 */
#define MPU6050_ACCEL_LSB_PER_G     16384.0f
#define MPU6050_GYRO_LSB_PER_DEGSEC 131.0f

/**
 * @brief Scaled accelerometer + gyroscope reading
 */
typedef struct {
    float accel_x;  ///< X acceleration, g
    float accel_y;  ///< Y acceleration, g
    float accel_z;  ///< Z acceleration, g
    float gyro_x;   ///< X angular rate, deg/s
    float gyro_y;   ///< Y angular rate, deg/s
    float gyro_z;   ///< Z angular rate, deg/s
} imu_data_t;

/** @brief Complementary-filter attitude estimate in degrees. */
typedef struct {
    float pitch_deg;   ///< Fused pitch estimate
    float roll_deg;    ///< Fused roll estimate
    float yaw_deg;     ///< Relative gyro-integrated yaw in (-180, 180]; drifts over time
    bool initialized;  ///< True after the first accelerometer-based initialization
} imu_attitude_t;

/** @brief Latest IMU sample published by imu_task for other tasks to read. */
typedef struct {
    imu_data_t data;          ///< Scaled sensor reading
    imu_attitude_t attitude;  ///< Fused attitude after this reading
    int64_t timestamp_us;     ///< esp_timer_get_time() when the sample was taken
} imu_sample_t;

/**
 * @brief Initialize the IMU: add it to the shared I2C bus, wake it, verify its
 *        identity, and create the sample mailbox
 *
 * Accepts either an MPU-6050 or MPU-6500 WHO_AM_I value (see above) — both share
 * the same register map, so the rest of this driver works unchanged either way.
 *
 * @return ESP_OK on success, or an error if the device doesn't ack / mismatches
 */
esp_err_t imu_init(void);

/**
 * @brief Read one coherent accel + gyro sample and convert to scaled units
 *
 * Reads the 14-byte accel/temperature/gyro register block in one transaction
 * while holding the shared I2C bus mutex.
 *
 * @param[out] data  Populated with scaled accel (g) and gyro (deg/s) values
 * @return ESP_OK on success
 */
esp_err_t imu_read(imu_data_t *data);

/**
 * @brief Fuse accelerometer tilt with gyro rates using a complementary filter
 *
 * Yaw is integrated from the Z gyro only and will drift over time; an absolute
 * heading requires a magnetometer. The expected sensor orientation is X forward,
 * Y right, and Z up.
 *
 * @param[in] data  Scaled acceleration and angular-rate sample
 * @param[in] dt_seconds  Time since the previous update
 * @param[in,out] attitude  Filter state and resulting pitch/roll/yaw estimate
 * @return ESP_OK on success, or ESP_ERR_INVALID_ARG for invalid input
 */
esp_err_t imu_update_attitude(const imu_data_t *data, float dt_seconds, imu_attitude_t *attitude);

/**
 * @brief Copy the most recent sample published by imu_task
 *
 * Non-blocking. Check timestamp_us to detect a stale sample: imu_task stops
 * publishing while reads fail.
 *
 * @param[out] sample  Latest published sample
 * @return true if a sample has been published since boot
 */
bool imu_get_latest(imu_sample_t *sample);

/**
 * @brief Register a task to receive a notification after every published sample
 *
 * Call before starting imu_task. The task waits with ulTaskNotifyTake().
 *
 * @param[in] task  Task to wake, or NULL for none
 */
void imu_set_notify_task(TaskHandle_t task);

/**
 * @brief FreeRTOS task that samples the IMU at 100 Hz, publishes each sample,
 *        notifies the registered task, and logs attitude at 1 Hz
 *
 * This is the only task that reads the IMU; other tasks use imu_get_latest().
 *
 * @param[in] pvParameters  Unused task parameter (pass NULL)
 */
void imu_task(void *pvParameters);

#endif
