/**
 * @file flight_math.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief Hardware-free flight math: attitude filter, PID, stick scaling, motor duty
 * @version 0.1
 * @date 2026-11-17
 *
 * Nothing here touches FreeRTOS or a peripheral, so tests/ compiles it on the
 * host with plain gcc.
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef FLIGHT_MATH_H
#define FLIGHT_MATH_H

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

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

/** @brief State and gains for one PID axis. */
typedef struct {
    float kp;              ///< Proportional gain
    float ki;              ///< Integral gain
    float kd;              ///< Derivative gain, applied to the measured rate
    float integral_limit;  ///< Absolute clamp on ki * integral
    float output_limit;    ///< Absolute clamp on the total output
    float integral;        ///< Accumulated error * seconds
} pid_controller_t;

/**
 * @brief Set gains and limits and clear the integrator
 * @param[out] pid  Controller to initialize
 */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit);

/** @brief Clear the integrator, e.g. on disarm, so stale error is not replayed. */
void pid_reset(pid_controller_t *pid);

/**
 * @brief Run one controller step
 *
 * The D term uses the measured rate (from the gyro) instead of differentiating
 * the error, so a sudden setpoint change does not cause a derivative spike.
 * The integrator stops accumulating while the output is saturated (anti-windup).
 *
 * @param[in,out] pid  Controller state
 * @param[in] setpoint  Desired value
 * @param[in] measurement  Measured value, same units as setpoint
 * @param[in] measurement_rate  Rate of change of the measurement per second
 * @param[in] dt_seconds  Time since the previous step; must be > 0
 * @return Clamped controller output
 */
float pid_update(pid_controller_t *pid, float setpoint, float measurement,
                 float measurement_rate, float dt_seconds);

/**
 * @brief Map a raw ADC reading to -100..100 around a center, scaling each side separately
 *
 * The center is rarely exactly mid-scale, so each direction uses its own span.
 * Results inside +-deadband become 0.
 */
int stick_percent(int raw, int center, int raw_max, int deadband);

/** @brief Convert a signed -100..100 command to a ledc duty in 0..duty_max (clamped). */
uint32_t motor_duty(float percent, uint32_t duty_max);

#endif
