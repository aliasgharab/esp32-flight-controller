/**
 * @file flight_math.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief Hardware-free flight math: attitude filter, PID, stick scaling, motor duty
 * @version 0.1
 * @date 2026-11-17
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "flight_math.h"
#include <math.h>
#include <stddef.h>

esp_err_t imu_update_attitude(const imu_data_t *data, float dt_seconds, imu_attitude_t *attitude)
{
    if (data == NULL || attitude == NULL || dt_seconds <= 0.0f || dt_seconds > 0.2f) {
        return ESP_ERR_INVALID_ARG;
    }

    const float radians_to_degrees = 57.2957795f;
    float accel_pitch = atan2f(-data->accel_x,
                               sqrtf(data->accel_y * data->accel_y + data->accel_z * data->accel_z))
                        * radians_to_degrees;
    float accel_roll = atan2f(data->accel_y, data->accel_z) * radians_to_degrees;

    if (!attitude->initialized) {
        attitude->pitch_deg = accel_pitch;
        attitude->roll_deg = accel_roll;
        attitude->yaw_deg = 0.0f;
        attitude->initialized = true;
        return ESP_OK;
    }

    const float gyro_weight = 0.98f;
    attitude->pitch_deg = gyro_weight * (attitude->pitch_deg + data->gyro_y * dt_seconds)
                          + (1.0f - gyro_weight) * accel_pitch;
    attitude->roll_deg = gyro_weight * (attitude->roll_deg + data->gyro_x * dt_seconds)
                         + (1.0f - gyro_weight) * accel_roll;
    attitude->yaw_deg += data->gyro_z * dt_seconds;
    if (attitude->yaw_deg > 180.0f) {
        attitude->yaw_deg -= 360.0f;
    } else if (attitude->yaw_deg <= -180.0f) {
        attitude->yaw_deg += 360.0f;
    }
    return ESP_OK;
}

static float clamp(float value, float limit)
{
    return fminf(fmaxf(value, -limit), limit);
}

void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_limit = integral_limit;
    pid->output_limit = output_limit;
    pid->integral = 0.0f;
}

void pid_reset(pid_controller_t *pid)
{
    pid->integral = 0.0f;
}

float pid_update(pid_controller_t *pid, float setpoint, float measurement,
                 float measurement_rate, float dt_seconds)
{
    float error = setpoint - measurement;
    float p_term = pid->kp * error;
    float d_term = -pid->kd * measurement_rate;
    float i_term = pid->ki * pid->integral;

    // Only integrate while the output has headroom; otherwise the integrator
    // winds up and overshoots once the error finally reverses.
    float unsaturated = p_term + i_term + d_term;
    if (unsaturated < pid->output_limit && unsaturated > -pid->output_limit) {
        pid->integral += error * dt_seconds;
        if (pid->ki > 0.0f) {
            float integral_max = pid->integral_limit / pid->ki;
            pid->integral = clamp(pid->integral, integral_max);
        }
        i_term = pid->ki * pid->integral;
    }

    return clamp(p_term + i_term + d_term, pid->output_limit);
}

int stick_percent(int raw, int center, int raw_max, int deadband)
{
    int percent;
    if (raw >= center) {
        int span = raw_max - center;
        percent = span > 0 ? (raw - center) * 100 / span : 0;
    } else {
        percent = center > 0 ? (raw - center) * 100 / center : 0;
    }

    if (percent > 100) {
        percent = 100;
    } else if (percent < -100) {
        percent = -100;
    }
    if (percent > -deadband && percent < deadband) {
        percent = 0;
    }
    return percent;
}

uint32_t motor_duty(float percent, uint32_t duty_max)
{
    return (uint32_t)(fminf(fabsf(percent), 100.0f) * duty_max / 100.0f);
}
