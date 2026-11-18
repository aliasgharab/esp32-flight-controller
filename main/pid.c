/**
 * @file pid.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief PID controller, stabilization task, and motor mixing (Milestones 7-8)
 * @version 0.1
 * @date 2026-10-02
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "pid.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "gpio_driver.h"
#include "imu_driver.h"
#include "joystick_driver.h"
#include "motor.h"
#include <math.h>

static const char *TAG = "PID";

/** @brief Length-1 queue holding the newest output; written with xQueueOverwrite(). */
static QueueHandle_t output_mailbox;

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

bool pid_task_init(void)
{
    output_mailbox = xQueueCreate(1, sizeof(pid_output_t));
    return output_mailbox != NULL;
}

bool pid_get_latest(pid_output_t *output)
{
    return output != NULL && output_mailbox != NULL &&
           xQueuePeek(output_mailbox, output, 0) == pdTRUE;
}

void pid_task(void *pvParameters)
{
    (void)pvParameters;
    pid_controller_t roll_pid;
    pid_controller_t pitch_pid;
    pid_controller_t yaw_pid;
    pid_init(&roll_pid, PID_ANGLE_KP, PID_ANGLE_KI, PID_ANGLE_KD,
             PID_INTEGRAL_LIMIT, PID_OUTPUT_LIMIT);
    pid_init(&pitch_pid, PID_ANGLE_KP, PID_ANGLE_KI, PID_ANGLE_KD,
             PID_INTEGRAL_LIMIT, PID_OUTPUT_LIMIT);
    pid_init(&yaw_pid, PID_YAW_RATE_KP, PID_YAW_RATE_KI, 0.0f,
             PID_INTEGRAL_LIMIT, PID_OUTPUT_LIMIT);

    imu_sample_t sample;
    joystick_data_t stick = {0};
    int64_t previous_sample_us = 0;
    uint32_t sample_count = 0;

    for (;;) {
        // imu_task gives a notification after each published sample (100 Hz);
        // 50 ms without one means the IMU has stopped delivering.
        bool notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)) > 0;
        pid_output_t output = {0};
        output.timestamp_us = esp_timer_get_time();

        bool have_sample = notified && imu_get_latest(&sample);
        float dt_seconds = have_sample && previous_sample_us != 0
                           ? (float)(sample.timestamp_us - previous_sample_us) / 1000000.0f
                           : 0.0f;
        if (have_sample) {
            previous_sample_us = sample.timestamp_us;
        }

        if (!have_sample || !gpio_is_armed() || dt_seconds <= 0.0f || dt_seconds > 0.2f) {
            pid_reset(&roll_pid);
            pid_reset(&pitch_pid);
            pid_reset(&yaw_pid);
            motor_set(0.0f);  // failsafe: disarmed or IMU silent for 50 ms
            xQueueOverwrite(output_mailbox, &output);
            continue;
        }

        // Keep the last reading if the joystick task has not published yet.
        joystick_get_latest(&stick);
        output.roll_setpoint_deg = stick.x_percent * PID_MAX_ANGLE_DEG / 100.0f;
        output.pitch_setpoint_deg = stick.y_percent * PID_MAX_ANGLE_DEG / 100.0f;

        // Rate signs match imu_update_attitude(): roll integrates gyro_x, pitch gyro_y.
        output.roll = pid_update(&roll_pid, output.roll_setpoint_deg,
                                 sample.attitude.roll_deg, sample.data.gyro_x, dt_seconds);
        output.pitch = pid_update(&pitch_pid, output.pitch_setpoint_deg,
                                  sample.attitude.pitch_deg, sample.data.gyro_y, dt_seconds);
        output.yaw = pid_update(&yaw_pid, 0.0f, sample.data.gyro_z, 0.0f, dt_seconds);
        // One motor can only show one axis: MANUAL passes the stick through,
        // STABILIZE shows the roll correction.
        output.motor = gpio_get_flight_mode() == FLIGHT_MODE_STABILIZE ? output.roll
                                                                        : (float)stick.x_percent;
        motor_set(output.motor);
        output.active = true;
        xQueueOverwrite(output_mailbox, &output);

        if (++sample_count >= 100) {
            ESP_LOGI(TAG, "set R%+.1f P%+.1f -> out R%+.1f P%+.1f Y%+.1f motor %+.0f",
                     output.roll_setpoint_deg, output.pitch_setpoint_deg,
                     output.roll, output.pitch, output.yaw, output.motor);
            sample_count = 0;
        }
    }
}
