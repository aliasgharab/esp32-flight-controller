/**
 * @file motor.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief DC brushed motor output through an L293D, PWM via the ledc driver (Milestone 8)
 * @version 0.2
 * @date 2026-11-17
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "motor.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include <math.h>

static const char *TAG = "MOTOR";

#define MOTOR_RESOLUTION LEDC_TIMER_10_BIT
#define MOTOR_DUTY_MAX ((1U << MOTOR_RESOLUTION) - 1)

esp_err_t motor_init(void)
{
    gpio_config_t direction_conf = {
        .pin_bit_mask = (1ULL << MOTOR_IN1) | (1ULL << MOTOR_IN2),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&direction_conf), TAG, "direction pins");

    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MOTOR_RESOLUTION,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = MOTOR_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_conf), TAG, "ledc timer");

    ledc_channel_config_t channel_conf = {
        .gpio_num = MOTOR_EN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&channel_conf), TAG, "ledc channel");

    motor_set(0.0f);
    return ESP_OK;
}

void motor_set(float percent)
{
    percent = fminf(fmaxf(percent, -100.0f), 100.0f);
    gpio_set_level(MOTOR_IN1, percent > 0.0f);
    gpio_set_level(MOTOR_IN2, percent < 0.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                  (uint32_t)(fabsf(percent) * MOTOR_DUTY_MAX / 100.0f));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
