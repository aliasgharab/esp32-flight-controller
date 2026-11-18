/**
 * @file motor.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief DC brushed motor output through an L293D, PWM via the ledc driver (Milestone 8)
 * @version 0.2
 * @date 2026-11-17
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef MOTOR_H
#define MOTOR_H

#include "esp_err.h"

/**
 * @brief L293D channel 1 wiring: EN1 takes the PWM, IN1/IN2 pick the direction
 *
 * GPIO16/17 are taken by PSRAM on the WROVER, so the motor uses 26/27/13.
 */
#define MOTOR_EN  26  ///< L293D pin 1 (EN1,2), ledc PWM output
#define MOTOR_IN1 27  ///< L293D pin 2 (IN1)
#define MOTOR_IN2 13  ///< L293D pin 7 (IN2)

#define MOTOR_PWM_HZ 5000  ///< Under the L293D's ~5 kHz switching limit

/**
 * @brief Configure the ledc timer/channel and direction pins, motor stopped
 * @return ESP_OK on success, or the ledc/GPIO error
 */
esp_err_t motor_init(void);

/**
 * @brief Drive the motor at a signed percentage of full speed
 *
 * The sign picks the direction; values outside -100..100 are clamped and 0
 * coasts the motor (both inputs low).
 *
 * @param[in] percent  -100 (full reverse) .. 100 (full forward)
 */
void motor_set(float percent);

#endif
