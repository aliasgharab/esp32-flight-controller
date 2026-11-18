/**
 * @file joystick_driver.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief Joystick driver - pin assignments, data types, and API
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef JOYSTICK_DRIVER_H
#define JOYSTICK_DRIVER_H

#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief GPIO pin assignments for joystick axes and switch
 */
#define JOYSTICK_VRX 32  ///< GPIO pin for X-axis analog output
#define JOYSTICK_VRY 33  ///< GPIO pin for Y-axis analog output
#define JOYSTICK_SW  25  ///< GPIO pin for joystick push-button switch

/**
 * @brief Number of ADC samples averaged per joystick reading
 */
#define SAMPLE_MAX 10

/**
 * @brief Stick deflection, in percent, treated as centered
 */
#define JOYSTICK_DEADBAND_PERCENT 3

/**
 * @brief Averaged joystick ADC readings, calibrated voltages, stick position, and switch state
 */
typedef struct {
    int  vrx;       ///< X-axis averaged ADC raw value
    int  vry;       ///< Y-axis averaged ADC raw value
    int  vrx_mv;    ///< X-axis calibrated voltage in millivolts
    int  vry_mv;    ///< Y-axis calibrated voltage in millivolts
    int  x_percent; ///< X deflection from the boot-time center, -100..100
    int  y_percent; ///< Y deflection from the boot-time center, -100..100
    bool sw_state;  ///< Active-low joystick switch state: true = pressed
} joystick_data_t;

/**
 * @brief Initialize ADC channels and GPIO for the joystick
 *
 * Configures ADC1 in oneshot mode for VRX and VRY, creates an ADC
 * line-fitting calibration handle, and creates the sample mailbox.
 * JOYSTICK_SW is configured by gpio_init(), which must run first. The stick must be
 * centered at boot: the first reading becomes the zero point for x/y_percent.
 */
void joystick_init(void);

/**
 * @brief Read and average the joystick axes, returning raw and calibrated values
 *
 * @param[out] data  Averaged raw samples, calibrated mV, and active-low switch state
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG for NULL, or an ADC/calibration error
 */
esp_err_t joystick_read(joystick_data_t *data);

/**
 * @brief Copy the most recent reading published by joystick_task
 *
 * @param[out] data  Latest published reading
 * @return true if a reading has been published since boot
 */
bool joystick_get_latest(joystick_data_t *data);

/**
 * @brief FreeRTOS task that samples the joystick at 50 Hz
 *
 * Publishes each reading for joystick_get_latest() and logs at 1 Hz.
 *
 * @param[in] pvParameters  Unused task parameter (pass NULL)
 */
void joystick_task(void *pvParameters);

#endif
