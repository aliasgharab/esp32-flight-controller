/**
 * @file display.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief SSD1306 128x64 OLED driver and telemetry task
 * @version 0.1
 * @date 2026-10-02
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef DISPLAY_H
#define DISPLAY_H

#include "esp_err.h"

/**
 * @brief Probe 0x3C/0x3D and initialize the SSD1306 on the shared I2C bus
 * @return ESP_OK on success; an ESP-IDF error if no display responds or setup fails
 */
esp_err_t display_init(void);

/**
 * @brief Display attitude, horizon, joystick, and mode/arm/IMU status at 10 Hz
 * @param pvParameters Unused task parameter; pass NULL
 */
void display_task(void *pvParameters);

#endif