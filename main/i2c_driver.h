/**
 * @file i2c_driver.h
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief I2C driver - bus init, shared-bus mutex, and API
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include <stdbool.h>

/**
 * @brief Initialize the I2C master bus (I2C_NUM_0) and the shared-bus mutex
 *
 * @return ESP_OK on success, ESP_ERR_NO_MEM if mutex creation fails, or the bus-creation error
 */
esp_err_t i2c_init(void);

/**
 * @brief Get the shared I2C master bus handle
 *
 * Used by device drivers (IMU, OLED) to attach themselves via
 * i2c_master_bus_add_device().
 *
 * @return The bus handle created by i2c_init(), or NULL before successful initialization
 */
i2c_master_bus_handle_t i2c_get_bus_handle(void);

/**
 * @brief Take the shared I2C bus mutex
 *
 * Must be held around any transaction sequence (e.g. write-register-then-read)
 * so the IMU and OLED tasks can't interleave on the bus.
 *
 * @param[in] timeout  Max ticks to wait for the mutex
 * @return true if the mutex was acquired
 */
bool i2c_lock(TickType_t timeout);

/**
 * @brief Release the shared I2C bus mutex
 *
 * Call only after a successful i2c_lock().
 */
void i2c_unlock(void);

#endif