/**
 * @file i2c_driver.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief I2C driver - bus init, shared-bus mutex, and device-handle access
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "i2c_driver.h"
#include "driver/i2c_master.h"
#include "imu_driver.h"
#include "freertos/semphr.h"

/** @brief I2C_NUM_0 bus shared by the IMU and OLED. */
static i2c_master_bus_handle_t bus_handle;

/** @brief Guards the shared I2C bus (IMU + OLED) from cross-task interleaving */
static SemaphoreHandle_t i2c_mutex;

/**
 * @brief Create the I2C_NUM_0 bus and mutex used by attached devices
 * @return ESP_OK on success, ESP_ERR_NO_MEM if mutex allocation fails, or a bus error
 */
esp_err_t i2c_init(void){

    i2c_master_bus_config_t i2c_conf= {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = IMU_SDA,
        .scl_io_num = IMU_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,          //Ignore bus glitches shorter than 7 APB clock cycles (~87ns) — filters electrical noise, not a real data edge
        .flags.enable_internal_pullup = true  //~45kΩ internal pull-ups; fine for short breadboard wiring, swap for external 4.7kΩ if the bus gets flaky
    };

    //Created here (before any task can touch the bus) so imu_init()/display_init() can safely
    //assume the mutex exists the moment i2c_init() returns — no task is running yet in app_main().
    i2c_mutex = xSemaphoreCreateMutex();
    if (i2c_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = i2c_new_master_bus(&i2c_conf, &bus_handle);
    if (err != ESP_OK) {
        vSemaphoreDelete(i2c_mutex);
        i2c_mutex = NULL;
    }

    return err;
}

i2c_master_bus_handle_t i2c_get_bus_handle(void){
    return bus_handle;
}

bool i2c_lock(TickType_t timeout){
    //xSemaphoreTake blocks the calling task up to `timeout` ticks; pdTRUE means we now own the bus
    return i2c_mutex != NULL && xSemaphoreTake(i2c_mutex, timeout) == pdTRUE;
}

void i2c_unlock(void){
    if (i2c_mutex != NULL) {
        xSemaphoreGive(i2c_mutex);
    }
}

