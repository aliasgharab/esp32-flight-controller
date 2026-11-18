/**
 * @file imu_driver.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief MPU-6050/MPU-6500 IMU driver - init, scaled accel+gyro reads, and sample task
 * @version 0.1
 * @date 2026-09-11
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "imu_driver.h"
#include "i2c_driver.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <math.h>

static i2c_master_dev_handle_t dev_handle;
static const char *TAG = "IMU";

/** @brief Length-1 queue holding the newest sample; written with xQueueOverwrite(). */
static QueueHandle_t sample_mailbox;

/** @brief Task woken after each published sample (the PID task), or NULL. */
static TaskHandle_t notify_task;

/** @brief Write a register/value pair while holding the shared I2C mutex. */
static esp_err_t imu_write_register(uint8_t reg, uint8_t value)
{
    const uint8_t write_buffer[] = {reg, value};
    if (!i2c_lock(pdMS_TO_TICKS(100))) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit(dev_handle, write_buffer, sizeof(write_buffer), 500);
    i2c_unlock();
    return err;
}

/** @brief Read consecutive registers while holding the shared I2C mutex. */
static esp_err_t imu_read_registers(uint8_t reg, uint8_t *data, size_t length)
{
    if (!i2c_lock(pdMS_TO_TICKS(100))) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit_receive(dev_handle, &reg, 1, data, length, 500);
    i2c_unlock();
    return err;
}

/** @brief Convert a big-endian sensor word to a signed 16-bit value. */
static int16_t read_signed_word(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

/**
 * @brief Attach, wake, configure, and identify the MPU-compatible IMU
 * @return ESP_OK on success; an I2C error or ESP_FAIL for an unknown device ID
 */
esp_err_t imu_init (void){

    i2c_device_config_t i2c_config = {
        .device_address = MPU6050_ADDR,  //7-bit address; the new ESP-IDF i2c_master driver shifts it, don't pre-shift
        .scl_speed_hz = (uint32_t)400000,  //MPU-6050/6500 supports up to 400kHz (Fast Mode) I2C
    };
    //No i2c_lock() here — this runs once in app_main() before any task exists, so there's no one to race with
    ESP_RETURN_ON_ERROR(
        i2c_master_bus_add_device(
            i2c_get_bus_handle(),
            &i2c_config,
            &dev_handle
        ),
        TAG,
        "Failed to initialize IMU master"
    );


    static const uint8_t setup[][2] = {
        {MPU6050_REG_PWR_MGMT1, 0x01},  // wake, clock from the X gyro PLL
        {MPU6050_REG_CONFIG, 0x03},     // DLPF ~44 Hz accel / ~42 Hz gyro
        {MPU6050_REG_SMPLRT_DIV, 9},    // 1 kHz / (1 + 9) = 100 Hz
    };
    esp_err_t err = ESP_OK;
    for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]) && err == ESP_OK; i++) {
        err = imu_write_register(setup[i][0], setup[i][1]);
    }
    if (err != ESP_OK) {
        goto fail;
    }

    uint8_t read_buffer = 0;
    err = imu_read_registers(MPU6050_REG_WHO_AM_I, &read_buffer, 1);
    if (err != ESP_OK) {
        goto fail;
    }
    if (read_buffer != MPU6050_WHOAMI_6050 && read_buffer != MPU6050_WHOAMI_6500) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: got 0x%02X", read_buffer);
        err = ESP_FAIL;
        goto fail;
    }

    ESP_LOGI(TAG, "Detected %s (WHO_AM_I 0x%02X)",
             read_buffer == MPU6050_WHOAMI_6500 ? "MPU-6500" : "MPU-6050", read_buffer);

    sample_mailbox = xQueueCreate(1, sizeof(imu_sample_t));
    if (sample_mailbox == NULL) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    return ESP_OK;

fail:
    i2c_master_bus_rm_device(dev_handle);
    dev_handle = NULL;
    return err;
}

/** @brief Burst-read the 14-byte accel/temp/gyro block and scale to g and deg/s. */
static esp_err_t imu_read(imu_data_t *data){
    if (data == NULL || dev_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw[14];
    esp_err_t err = imu_read_registers(MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    int16_t ax = read_signed_word(&raw[0]);
    int16_t ay = read_signed_word(&raw[2]);
    int16_t az = read_signed_word(&raw[4]);
    int16_t gx = read_signed_word(&raw[8]);
    int16_t gy = read_signed_word(&raw[10]);
    int16_t gz = read_signed_word(&raw[12]);

    data->accel_x = ax / MPU6050_ACCEL_LSB_PER_G;
    data->accel_y = ay / MPU6050_ACCEL_LSB_PER_G;
    data->accel_z = az / MPU6050_ACCEL_LSB_PER_G;
    data->gyro_x  = gx / MPU6050_GYRO_LSB_PER_DEGSEC;
    data->gyro_y  = gy / MPU6050_GYRO_LSB_PER_DEGSEC;
    data->gyro_z  = gz / MPU6050_GYRO_LSB_PER_DEGSEC;

    return ESP_OK;
}

bool imu_get_latest(imu_sample_t *sample)
{
    return sample != NULL && sample_mailbox != NULL &&
           xQueuePeek(sample_mailbox, sample, 0) == pdTRUE;
}

void imu_set_notify_task(TaskHandle_t task)
{
    notify_task = task;
}

/**
 * @brief Average 1 s of gyro readings at rest; restart whenever the board moves
 *
 * shortcut: "moving" means any axis beyond 10 deg/s, which assumes the chip's
 * own bias is smaller; raise it if calibration never finishes.
 */
static void calibrate_gyro_bias(float bias[3], TickType_t *last_wake)
{
    float sum[3] = {0};
    int still = 0;
    while (still < 100) {
        imu_data_t d;
        bool ok = imu_read(&d) == ESP_OK;
        if (ok && fabsf(d.gyro_x) < 10.0f && fabsf(d.gyro_y) < 10.0f && fabsf(d.gyro_z) < 10.0f) {
            sum[0] += d.gyro_x;
            sum[1] += d.gyro_y;
            sum[2] += d.gyro_z;
            still++;
        } else {
            if (still > 0) {
                ESP_LOGW(TAG, "Gyro calibration restarted: %s", ok ? "board moved" : "read failed");
            }
            sum[0] = sum[1] = sum[2] = 0.0f;
            still = 0;
        }
        vTaskDelayUntil(last_wake, pdMS_TO_TICKS(10));
    }
    for (int axis = 0; axis < 3; axis++) {
        bias[axis] = sum[axis] / still;
    }
    ESP_LOGI(TAG, "Gyro bias %.2f %.2f %.2f deg/s", bias[0], bias[1], bias[2]);
}

void imu_task(void *pvParameters){
    (void)pvParameters;
    imu_sample_t sample = {0};
    uint32_t sample_count = 0;
    TickType_t last_wake = xTaskGetTickCount();
    float gyro_bias[3];
    calibrate_gyro_bias(gyro_bias, &last_wake);
    int64_t previous_sample_us = esp_timer_get_time();

    for (;;) {
        esp_err_t err = imu_read(&sample.data);
        sample.data.gyro_x -= gyro_bias[0];
        sample.data.gyro_y -= gyro_bias[1];
        sample.data.gyro_z -= gyro_bias[2];
        int64_t now_us = esp_timer_get_time();
        float dt_seconds = (float)(now_us - previous_sample_us) / 1000000.0f;
        previous_sample_us = now_us;

        if (err == ESP_OK) {
            err = imu_update_attitude(&sample.data, dt_seconds, &sample.attitude);
        }

        if (err == ESP_OK) {
            sample.timestamp_us = now_us;
            xQueueOverwrite(sample_mailbox, &sample);
            if (notify_task != NULL) {
                xTaskNotifyGive(notify_task);
            }
            if (++sample_count >= 100) {
                ESP_LOGI(TAG, "pitch %.1f roll %.1f yaw %.1f deg",
                         sample.attitude.pitch_deg, sample.attitude.roll_deg,
                         sample.attitude.yaw_deg);
                sample_count = 0;
            }
        } else {
            ESP_LOGW(TAG, "IMU sample failed: %s", esp_err_to_name(err));
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}
