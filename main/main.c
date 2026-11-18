/**
 * @file main.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief Flight controller application entry point
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "gpio_driver.h"
#include "joystick_driver.h"
#include "i2c_driver.h"
#include "imu_driver.h"
#include "display.h"
#include "pid.h"
#include "motor.h"
#include "esp_log.h"
#include <stdlib.h>

static const char *TAG = "APP";

/**
 * @brief Create a task or stop startup if FreeRTOS cannot allocate it
 * @param task FreeRTOS task entry point
 * @param name Task name shown in diagnostics
 * @param stack_size Stack allocation in bytes
 * @param priority FreeRTOS scheduling priority
 * @return Handle of the created task
 */
static TaskHandle_t create_task(TaskFunction_t task, const char *name, uint32_t stack_size,
                                UBaseType_t priority)
{
    TaskHandle_t handle = NULL;
    if (xTaskCreate(task, name, stack_size, NULL, priority, &handle) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create task %s", name);
        abort();
    }
    return handle;
}

/**
 * @brief Application entry point
 *
 * Initializes GPIO, joystick ADC, motor (stopped), I2C, and IMU before
 * creating tasks. gpio_init() must precede joystick_init(): it owns the
 * joystick switch pin.
 * The OLED is optional: if it does not respond, the other tasks still start.
 * Task priorities are PID 4, IMU 3, button 2, joystick 1, and display 1.
 * PID sits above IMU so it runs as soon as imu_task notifies it of a sample.
 */
void app_main(void)
{
    gpio_init();
    joystick_init();
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(i2c_init());
    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(pid_task_init() ? ESP_OK : ESP_ERR_NO_MEM);

    esp_err_t display_err = display_init();
    if (display_err != ESP_OK) {
        ESP_LOGW(TAG, "OLED unavailable; continuing without display: %s",
                 esp_err_to_name(display_err));
    }

    // Register the PID task before imu_task starts so no sample goes unannounced.
    TaskHandle_t tasks[5] = {create_task(pid_task, "pid_task", 3072, 4)};
    imu_set_notify_task(tasks[0]);
    tasks[1] = create_task(imu_task, "imu_task", 3072, 3);
    tasks[2] = create_task(button_task, "button_task", 2048, 2);
    tasks[3] = create_task(joystick_task, "joystick_task", 2048, 1);
    if (display_err == ESP_OK) {
        tasks[4] = create_task(display_task, "display_task", 4096, 1);
    }

    // Stack sizes were guesses: report the unused headroom once everything has run.
    vTaskDelay(pdMS_TO_TICKS(10000));
    for (size_t i = 0; i < sizeof(tasks) / sizeof(tasks[0]); i++) {
        if (tasks[i] != NULL) {
            ESP_LOGI(TAG, "%-13s stack headroom %u bytes", pcTaskGetName(tasks[i]),
                     (unsigned)uxTaskGetStackHighWaterMark(tasks[i]));
        }
    }
}
