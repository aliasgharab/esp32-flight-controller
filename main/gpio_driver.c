/**
 * @file gpio_driver.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief GPIO driver - arm/mode buttons, status LEDs, buzzer, and button task
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "gpio_driver.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"

/** @brief FreeRTOS queue used to pass GPIO numbers from the ISR to button_task */
static QueueHandle_t gpio_event_q = NULL;

/**
 * @brief Arm state and flight mode; written only by button_task, read by other tasks
 *
 * Single aligned words are read and written atomically on the ESP32, so one
 * writer plus volatile readers needs no mutex.
 */
static volatile bool arming_state = false;
static volatile flight_mode_t flight_mode = FLIGHT_MODE_MANUAL;

/** @brief ESP_LOG tag for this module */
static const char *TAG = "GPIO";

/**
 * @brief ISR shared by both buttons: posts the GPIO number to the event queue
 *
 * @note  Runs in IRAM; must not call any non-IRAM-safe functions.
 *
 * @param[in] arg  GPIO number passed at registration time (cast to void *)
 */
static void IRAM_ATTR handle_button(void *arg)
{
    uint32_t gpio_num = (uint32_t)(uintptr_t)arg;
    xQueueSendFromISR(gpio_event_q, &gpio_num, NULL);
}

/** @brief Sound the buzzer for 100 ms to confirm a state change. */
static void beep(void)
{
    // Blocks button_task only, and is shorter than the 200 ms debounce window.
    gpio_set_level(BUZZER, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(BUZZER, 0);
}

void button_task(void *arg)
{
    (void)arg;
    TickType_t last_arm_press = 0;
    TickType_t last_mode_press = 0;
    uint32_t gpio_num;

    for (;;) {
        if (!xQueueReceive(gpio_event_q, &gpio_num, portMAX_DELAY)) {
            continue;
        }
        TickType_t now = xTaskGetTickCount();
        TickType_t *last_press = gpio_num == BUTTON ? &last_arm_press : &last_mode_press;
        if (now - *last_press <= pdMS_TO_TICKS(200)) {
            continue;  // bounce
        }
        *last_press = now;

        if (gpio_num == BUTTON) {
            arming_state = !arming_state;
            gpio_set_level(ARMING_LED, arming_state);
            ESP_LOGI(TAG, "%s", arming_state ? "ARMED" : "DISARMED");
        } else {
            flight_mode = flight_mode == FLIGHT_MODE_MANUAL ? FLIGHT_MODE_STABILIZE
                                                            : FLIGHT_MODE_MANUAL;
            gpio_set_level(MODE_LED, flight_mode == FLIGHT_MODE_STABILIZE);
            ESP_LOGI(TAG, "Mode %s", flight_mode == FLIGHT_MODE_STABILIZE ? "STABILIZE" : "MANUAL");
        }
        beep();
    }
}

flight_mode_t gpio_get_flight_mode(void)
{
    return flight_mode;
}

bool gpio_is_armed(void)
{
    return arming_state;
}

void gpio_init(void)
{
    gpio_event_q = xQueueCreate(10, sizeof(uint32_t));
    ESP_ERROR_CHECK(gpio_event_q == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    gpio_config_t input_conf = {
        .pin_bit_mask = (1ULL << BUTTON) | (1ULL << MODE_BUTTON),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&input_conf));

    gpio_config_t output_conf = {
        .pin_bit_mask = (1ULL << ARMING_LED) | (1ULL << MODE_LED) | (1ULL << BUZZER),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&output_conf));  // outputs start low

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BUTTON, handle_button, (void *)(uintptr_t)BUTTON));
    ESP_ERROR_CHECK(gpio_isr_handler_add(MODE_BUTTON, handle_button, (void *)(uintptr_t)MODE_BUTTON));
}
