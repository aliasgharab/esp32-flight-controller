/**
 * @file joystick_driver.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief Joystick driver - ADC init and sampling task
 * @version 0.1
 * @date 2026-07-14
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "joystick_driver.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"

/** @brief ESP_LOG tag for this module */
static const char *TAG = "JOYSTICK";

/** @brief ADC1 unit handle used for all joystick reads */
static adc_oneshot_unit_handle_t adc1_handle;

/** @brief ADC channel mapped from JOYSTICK_VRX GPIO */
static adc_channel_t channel_vrx;

/** @brief ADC channel mapped from JOYSTICK_VRY GPIO */
static adc_channel_t channel_vry;

/** @brief Line-fitting calibration handle for ADC1 */
static adc_cali_handle_t adc_calibration;

/** @brief Raw ADC readings captured at boot with the stick at rest */
static int center_vrx;
static int center_vry;

/** @brief Length-1 queue holding the newest reading; written with xQueueOverwrite(). */
static QueueHandle_t reading_mailbox;

/** @brief Full ADC count for ADC_BITWIDTH_DEFAULT (12-bit) */
#define ADC_RAW_MAX 4095

/**
 * @brief Map a raw reading to -100..100 around a center, scaling each side separately
 *
 * The center is rarely exactly mid-scale, so each direction uses its own span.
 */
static int raw_to_percent(int raw, int center)
{
    int percent;
    if (raw >= center) {
        int span = ADC_RAW_MAX - center;
        percent = span > 0 ? (raw - center) * 100 / span : 0;
    } else {
        percent = center > 0 ? (raw - center) * 100 / center : 0;
    }

    if (percent > 100) {
        percent = 100;
    } else if (percent < -100) {
        percent = -100;
    }
    if (percent > -JOYSTICK_DEADBAND_PERCENT && percent < JOYSTICK_DEADBAND_PERCENT) {
        percent = 0;
    }
    return percent;
}

//Quick reference: configures ADC1 oneshot channels and line-fitting calibration.
void joystick_init(void)
{
    //Create the ADC unit
    adc_oneshot_unit_init_cfg_t init_config =
    {
        .unit_id  = ADC_UNIT_1,          ///< Use ADC1
        .ulp_mode = ADC_ULP_MODE_DISABLE, ///< Main CPU controls ADC; ULP disabled
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc1_handle));

    //Config for adc channels
    adc_oneshot_chan_cfg_t config =
    {
        .bitwidth = ADC_BITWIDTH_DEFAULT, ///< Defaults to 12-bit resolution (0–4095)
        .atten    = ADC_ATTEN_DB_12,      ///< Full-scale input range 0–3.3 V
    };

    adc_unit_t adc_unit1;

    //Convert GPIO -> Channel
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(JOYSTICK_VRX, &adc_unit1, &channel_vrx));
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(JOYSTICK_VRY, &adc_unit1, &channel_vry));

    //Apply the attenuation and bitwidth config to both channels
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, channel_vrx, &config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, channel_vry, &config));

    const adc_cali_line_fitting_config_t calibration_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&calibration_config, &adc_calibration));
    // JOYSTICK_SW is configured (pull-up + interrupt) by gpio_init() as MODE_BUTTON.

    reading_mailbox = xQueueCreate(1, sizeof(joystick_data_t));
    ESP_ERROR_CHECK(reading_mailbox == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    // Assumes the stick is untouched at power-up
    joystick_data_t rest;
    ESP_ERROR_CHECK(joystick_read(&rest));
    center_vrx = rest.vrx;
    center_vry = rest.vry;
    ESP_LOGI(TAG, "Center captured: X %d raw, Y %d raw", center_vrx, center_vry);
}

esp_err_t joystick_read(joystick_data_t *data)
{
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int x_total = 0;
    int y_total = 0;
    for (int sample = 0; sample < SAMPLE_MAX; sample++) {
        int err = adc_oneshot_read(adc1_handle, channel_vrx, &data->vrx);
        if (err != ESP_OK) {
            return (esp_err_t)err;
        }
        x_total += data->vrx;

        err = adc_oneshot_read(adc1_handle, channel_vry, &data->vry);
        if (err != ESP_OK) {
            return (esp_err_t)err;
        }
        y_total += data->vry;
    }

    data->vrx = x_total / SAMPLE_MAX;
    data->vry = y_total / SAMPLE_MAX;

    esp_err_t err = adc_cali_raw_to_voltage(adc_calibration, data->vrx, &data->vrx_mv);
    if (err != ESP_OK) {
        return err;
    }
    err = adc_cali_raw_to_voltage(adc_calibration, data->vry, &data->vry_mv);
    if (err != ESP_OK) {
        return err;
    }

    data->x_percent = raw_to_percent(data->vrx, center_vrx);
    data->y_percent = raw_to_percent(data->vry, center_vry);
    data->sw_state = gpio_get_level(JOYSTICK_SW) == 0;
    return ESP_OK;
}

bool joystick_get_latest(joystick_data_t *data)
{
    return data != NULL && reading_mailbox != NULL &&
           xQueuePeek(reading_mailbox, data, 0) == pdTRUE;
}

void joystick_task(void *pvParameters)
{
    (void)pvParameters;
    joystick_data_t data;
    uint32_t sample_count = 0;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        esp_err_t err = joystick_read(&data);
        if (err == ESP_OK) {
            xQueueOverwrite(reading_mailbox, &data);
            if (++sample_count >= 50) {
                ESP_LOGI(TAG, "X: %d raw/%d mV/%+d%%, Y: %d raw/%d mV/%+d%%, switch: %s",
                         data.vrx, data.vrx_mv, data.x_percent,
                         data.vry, data.vry_mv, data.y_percent,
                         data.sw_state ? "pressed" : "released");
                sample_count = 0;
            }
        } else {
            ESP_LOGW(TAG, "joystick_read failed: %s", esp_err_to_name(err));
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
    }
}
