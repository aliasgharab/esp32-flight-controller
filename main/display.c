/**
 * @file display.c
 * @author Ali Asghar BUndookwalla (aliasgharab53@gmail.com)
 * @brief SSD1306 128x64 OLED driver and telemetry task
 * @version 0.1
 * @date 2026-10-02
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "display.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "gpio_driver.h"
#include "i2c_driver.h"
#include "imu_driver.h"
#include "joystick_driver.h"
#include "pid.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define DISPLAY_WIDTH 128
#define DISPLAY_HEIGHT 64
#define DISPLAY_PAGES (DISPLAY_HEIGHT / 8)
#define DISPLAY_I2C_ADDRESS_PRIMARY 0x3C
#define DISPLAY_I2C_ADDRESS_ALTERNATE 0x3D
#define GLYPH_WIDTH 3
#define GLYPH_HEIGHT 5
/** @brief Horizontal advance per character at scale 1: glyph plus one blank column. */
#define CHAR_ADVANCE (GLYPH_WIDTH + 1)

/** @brief Artificial-horizon box in the top-right corner, outline included. */
#define HORIZON_LEFT 84
#define HORIZON_TOP 0
#define HORIZON_SIZE 44
#define HORIZON_PIXELS_PER_DEG 0.5f

/** @brief A sample older than this is shown as an IMU error. */
#define IMU_STALE_US 100000

static const char *TAG = "DISPLAY";
static i2c_master_dev_handle_t display_handle;
/** @brief SSD1306 page-layout framebuffer; one bit per pixel. */
static uint8_t framebuffer[DISPLAY_WIDTH * DISPLAY_PAGES];

/**
 * @brief 3x5 font from ' ' to 'Z'; each row's low three bits are left-to-right pixels
 *
 * Characters without an entry are all-zero and render blank.
 */
static const uint8_t font_3x5['Z' - ' ' + 1][GLYPH_HEIGHT] = {
    ['%' - ' '] = {5, 1, 2, 4, 5},
    ['+' - ' '] = {0, 2, 7, 2, 0},
    ['-' - ' '] = {0, 0, 7, 0, 0},
    ['.' - ' '] = {0, 0, 0, 0, 2},
    ['/' - ' '] = {1, 1, 2, 4, 4},
    ['0' - ' '] = {7, 5, 5, 5, 7},
    ['1' - ' '] = {2, 6, 2, 2, 7},
    ['2' - ' '] = {6, 1, 2, 4, 7},
    ['3' - ' '] = {6, 1, 2, 1, 6},
    ['4' - ' '] = {5, 5, 7, 1, 1},
    ['5' - ' '] = {7, 4, 6, 1, 6},
    ['6' - ' '] = {3, 4, 7, 5, 7},
    ['7' - ' '] = {7, 1, 2, 2, 2},
    ['8' - ' '] = {7, 5, 7, 5, 7},
    ['9' - ' '] = {7, 5, 7, 1, 6},
    [':' - ' '] = {0, 2, 0, 2, 0},
    ['A' - ' '] = {2, 5, 7, 5, 5},
    ['B' - ' '] = {6, 5, 6, 5, 6},
    ['C' - ' '] = {3, 4, 4, 4, 3},
    ['D' - ' '] = {6, 5, 5, 5, 6},
    ['E' - ' '] = {7, 4, 6, 4, 7},
    ['F' - ' '] = {7, 4, 6, 4, 4},
    ['G' - ' '] = {3, 4, 5, 5, 3},
    ['H' - ' '] = {5, 5, 7, 5, 5},
    ['I' - ' '] = {7, 2, 2, 2, 7},
    ['J' - ' '] = {1, 1, 1, 5, 2},
    ['K' - ' '] = {5, 5, 6, 5, 5},
    ['L' - ' '] = {4, 4, 4, 4, 7},
    ['M' - ' '] = {5, 7, 7, 5, 5},
    ['N' - ' '] = {6, 5, 5, 5, 5},
    ['O' - ' '] = {2, 5, 5, 5, 2},
    ['P' - ' '] = {6, 5, 6, 4, 4},
    ['Q' - ' '] = {2, 5, 5, 6, 3},
    ['R' - ' '] = {6, 5, 6, 5, 5},
    ['S' - ' '] = {3, 4, 2, 1, 6},
    ['T' - ' '] = {7, 2, 2, 2, 2},
    ['U' - ' '] = {5, 5, 5, 5, 7},
    ['V' - ' '] = {5, 5, 5, 5, 2},
    ['W' - ' '] = {5, 5, 7, 7, 5},
    ['X' - ' '] = {5, 5, 2, 5, 5},
    ['Y' - ' '] = {5, 5, 2, 2, 2},
    ['Z' - ' '] = {7, 1, 2, 4, 7},
};

static void set_pixel(int x, int y)
{
    if (x < 0 || x >= DISPLAY_WIDTH || y < 0 || y >= DISPLAY_HEIGHT) {
        return;
    }

    size_t index = (size_t)(y / 8) * DISPLAY_WIDTH + x;
    framebuffer[index] |= (uint8_t)(1U << (y % 8));
}

static void draw_character(int x, int y, char character, int scale)
{
    if (character < ' ' || character > 'Z') {
        return;
    }
    const uint8_t *rows = font_3x5[character - ' '];

    for (int row = 0; row < GLYPH_HEIGHT; row++) {
        for (int column = 0; column < GLYPH_WIDTH; column++) {
            if ((rows[row] & (1U << (GLYPH_WIDTH - 1 - column))) == 0) {
                continue;
            }
            for (int dy = 0; dy < scale; dy++) {
                for (int dx = 0; dx < scale; dx++) {
                    set_pixel(x + column * scale + dx, y + row * scale + dy);
                }
            }
        }
    }
}

/** @brief Draw text at 1x (4 px per character) or 2x (8 px per character) scale. */
static void draw_text(int x, int y, const char *text, int scale)
{
    while (*text != '\0' && x + GLYPH_WIDTH * scale <= DISPLAY_WIDTH) {
        draw_character(x, y, *text++, scale);
        x += CHAR_ADVANCE * scale;
    }
}

static void draw_rect_outline(int left, int top, int width, int height)
{
    for (int x = left; x < left + width; x++) {
        set_pixel(x, top);
        set_pixel(x, top + height - 1);
    }
    for (int y = top; y < top + height; y++) {
        set_pixel(left, y);
        set_pixel(left + width - 1, y);
    }
}

/**
 * @brief Draw an attitude indicator: horizon line, dotted ground, and fixed aircraft mark
 *
 * Each interior pixel is classified by its signed distance from the horizon,
 * so the line has no gaps at any roll angle and is clipped to the box for free.
 * Rolling right tilts the horizon counterclockwise; pitching up moves it down.
 */
static void draw_horizon(float pitch_deg, float roll_deg)
{
    draw_rect_outline(HORIZON_LEFT, HORIZON_TOP, HORIZON_SIZE, HORIZON_SIZE);

    const float degrees_to_radians = 0.0174532925f;
    float sin_roll = sinf(roll_deg * degrees_to_radians);
    float cos_roll = cosf(roll_deg * degrees_to_radians);
    float offset = pitch_deg * HORIZON_PIXELS_PER_DEG;
    int center_x = HORIZON_LEFT + HORIZON_SIZE / 2;
    int center_y = HORIZON_TOP + HORIZON_SIZE / 2;

    for (int y = HORIZON_TOP + 1; y < HORIZON_TOP + HORIZON_SIZE - 1; y++) {
        for (int x = HORIZON_LEFT + 1; x < HORIZON_LEFT + HORIZON_SIZE - 1; x++) {
            // Distance along the ground-pointing normal (sin, cos); positive is ground.
            float distance = (x - center_x) * sin_roll + (y - center_y) * cos_roll - offset;
            if (fabsf(distance) < 0.7f || (distance > 0.0f && (x + y) % 4 == 0 && y % 2 == 0)) {
                set_pixel(x, y);
            }
        }
    }

    for (int dx = 4; dx <= 10; dx++) {
        set_pixel(center_x - dx, center_y);
        set_pixel(center_x + dx, center_y);
    }
    set_pixel(center_x, center_y);
    set_pixel(center_x, center_y - 1);
}

static esp_err_t send_commands(const uint8_t *commands, size_t length)
{
    uint8_t packet[32];
    if (length + 1 > sizeof(packet)) {
        return ESP_ERR_INVALID_SIZE;
    }
    packet[0] = 0x00;
    memcpy(&packet[1], commands, length);

    if (!i2c_lock(pdMS_TO_TICKS(100))) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit(display_handle, packet, length + 1, 500);
    i2c_unlock();
    return err;
}

static esp_err_t flush_framebuffer(void)
{
    uint8_t command_packet[] = {0x00, 0x00, 0x00, 0x10};
    uint8_t data_packet[DISPLAY_WIDTH + 1];
    data_packet[0] = 0x40;

    // Hold the shared-bus mutex across the complete frame so IMU transactions
    // cannot interleave with page and data writes.
    if (!i2c_lock(pdMS_TO_TICKS(100))) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = ESP_OK;
    for (uint8_t page = 0; page < DISPLAY_PAGES && err == ESP_OK; page++) {
        command_packet[1] = (uint8_t)(0xB0 | page);
        err = i2c_master_transmit(display_handle, command_packet, sizeof(command_packet), 500);
        if (err == ESP_OK) {
            memcpy(&data_packet[1], &framebuffer[page * DISPLAY_WIDTH], DISPLAY_WIDTH);
            err = i2c_master_transmit(display_handle, data_packet, sizeof(data_packet), 500);
        }
    }

    i2c_unlock();
    return err;
}

/**
 * @brief Probe common SSD1306 addresses, register the device, and initialize it
 * @return ESP_OK when initialization and the initial frame transfer succeed
 */
esp_err_t display_init(void)
{
    static const uint16_t address_candidates[] = {
        DISPLAY_I2C_ADDRESS_PRIMARY,
        DISPLAY_I2C_ADDRESS_ALTERNATE,
    };
    uint16_t detected_address = 0;
    esp_err_t err = ESP_ERR_NOT_FOUND;

    for (size_t index = 0; index < sizeof(address_candidates) / sizeof(address_candidates[0]); index++) {
        if (!i2c_lock(pdMS_TO_TICKS(100))) {
            return ESP_ERR_TIMEOUT;
        }
        err = i2c_master_probe(i2c_get_bus_handle(), address_candidates[index], 100);
        i2c_unlock();

        if (err == ESP_OK) {
            detected_address = address_candidates[index];
            break;
        }
        if (err != ESP_ERR_NOT_FOUND) {
            return err;
        }
    }
    if (detected_address == 0) {
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t device_config = {
        .device_address = detected_address,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(
        i2c_get_bus_handle(), &device_config, &display_handle);
    if (err != ESP_OK) {
        return err;
    }

    static const uint8_t init_commands[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF,
    };

    err = send_commands(init_commands, sizeof(init_commands));
    if (err == ESP_OK) {
        memset(framebuffer, 0, sizeof(framebuffer));
        err = flush_framebuffer();
    }
    if (err != ESP_OK) {
        i2c_master_bus_rm_device(display_handle);
        display_handle = NULL;
    } else {
        ESP_LOGI(TAG, "SSD1306 detected at I2C address 0x%02X", detected_address);
    }
    return err;
}

/**
 * @brief Refresh the telemetry screen at 10 Hz
 * @param pvParameters Unused; pass NULL
 *
 * Layout: pitch/roll/yaw in large text on the left, attitude indicator on the
 * right, then PID output, joystick position, and mode/arm/IMU status in small
 * text. All data comes from the IMU, joystick, and PID mailboxes; this task
 * never reads the IMU.
 */
void display_task(void *pvParameters)
{
    (void)pvParameters;
    imu_sample_t imu_sample;
    joystick_data_t stick;
    pid_output_t pid_output = {0};
    char line[33];
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bool imu_ok = imu_get_latest(&imu_sample) &&
                      esp_timer_get_time() - imu_sample.timestamp_us < IMU_STALE_US;

        memset(framebuffer, 0, sizeof(framebuffer));
        if (imu_ok) {
            const imu_attitude_t *attitude = &imu_sample.attitude;
            snprintf(line, sizeof(line), "P %+.1f", attitude->pitch_deg);
            draw_text(0, 0, line, 2);
            snprintf(line, sizeof(line), "R %+.1f", attitude->roll_deg);
            draw_text(0, 14, line, 2);
            snprintf(line, sizeof(line), "Y %+.1f", attitude->yaw_deg);
            draw_text(0, 28, line, 2);
            draw_horizon(attitude->pitch_deg, attitude->roll_deg);
        } else {
            draw_text(0, 14, "IMU ERROR", 2);
            draw_rect_outline(HORIZON_LEFT, HORIZON_TOP, HORIZON_SIZE, HORIZON_SIZE);
        }

        // Kept to 21 characters so it ends before the horizon box at x = 84.
        if (pid_get_latest(&pid_output) && pid_output.active) {
            snprintf(line, sizeof(line), "OUT R%+04d P%+04d Y%+04d",
                     (int)pid_output.roll, (int)pid_output.pitch, (int)pid_output.yaw);
        } else {
            snprintf(line, sizeof(line), "OUT --");
        }
        draw_text(0, 40, line, 1);

        if (joystick_get_latest(&stick)) {
            snprintf(line, sizeof(line), "STK X%+04d Y%+04d M%+04d", stick.x_percent,
                     stick.y_percent, pid_output.active ? (int)pid_output.motor : 0);
        } else {
            snprintf(line, sizeof(line), "STK --");
        }
        draw_text(0, 48, line, 1);

        snprintf(line, sizeof(line), "%-9s %-8s IMU %s",
                 gpio_get_flight_mode() == FLIGHT_MODE_STABILIZE ? "STABILIZE" : "MANUAL",
                 gpio_is_armed() ? "ARMED" : "DISARMED",
                 imu_ok ? "OK" : "ERR");
        draw_text(0, 57, line, 1);

        esp_err_t err = flush_framebuffer();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Display update failed: %s", esp_err_to_name(err));
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));
    }
}
