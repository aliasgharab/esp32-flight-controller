// Host stand-in for ESP-IDF's esp_err.h: just the codes flight_math.c returns.
#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_INVALID_ARG 0x102
