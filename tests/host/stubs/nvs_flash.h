#pragma once
#include "fc_runtime.h"

using esp_err_t = int;
constexpr esp_err_t ESP_ERR_NVS_NO_FREE_PAGES = 0x110D;
constexpr esp_err_t ESP_ERR_NVS_NEW_VERSION_FOUND = 0x1110;

inline esp_err_t nvs_flash_init() { return ESP_OK; }
inline esp_err_t nvs_flash_erase() { return ESP_OK; }
