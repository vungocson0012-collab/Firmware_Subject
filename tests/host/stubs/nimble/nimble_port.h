#pragma once
#include "fc_runtime.h"

using esp_err_t = int;

inline esp_err_t nimble_port_init() { return ESP_OK; }
inline void nimble_port_run() {}
