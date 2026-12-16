#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    esp_err_t init_display();
    esp_err_t enable_display_logging();
    void show_status(const char* state, const char* wifi, float supply_voltage,
                     const char* address = "", const char* code = "", bool ap = false);
}
