#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    esp_err_t init_voltage_monitor();
    esp_err_t read_supply_voltage(float& voltage, int timeout_ms = 100);
}
