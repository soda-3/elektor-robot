#pragma once

#include "esp_err.h"
#include "driver/i2c_master.h"

namespace robot_hardware
{
    esp_err_t init_i2c();
    i2c_master_bus_handle_t get_i2c_bus();
}