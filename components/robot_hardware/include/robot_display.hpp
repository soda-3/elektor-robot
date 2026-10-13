#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    esp_err_t init_display();
    esp_err_t enable_display_logging();
}