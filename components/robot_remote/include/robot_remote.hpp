#pragma once

#include "esp_err.h"

namespace robot_remote
{
    struct Status
    {
        bool running = false;
        bool stopped = false;
        bool fault = false;
        bool forward_blocked = false;
        float tilt_deg = 0.0f;
        float startup_voltage = 0.0f;
    };

    esp_err_t init_wifi_ap();
    esp_err_t start_dashboard();
    // 'D' ends phone motion in neutral. Only 'S' requests motor shutdown.
    char read_command();
    void block_phone_forward();
    void update_status(const Status& status);
}