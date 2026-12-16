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
    };

    enum class NetworkMode { Starting, Connecting, Home, AccessPoint, Failed };
    struct NetworkInfo
    {
        NetworkMode mode = NetworkMode::Starting;
        char name[33] = {};
        char address[16] = {};
        char ap_password[17] = {};
        bool join_failed = false;
        bool save_failed = false;
    };

    esp_err_t start_network_manager();
    NetworkInfo network_status();
    // 'D' ends phone motion in neutral. Only 'S' requests motor shutdown.
    char read_command();
    void block_phone_forward();
    bool client_connected();
    // A zero reading marks the front range as unavailable.
    void update_front_distance(float distance_cm);
    void update_supply_voltage(float volts);
    bool read_status(Status& status);
    void update_status(const Status& status);
}
