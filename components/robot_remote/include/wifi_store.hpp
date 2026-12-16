#pragma once
#include "esp_err.h"

namespace robot_remote
{
    struct Credentials
    {
        char ap_password[17] = {};
        char ssid[33] = {};
        char passphrase[64] = {};
    };

    esp_err_t load_credentials(Credentials& data);
    esp_err_t save_credentials(const Credentials& data);
    void random_password(char (&password)[17]);
}
