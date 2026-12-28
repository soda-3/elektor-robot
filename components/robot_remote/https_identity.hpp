#pragma once
#include <cstdint>
#include "esp_err.h"

namespace robot_remote
{
    // Keep the v0.2.1 NVS blob layout, including PEM terminators.
    struct Identity {
        uint8_t cert[1024], key[512];
        uint32_t cert_size, key_size;
    };
    static_assert(sizeof(Identity) == 1544);
    esp_err_t load_identity(Identity& identity);
}
