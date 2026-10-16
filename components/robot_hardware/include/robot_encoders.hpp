#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    struct EncoderCounts
    {
        int motor_a = 0;
        int motor_b = 0;
    };

    esp_err_t init_encoders();
    esp_err_t read_encoder_counts(EncoderCounts& counts);
}
