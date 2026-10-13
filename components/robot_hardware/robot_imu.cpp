#include "robot_imu.hpp"
#include "robot_i2c.hpp"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include <cstdint>

namespace robot_hardware
{
    static i2c_master_dev_handle_t imu_handle = nullptr;

    esp_err_t init_imu()
    {
        i2c_master_bus_handle_t bus = get_i2c_bus();

        if (bus == nullptr)
        {
            return ESP_ERR_INVALID_STATE;
        }

        i2c_device_config_t config = {};
        config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        config.device_address = 0x68;
        config.scl_speed_hz = 100000;

        esp_err_t result =
            i2c_master_bus_add_device(bus, &config, &imu_handle);

        if (result != ESP_OK)
        {
            return result;
        }

        uint8_t identity_register = 0x75;
        uint8_t identity = 0;

        result = i2c_master_transmit_receive(
            imu_handle,
            &identity_register, 1,
            &identity, 1,
            100
        );

        if (result != ESP_OK)
        {
            return result;
        }

        ESP_LOGD("robot_imu", "Sensor identity: 0x%02X",
                 static_cast<unsigned int>(identity));

        if (identity != 0x68)
        {
            return ESP_ERR_INVALID_RESPONSE;
        }

        return ESP_OK;
    }
}