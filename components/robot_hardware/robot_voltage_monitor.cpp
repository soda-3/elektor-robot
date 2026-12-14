#include "robot_voltage_monitor.hpp"
#include "robot_i2c.hpp"
#include "driver/i2c_master.h"
#include <cstdint>

namespace robot_hardware
{
    static i2c_master_dev_handle_t voltage_monitor_handle = nullptr;

    esp_err_t init_voltage_monitor()
    {
        i2c_master_bus_handle_t bus = get_i2c_bus();

        if (bus == nullptr)
        {
            return ESP_ERR_INVALID_STATE;
        }

        esp_err_t result = i2c_master_probe(bus, 0x40, 100);

        if (result != ESP_OK)
        {
            return result;
        }

        i2c_device_config_t config = {};
        config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        config.device_address = 0x40;
        config.scl_speed_hz = 100000;

        return i2c_master_bus_add_device(
            bus, &config, &voltage_monitor_handle);
    }

    esp_err_t read_supply_voltage(float& voltage, int timeout_ms)
    {
        if (voltage_monitor_handle == nullptr)
        {
            return ESP_ERR_INVALID_STATE;
        }

        uint8_t register_address = 0x02;
        uint8_t data[2] = {};

        esp_err_t result = i2c_master_transmit_receive(
            voltage_monitor_handle,
            &register_address, 1,
            data, 2,
            timeout_ms
        );

        if (result != ESP_OK)
        {
            return result;
        }

        uint16_t raw_value =
            (static_cast<uint16_t>(data[0]) << 8) | data[1];

        voltage = static_cast<float>(raw_value >> 3) * 0.004f;

        return ESP_OK;
    }
}
