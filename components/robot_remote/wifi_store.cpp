#include "wifi_store.hpp"
#include "bootloader_random.h"
#include "esp_random.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <cstring>

namespace robot_remote
{
    namespace
    {
        constexpr char record[] = "network";
        nvs_handle_t store = 0;
    }

    void random_password(char (&password)[17])
    {
        constexpr char alphabet[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
        esp_fill_random(password, 16);
        for (int i = 0; i < 16; ++i) password[i] = alphabet[password[i] & 31];
        password[16] = 0;
    }

    esp_err_t save_credentials(const Credentials& data)
    {
        const esp_err_t result = nvs_set_blob(store, record, &data, sizeof(data));
        return result == ESP_OK ? nvs_commit(store) : result;
    }

    esp_err_t load_credentials(Credentials& data)
    {
        esp_err_t result = nvs_flash_init();
        if (result != ESP_OK) return result;
        result = nvs_open("robot_remote", NVS_READWRITE, &store);
        if (result != ESP_OK) return result;

        size_t size = sizeof(data);
        result = nvs_get_blob(store, record, &data, &size);
        if (result == ESP_ERR_NVS_NOT_FOUND)
        {
            data = {};
            // On first boot the radio is still off.
            bootloader_random_enable();
            random_password(data.ap_password);
            bootloader_random_disable();
            result = save_credentials(data);
        }
        else if (result == ESP_OK && size != sizeof(data)) return ESP_ERR_INVALID_SIZE;
        if (result != ESP_OK) return result;
        if (strnlen(data.ap_password, 17) != 16 || data.ssid[32] || data.passphrase[63])
            return ESP_ERR_INVALID_STATE;

        // Keep the network handle open for dashboard changes. Leave calibration alone.
        result = nvs_erase_key(store, "ap_password");
        if (result == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
        return result == ESP_OK ? nvs_commit(store) : result;
    }
}
