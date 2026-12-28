#include "https_identity.hpp"
#include "esp_log.h"
#include "esp_random.h"
#include "nvs.h"
#include "mbedtls/ecp.h"
#include "mbedtls/pk.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/sha256.h"
#include "mbedtls/x509_crt.h"
#include <cstring>

namespace robot_remote
{
    namespace
    {
        constexpr char tag[] = "robot_tls";

        // open_dashboard runs after esp_wifi_start, with RF entropy enabled.
        int random_bytes(void*, unsigned char* out, size_t size)
        {
            esp_fill_random(out, size);
            return 0;
        }

        esp_err_t generate(Identity& id)
        {
            mbedtls_pk_context key;
            mbedtls_x509write_cert cert;
            mbedtls_pk_init(&key);
            mbedtls_x509write_crt_init(&cert);
            unsigned char serial[16];
            esp_fill_random(serial, sizeof serial);
            serial[0] = (serial[0] & 0x7f) | 1;
            const char* name = "CN=Elektor-Robot";
            mbedtls_x509write_crt_set_version(&cert, MBEDTLS_X509_CRT_VERSION_3);
            mbedtls_x509write_crt_set_md_alg(&cert, MBEDTLS_MD_SHA256);
            mbedtls_x509write_crt_set_subject_key(&cert, &key);
            mbedtls_x509write_crt_set_issuer_key(&cert, &key);
            // A fresh robot may only have its own access point, without a clock.
            const bool ok =
                mbedtls_pk_setup(&key, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) == 0 &&
                mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(key),
                                    random_bytes, nullptr) == 0 &&
                mbedtls_x509write_crt_set_serial_raw(&cert, serial, sizeof serial) == 0 &&
                mbedtls_x509write_crt_set_subject_name(&cert, name) == 0 &&
                mbedtls_x509write_crt_set_issuer_name(&cert, name) == 0 &&
                mbedtls_x509write_crt_set_validity(&cert, "20250101000000", "20491231235959") == 0 &&
                mbedtls_x509write_crt_set_basic_constraints(&cert, 0, -1) == 0 &&
                mbedtls_x509write_crt_set_key_usage(&cert, MBEDTLS_X509_KU_DIGITAL_SIGNATURE) == 0 &&
                mbedtls_x509write_crt_pem(&cert, id.cert, sizeof id.cert, random_bytes, nullptr) == 0 &&
                mbedtls_pk_write_key_pem(&key, id.key, sizeof id.key) == 0;
            mbedtls_x509write_crt_free(&cert);
            mbedtls_pk_free(&key);
            if (!ok) return ESP_FAIL;
            id.cert_size = std::strlen(reinterpret_cast<const char*>(id.cert)) + 1;
            id.key_size = std::strlen(reinterpret_cast<const char*>(id.key)) + 1;
            return ESP_OK;
        }

        bool validate(const Identity& id)
        {
            if (!id.cert_size || id.cert_size > sizeof id.cert || id.cert[id.cert_size-1] ||
                !id.key_size || id.key_size > sizeof id.key || id.key[id.key_size-1]) return false;
            mbedtls_x509_crt cert;
            mbedtls_pk_context key;
            mbedtls_x509_crt_init(&cert);
            mbedtls_pk_init(&key);
            unsigned char hash[32];
            const bool ok =
                mbedtls_x509_crt_parse(&cert, id.cert, id.cert_size) == 0 &&
                mbedtls_pk_parse_key(&key, id.key, id.key_size, nullptr, 0, random_bytes, nullptr) == 0 &&
                mbedtls_pk_check_pair(&cert.pk, &key, random_bytes, nullptr) == 0 &&
                mbedtls_sha256(cert.raw.p, cert.raw.len, hash, 0) == 0;
            mbedtls_pk_free(&key);
            mbedtls_x509_crt_free(&cert);
            if (!ok) return false;
            constexpr char hex[] = "0123456789ABCDEF";
            char fingerprint[sizeof hash * 3];
            for (size_t i = 0; i < sizeof hash; ++i) {
                fingerprint[3*i] = hex[hash[i] >> 4];
                fingerprint[3*i+1] = hex[hash[i] & 15];
                fingerprint[3*i+2] = i == sizeof hash-1 ? '\0' : ':';
            }
            ESP_LOGI(tag, "Dashboard certificate SHA-256 %s", fingerprint);
            return true;
        }
    }

    esp_err_t load_identity(Identity& id)
    {
        nvs_handle_t n;
        esp_err_t err = nvs_open_from_partition("identity", "https", NVS_READWRITE, &n);
        if (err != ESP_OK) return err;
        size_t len = sizeof id;
        err = nvs_get_blob(n, "pair", &id, &len);
        const bool create = err == ESP_ERR_NVS_NOT_FOUND;
        if (create) {
            mbedtls_platform_zeroize(&id, sizeof id);
            err = generate(id);
        } else if (err == ESP_OK && len != sizeof id) {
            err = ESP_ERR_INVALID_SIZE;
        }
        // Never replace an unreadable identity or persist a mismatched pair.
        if (err == ESP_OK && !validate(id)) err = ESP_FAIL;
        if (create && err == ESP_OK) {
            err = nvs_set_blob(n, "pair", &id, sizeof id);
            if (err == ESP_OK) err = nvs_commit(n);
        }
        nvs_close(n);
        if (err != ESP_OK) mbedtls_platform_zeroize(&id, sizeof id);
        return err;
    }
}
