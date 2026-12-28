#include "robot_ota.hpp"
#include "package.hpp"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_sntp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include <cstdio>
#include <ctime>
#include <atomic>
#include <strings.h>

extern const uint8_t pub[] asm("_binary_release_public_pem_start");
extern const uint8_t pub_end[] asm("_binary_release_public_pem_end");

namespace robot_ota {
namespace {
constexpr char tag[]="robot_ota";
constexpr char releases[]="https://github.com/soda-3/elektor-robot/releases";
std::atomic<unsigned> pin{0};
std::atomic<uint32_t> expiry{0};
uint32_t seconds() { return esp_timer_get_time()/1000000; }

// Only the single dashboard task accesses the checked package and transfer buffer.
Header checked{};
uint8_t block[2048];

bool flag(uint8_t& value, bool write) {
    nvs_handle_t n;
    if (nvs_open_from_partition("identity","update",NVS_READWRITE,&n)!=ESP_OK) return false;
    esp_err_t e=write?nvs_set_u8(n,"hold",value):nvs_get_u8(n,"hold",&value);
    if (!write && e==ESP_ERR_NVS_NOT_FOUND) { value=0; e=ESP_OK; }
    if (write && e==ESP_OK) e=nvs_commit(n);
    nvs_close(n);
    return e==ESP_OK;
}

bool verify(const Header& h) {
    if (!sane(h)) return false;
    uint8_t hash[32];
    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    const bool valid=mbedtls_sha256(reinterpret_cast<const uint8_t*>(&h),64,hash,0)==0 &&
        mbedtls_pk_parse_public_key(&pk,pub,pub_end-pub)==0 &&
        mbedtls_pk_verify(&pk,MBEDTLS_MD_SHA256,hash,sizeof hash,h.signature,h.length)==0;
    mbedtls_pk_free(&pk);
    return valid;
}

bool clock_ready() {
    if (!esp_sntp_enabled()) {
        esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
        esp_sntp_setservername(0,"pool.ntp.org");
        esp_sntp_init();
    }
    for (int i=0;i<80 && time(nullptr)<1735689600;i++) vTaskDelay(pdMS_TO_TICKS(100));
    return time(nullptr)>=1735689600;
}

struct Source {
    esp_http_client_handle_t client=nullptr;
    int64_t deadline=esp_timer_get_time()+150000000;
    size_t total=0;
    static constexpr size_t max_url=4096;
    static char location[max_url];
    ~Source() { close(); }
    void close() {
        if (client) esp_http_client_cleanup(client);
        client=nullptr;
    }
    static esp_err_t event(esp_http_client_event_t* e) {
        if (e->event_id==HTTP_EVENT_ON_HEADER && !strcasecmp(e->header_key,"location")) {
            const char* url=e->header_value;
            if (strlen(url)<max_url) std::strcpy(location,url);
        }
        return ESP_OK;
    }
    bool open(const char* url) {
        if (!clock_ready()) return false;
        for (int hop=0;hop<5;hop++) {
            esp_http_client_config_t cfg{};
            cfg.url=url;
            cfg.crt_bundle_attach=esp_crt_bundle_attach;
            cfg.timeout_ms=10000;
            cfg.buffer_size=4096;
            cfg.buffer_size_tx=4096;
            cfg.disable_auto_redirect=true;
            cfg.event_handler=event;
            cfg.user_agent="Elektor-ESP32S3";
            client=esp_http_client_init(&cfg);
            if (!client) return false;
            location[0]=0;
            if (esp_http_client_open(client,0)!=ESP_OK) return false;
            const int64_t len=esp_http_client_fetch_headers(client);
            int status=esp_http_client_get_status_code(client);
            if (status==200 && len>0 && len<=0x300000+144) {
                total=len;
                return true;
            }
            close();
            if (status<300 || status>=400 ||
                (std::strncmp(location,"https://github.com/",19) &&
                 std::strncmp(location,"https://release-assets.githubusercontent.com/",45) &&
                 std::strncmp(location,"https://objects.githubusercontent.com/",38))) return false;
            url=location;
        }
        return false;
    }
    bool read(void* dst,size_t n) {
        auto* p=static_cast<char*>(dst);
        while (n) {
            if (esp_timer_get_time()>deadline) return false;
            int got=esp_http_client_read(client,p,n);
            if (got<=0) return false;
            n-=got;
            p+=got;
        }
        return true;
    }
};
char Source::location[Source::max_url];

bool install(Source& src,const Header& h) {
    auto* slot=esp_ota_get_next_update_partition(nullptr);
    if (!slot || h.size>slot->size || src.total!=sizeof(Header)+h.size) return false;
    esp_ota_handle_t handle;
    if (esp_ota_begin(slot,OTA_WITH_SEQUENTIAL_WRITES,&handle)!=ESP_OK) return false;
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    bool ok=mbedtls_sha256_starts(&ctx,0)==0;
    for (size_t remaining=h.size;ok && remaining;) {
        size_t n=remaining<sizeof block?remaining:sizeof block;
        ok=src.read(block,n) && !mbedtls_sha256_update(&ctx,block,n)
            && esp_ota_write(handle,block,n)==ESP_OK;
        remaining-=n;
    }
    uint8_t digest[32];
    ok=ok && !mbedtls_sha256_finish(&ctx,digest) && !std::memcmp(digest,h.hash,32);
    mbedtls_sha256_free(&ctx);
    src.close();
    if (!ok) { esp_ota_abort(handle); return false; }
    esp_app_desc_t desc{};
    if (esp_ota_end(handle)!=ESP_OK || esp_ota_get_partition_description(slot,&desc)!=ESP_OK ||
        std::strncmp(desc.project_name,"elektor_robot",sizeof desc.project_name) ||
        std::strncmp(desc.version,h.version,sizeof desc.version)) return false;
    uint8_t hold=1;
    return flag(hold,true) && esp_ota_set_boot_partition(slot)==ESP_OK;
}
}

unsigned code() { return seconds()<expiry.load()?pin.load():0; }

bool Boot::begin() {
    esp_ota_img_states_t state{};
    auto err=esp_ota_get_state_partition(esp_ota_get_running_partition(),&state);
    pending=err==ESP_OK && state==ESP_OTA_IMG_PENDING_VERIFY;
    if ((err!=ESP_OK && err!=ESP_ERR_NOT_FOUND) ||
        nvs_flash_init_partition("identity")!=ESP_OK) return false;
    uint8_t saved=0;
    if (!flag(saved,false)) return false;
    hold=pending || saved;
    return true;
}
bool Boot::confirm() {
    if (pending && esp_ota_mark_app_valid_cancel_rollback()!=ESP_OK) return false;
    pending=false;
    uint8_t clear=0;
    return flag(clear,true);
}
Boot::~Boot() {
    if (pending) {
        ESP_LOGE(tag,"Trial failed. Requesting rollback with motors disabled");
        esp_ota_mark_app_invalid_rollback_and_reboot();
    }
}

esp_err_t handle(httpd_req_t* r) {
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    auto fail=[r](const char* why) {
        httpd_resp_set_status(r,"409 Conflict");
        httpd_resp_sendstr(r,why);
        return ESP_FAIL; // Close on rejected requests.
    };
    char action[20]{};
    if (httpd_req_get_hdr_value_str(r,"X-Update",action,sizeof action)!=ESP_OK)
        return fail("Missing action");
    const bool check=!std::strcmp(action,"check");
    if (r->content_len) return fail("Firmware uploads are disabled");
    if (check) {
        static int64_t next_check=0;
        if (esp_timer_get_time()<next_check) return fail("Wait five seconds before checking again");
        next_check=esp_timer_get_time()+5000000;
        pin.store(0);
    } else {
        if (std::strcmp(action,"install")) return fail("Unknown request");
        char requested[16]{};
        char answer[8]{};
        const unsigned expected=pin.exchange(0);
        char wanted[12]{};
        std::snprintf(wanted,sizeof wanted,"%u",expected);
        if (!expected || seconds()>=expiry.load() ||
            httpd_req_get_hdr_value_str(r,"X-Version",requested,sizeof requested)!=ESP_OK ||
            std::strcmp(requested,checked.version) ||
            httpd_req_get_hdr_value_str(r,"X-Approval",answer,sizeof answer)!=ESP_OK ||
            std::strcmp(answer,wanted)) return fail("Invalid or expired LCD code. Check again.");
    }

    Source src{};
    char url[180];
    if (check) std::snprintf(url,sizeof url,"%s/latest/download/elektor.hdr",releases);
    else std::snprintf(url,sizeof url,"%s/download/v%s/elektor.ota",releases,checked.version);
    if (!src.open(url)) return fail("GitHub unavailable. Check internet, time sync and whether a release has been published.");
    Header h{};
    if (src.total<sizeof h || !src.read(&h,sizeof h) || !verify(h))
        return fail("Invalid or unsigned Elektor package");
    int64_t current=number(esp_app_get_description()->version);
    if (current<0 || number(h.version)<=current) return fail("No newer release available");
    if (check) {
        if (src.total!=sizeof h) return fail("Invalid header size");
        checked=h;
        expiry.store(seconds()+120);
        pin.store(100000+esp_random()%900000);
        return httpd_resp_sendstr(r,h.version);
    }
    if (std::memcmp(&checked,&h,sizeof h) || !install(src,h))
        return fail("Update failed or package changed. Check again.");
    httpd_resp_sendstr(r,"Restarting with motors off. Wait for the LCD, then reload.");
    vTaskDelay(pdMS_TO_TICKS(700));
    esp_restart();
    return ESP_OK;
}
}
