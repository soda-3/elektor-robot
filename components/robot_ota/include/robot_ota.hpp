#pragma once
#include "esp_http_server.h"
namespace robot_ota {
struct Boot {
    bool pending = false;
    bool hold = false;
    bool begin();
    bool confirm();
    ~Boot();
};
unsigned code();
esp_err_t handle(httpd_req_t* req);
}
