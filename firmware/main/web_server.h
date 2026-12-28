#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WEB_AP_SSID      "ESP32S3-DSP-Scope"
#define WEB_AP_PASS      "12345678"
#define WEB_AP_CHANNEL   6
#define WEB_AP_MAX_CONN  4

typedef void (*web_cmd_cb_t)(const char *cmd);

esp_err_t web_server_start(web_cmd_cb_t cmd_cb);
bool web_server_has_clients(void);
void web_server_broadcast_text(const char *data, size_t len);

#ifdef __cplusplus
}
#endif
