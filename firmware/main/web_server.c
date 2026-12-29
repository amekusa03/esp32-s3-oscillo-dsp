#include "web_server.h"

#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"

static const char *TAG = "web_server";

extern const uint8_t web_ui_html_start[] asm("_binary_web_ui_html_start");
extern const uint8_t web_ui_html_end[]   asm("_binary_web_ui_html_end");

#define MAX_WS_CLIENTS 4
#define WS_TX_BUF_SIZE 8192

static httpd_handle_t s_httpd = NULL;
static web_cmd_cb_t s_cmd_cb = NULL;
static int s_ws_fds[MAX_WS_CLIENTS] = { -1, -1, -1, -1 };
static SemaphoreHandle_t s_ws_mutex = NULL;

static char s_tx_buf[WS_TX_BUF_SIZE];
static size_t s_tx_len = 0;
static volatile bool s_tx_pending = false;

static void ws_add_client(int fd)
{
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] == fd) {
            xSemaphoreGive(s_ws_mutex);
            return;
        }
    }
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] < 0) {
            s_ws_fds[i] = fd;
            ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", fd);
            break;
        }
    }
    xSemaphoreGive(s_ws_mutex);
}

static void ws_remove_client(int fd)
{
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] == fd) {
            s_ws_fds[i] = -1;
            ESP_LOGI(TAG, "WebSocket client disconnected (fd=%d)", fd);
        }
    }
    xSemaphoreGive(s_ws_mutex);
}

bool web_server_has_clients(void)
{
    if (!s_ws_mutex) return false;
    bool any = false;
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] >= 0) {
            any = true;
            break;
        }
    }
    xSemaphoreGive(s_ws_mutex);
    return any;
}

static esp_err_t index_get_handler(httpd_req_t *req)
{
    const size_t html_len = (size_t)(web_ui_html_end - web_ui_html_start);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)web_ui_html_start, (ssize_t)html_len);
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        ws_add_client(httpd_req_to_sockfd(req));
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(ws_pkt));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;

    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        ws_remove_client(httpd_req_to_sockfd(req));
        return ret;
    }

    if (ws_pkt.len > 0 && ws_pkt.len < 128) {
        char cmd_buf[128];
        ws_pkt.payload = (uint8_t *)cmd_buf;
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret == ESP_OK && ws_pkt.type == HTTPD_WS_TYPE_TEXT) {
            cmd_buf[ws_pkt.len] = '\0';
            ESP_LOGI(TAG, "WS cmd: %s", cmd_buf);
            if (s_cmd_cb) {
                s_cmd_cb(cmd_buf);
            }
        }
    } else if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
        ws_remove_client(httpd_req_to_sockfd(req));
    }
    return ESP_OK;
}

static void ws_async_send_work(void *arg)
{
    if (!s_httpd) {
        s_tx_pending = false;
        return;
    }

    httpd_ws_frame_t pkt = {
        .final = true,
        .fragmented = false,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)s_tx_buf,
        .len = s_tx_len,
    };

    int fds[MAX_WS_CLIENTS];
    xSemaphoreTake(s_ws_mutex, portMAX_DELAY);
    memcpy(fds, s_ws_fds, sizeof(fds));
    xSemaphoreGive(s_ws_mutex);

    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (fds[i] >= 0) {
            if (httpd_ws_send_frame_async(s_httpd, fds[i], &pkt) != ESP_OK) {
                ws_remove_client(fds[i]);
            }
        }
    }
    s_tx_pending = false;
}

void web_server_broadcast_text(const char *data, size_t len)
{
    if (!s_httpd || s_tx_pending || !web_server_has_clients()) {
        return;
    }
    if (len == 0 || len >= WS_TX_BUF_SIZE) {
        return;
    }
    memcpy(s_tx_buf, data, len);
    s_tx_len = len;
    s_tx_pending = true;
    if (httpd_queue_work(s_httpd, ws_async_send_work, NULL) != ESP_OK) {
        s_tx_pending = false;
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "Station connected: " MACSTR, MAC2STR(ev->mac));
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "Station disconnected: " MACSTR, MAC2STR(ev->mac));
    }
}

static esp_err_t init_wifi_softap(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "nvs_flash_erase failed");
        ret = nvs_flash_init();
    }
    ESP_RETURN_ON_ERROR(ret, TAG, "nvs_flash_init failed");

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "esp_netif_init failed");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop failed");
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "esp_wifi_init failed");

    ESP_RETURN_ON_ERROR(
        esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL),
        TAG, "register wifi handler failed"
    );

    wifi_config_t wifi_cfg = { 0 };
    strncpy((char *)wifi_cfg.ap.ssid, WEB_AP_SSID, sizeof(wifi_cfg.ap.ssid) - 1);
    wifi_cfg.ap.ssid_len = strlen(WEB_AP_SSID);
    strncpy((char *)wifi_cfg.ap.password, WEB_AP_PASS, sizeof(wifi_cfg.ap.password) - 1);
    wifi_cfg.ap.channel = WEB_AP_CHANNEL;
    wifi_cfg.ap.max_connection = WEB_AP_MAX_CONN;
    wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_cfg.ap.pmf_cfg.required = false;

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "set AP mode failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg), TAG, "set AP config failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20), TAG, "set BW failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "esp_wifi_start failed");

    // ESP32-S3 SuperMini ceramic antenna fix: reduce TX power from 20 dBm to 8.5 dBm (34 * 0.25 dBm)
    // to prevent PA saturation / reflection and disable Wi-Fi power save.
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "set PS failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_max_tx_power(34), TAG, "set TX power failed");

    int8_t tx_pwr = 0;
    esp_wifi_get_max_tx_power(&tx_pwr);
    ESP_LOGI(TAG, "Wi-Fi SoftAP started! SSID='%s' PASS='%s' CH=%d TX=%.2fdBm -> http://192.168.4.1/",
             WEB_AP_SSID, WEB_AP_PASS, WEB_AP_CHANNEL, (float)tx_pwr * 0.25f);
    return ESP_OK;
}

esp_err_t web_server_start(web_cmd_cb_t cmd_cb)
{
    s_cmd_cb = cmd_cb;
    s_ws_mutex = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_ws_mutex != NULL, ESP_ERR_NO_MEM, TAG, "mutex failed");

    ESP_RETURN_ON_ERROR(init_wifi_softap(), TAG, "Wi-Fi SoftAP init failed");

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.core_id = 0;  // Pin HTTP/WebSocket server to Core 0 (Core 1 is for GDMA/DSP)
    config.max_open_sockets = 6;
    config.lru_purge_enable = true;

    ESP_RETURN_ON_ERROR(httpd_start(&s_httpd, &config), TAG, "httpd_start failed");

    static const httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_get_handler,
    };
    static const httpd_uri_t ws_uri = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .is_websocket = true,
    };

    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_httpd, &index_uri), TAG, "register / failed");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_httpd, &ws_uri), TAG, "register /ws failed");

    ESP_LOGI(TAG, "HTTP + WebSocket server running on Core 0 (ws://192.168.4.1/ws)");
    return ESP_OK;
}
