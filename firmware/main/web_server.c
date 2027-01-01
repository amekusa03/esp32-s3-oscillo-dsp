#include "web_server.h"
#include "psram_recorder.h"

#include <stdio.h>
#include <stdlib.h>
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
#include "freertos/task.h"
#include "lwip/sockets.h"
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

// Decode DNS wire-format QNAME at buf[12..] into dotted lowercase string (e.g. "scope.lan").
// Returns index right after the terminating 0x00, or -1 on malformed packet.
static int dns_decode_qname(const uint8_t *buf, int len, char *out, size_t out_sz)
{
    int pos = 12;
    size_t oi = 0;
    while (pos < len) {
        uint8_t lab_len = buf[pos++];
        if (lab_len == 0) {
            if (oi < out_sz) out[oi] = '\0';
            return pos;
        }
        if ((lab_len & 0xC0) != 0 || pos + lab_len > len) {
            return -1; // compression pointer or truncated label not expected in QNAME
        }
        if (oi > 0) {
            if (oi + 1 >= out_sz) return -1;
            out[oi++] = '.';
        }
        if (oi + lab_len >= out_sz) return -1;
        for (int i = 0; i < lab_len; i++) {
            uint8_t c = buf[pos++];
            if (c >= 'A' && c <= 'Z') c = (uint8_t)(c - 'A' + 'a');
            out[oi++] = (char)c;
        }
    }
    return -1;
}

// Lightweight DNS responder (UDP port 53): resolves ONLY "scope.lan" -> 192.168.4.1.
// All other domains receive NXDOMAIN so background traffic is never hijacked.
static void dns_server_task(void *arg)
{
    (void)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "DNS socket create failed");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(53),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "DNS socket bind failed");
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Simple DNS running on UDP:53 (scope.lan -> 192.168.4.1, others -> NXDOMAIN)");

    uint8_t buf[512];
    char qname[128];
    for (;;) {
        struct sockaddr_in src_addr;
        socklen_t src_len = sizeof(src_addr);
        int len = recvfrom(sock, buf, sizeof(buf) - 16, 0, (struct sockaddr *)&src_addr, &src_len);
        if (len < 12) continue;

        // Standard DNS query only (QR=0) with at least 1 question
        if ((buf[2] & 0x80) != 0) continue;
        uint16_t qdcount = (uint16_t)((buf[4] << 8) | buf[5]);
        if (qdcount == 0) continue;

        int pos = dns_decode_qname(buf, len, qname, sizeof(qname));
        if (pos < 0 || pos + 4 > len) continue; // need QTYPE (2) + QCLASS (2)

        uint16_t qtype = (uint16_t)((buf[pos] << 8) | buf[pos + 1]);
        int q_end = pos + 4;
        bool is_scope = (strcmp(qname, "scope.lan") == 0);

        // Build DNS response header
        buf[2] = 0x84; // QR=1 (response), AA=1 (authoritative), RD=0
        buf[4] = 0x00; buf[5] = 0x01; // QDCOUNT = 1
        buf[8] = 0x00; buf[9] = 0x00; // NSCOUNT = 0
        buf[10] = 0x00; buf[11] = 0x00; // ARCOUNT = 0

        int resp_len = q_end;
        if (!is_scope) {
            // Return NXDOMAIN (RCODE=3) for any domain other than scope.lan
            buf[3] = 0x03;
            buf[6] = 0x00; buf[7] = 0x00; // ANCOUNT = 0
        } else if (qtype == 1 || qtype == 255) { // A or ANY -> 192.168.4.1
            buf[3] = 0x00; // NOERROR
            buf[6] = 0x00; buf[7] = 0x01; // ANCOUNT = 1
            static const uint8_t ans[16] = {
                0xC0, 0x0C,             // Name pointer to offset 12
                0x00, 0x01,             // TYPE = A
                0x00, 0x01,             // CLASS = IN
                0x00, 0x00, 0x00, 0x3C, // TTL = 60s
                0x00, 0x04,             // RDLENGTH = 4
                192, 168, 4, 1          // RDATA = 192.168.4.1
            };
            memcpy(&buf[q_end], ans, sizeof(ans));
            resp_len = q_end + (int)sizeof(ans);
        } else {
            // For AAAA etc. on scope.lan, return NOERROR with 0 answers so clients use IPv4
            buf[3] = 0x00;
            buf[6] = 0x00; buf[7] = 0x00;
        }

        sendto(sock, buf, resp_len, 0, (struct sockaddr *)&src_addr, src_len);
    }
}

static esp_err_t rec_csv_get_handler(httpd_req_t *req)
{
    psram_rec_status_t st;
    psram_rec_get_status(&st);

    // Freeze automatically if currently running so exported CSV is coherent
    if (st.state == REC_STATE_RUNNING) {
        psram_rec_trigger(0);
        psram_rec_get_status(&st);
    }

    // Default export last 32768 samples (~1.2s @ 27kSPS); optional ?all=1 exports full 262144 samples
    uint32_t max_export = 32768;
    char qbuf[32];
    if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
        if (strstr(qbuf, "all=1") != NULL) {
            max_export = st.valid_samples;
        }
    }
    uint32_t start = (st.valid_samples > max_export) ? (st.valid_samples - max_export) : 0;
    uint32_t total = st.valid_samples - start;

    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"esp32s3_psram_capture.csv\"");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char hdr[96];
    int hlen = snprintf(hdr, sizeof(hdr), "# fs_hz=%lu,samples=%lu,in_psram=%d\nidx,time_ms,ch1_mv,btl_mv\n",
                        (unsigned long)st.sample_rate_hz, (unsigned long)total, st.in_psram ? 1 : 0);
    httpd_resp_send_chunk(req, hdr, hlen);

    static int16_t s_ch1_blk[128];
    static int32_t s_btl_blk[128];
    static char s_csv_chunk[4096];

    const float ms_per_sample = (st.sample_rate_hz > 0) ? (1000.0f / (float)st.sample_rate_hz) : 0.0f;
    uint32_t sent = 0;
    while (sent < total) {
        size_t got = psram_rec_read_snapshot(start + sent, 128, s_ch1_blk, s_btl_blk);
        if (got == 0) break;

        size_t pos = 0;
        for (size_t i = 0; i < got; i++) {
            uint32_t idx = sent + (uint32_t)i;
            int n = snprintf(s_csv_chunk + pos, sizeof(s_csv_chunk) - pos,
                             "%lu,%.3f,%d,%ld\n",
                             (unsigned long)idx,
                             (float)idx * ms_per_sample,
                             (int)s_ch1_blk[i],
                             (long)s_btl_blk[i]);
            if (n > 0 && pos + (size_t)n < sizeof(s_csv_chunk)) {
                pos += (size_t)n;
            }
        }
        if (httpd_resp_send_chunk(req, s_csv_chunk, (ssize_t)pos) != ESP_OK) {
            return ESP_FAIL;
        }
        sent += (uint32_t)got;
    }

    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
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
    static const httpd_uri_t csv_uri = {
        .uri = "/rec.csv",
        .method = HTTP_GET,
        .handler = rec_csv_get_handler,
    };

    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_httpd, &index_uri), TAG, "register / failed");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_httpd, &ws_uri), TAG, "register /ws failed");
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(s_httpd, &csv_uri), TAG, "register /rec.csv failed");

    xTaskCreatePinnedToCore(dns_server_task, "dns_srv", 3072, NULL, 3, NULL, 0);

    ESP_LOGI(TAG, "HTTP + WebSocket + DNS server running on Core 0 (http://scope.lan/ | http://192.168.4.1/)");
    return ESP_OK;
}
