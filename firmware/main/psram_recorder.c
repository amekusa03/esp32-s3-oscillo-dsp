#include "psram_recorder.h"

#include <math.h>
#include <string.h>
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "psram_rec";

typedef struct {
    int16_t ch1_mv;     // CH1 calibrated mV (0..3300 mV)
    int16_t btl_10mv;   // CH2 BTL in 10 mV units (-327.6V .. +327.6V)
} rec_sample_t;

static rec_sample_t *s_ring = NULL;
static uint32_t s_capacity = 0;
static bool s_in_psram = false;

static SemaphoreHandle_t s_mutex = NULL;
static psram_rec_state_t s_state = REC_STATE_RUNNING;
static uint32_t s_write_idx = 0;
static uint32_t s_valid_samples = 0;
static uint32_t s_post_remaining = 0;
static uint32_t s_sample_rate_hz = 27000;

static inline int16_t clamp_i16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lroundf(v);
}

esp_err_t psram_rec_init(void)
{
    s_mutex = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_mutex != NULL, ESP_ERR_NO_MEM, TAG, "mutex failed");

    const size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    const size_t req_bytes = (size_t)PSRAM_REC_CAPACITY_SAMPLES * sizeof(rec_sample_t);

    if (psram_free >= req_bytes) {
        s_ring = (rec_sample_t *)heap_caps_malloc(req_bytes, MALLOC_CAP_SPIRAM);
        if (s_ring != NULL) {
            s_capacity = PSRAM_REC_CAPACITY_SAMPLES;
            s_in_psram = true;
            memset(s_ring, 0, req_bytes);
            ESP_LOGI(TAG, "PSRAM ring buffer allocated: %lu KB (%lu samples, free PSRAM=%lu KB)",
                     (unsigned long)(req_bytes / 1024),
                     (unsigned long)s_capacity,
                     (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
            return ESP_OK;
        }
    }

    // Fallback to small SRAM buffer if PSRAM is unavailable
    const uint32_t fallback_samples = 4096;
    s_ring = (rec_sample_t *)heap_caps_malloc(fallback_samples * sizeof(rec_sample_t), MALLOC_CAP_INTERNAL);
    ESP_RETURN_ON_FALSE(s_ring != NULL, ESP_ERR_NO_MEM, TAG, "fallback alloc failed");
    s_capacity = fallback_samples;
    s_in_psram = false;
    ESP_LOGW(TAG, "PSRAM unavailable (free=%lu B), using %lu-sample SRAM fallback",
             (unsigned long)psram_free, (unsigned long)s_capacity);
    return ESP_OK;
}

void psram_rec_push_frame(const float *ch1_mv, bool has_ch1,
                          const float *btl_mv, bool has_btl,
                          uint16_t count, uint32_t sample_rate_hz)
{
    if (!s_ring || !s_mutex || count == 0) {
        return;
    }

    if (xSemaphoreTake(s_mutex, 0) != pdTRUE) {
        return;  // Don't block DSP loop while CSV export is reading
    }

    if (s_state == REC_STATE_FROZEN) {
        xSemaphoreGive(s_mutex);
        return;
    }

    s_sample_rate_hz = sample_rate_hz;

    for (uint16_t i = 0; i < count; i++) {
        rec_sample_t *dst = &s_ring[s_write_idx];
        dst->ch1_mv = has_ch1 ? clamp_i16(ch1_mv[i]) : 0;
        dst->btl_10mv = has_btl ? clamp_i16(btl_mv[i] * 0.1f) : 0;

        s_write_idx++;
        if (s_write_idx >= s_capacity) {
            s_write_idx = 0;
        }
        if (s_valid_samples < s_capacity) {
            s_valid_samples++;
        }

        if (s_state == REC_STATE_POST_TRIG) {
            if (s_post_remaining > 0) {
                s_post_remaining--;
            }
            if (s_post_remaining == 0) {
                s_state = REC_STATE_FROZEN;
                ESP_LOGI(TAG, "PSRAM snapshot FROZEN (%lu samples @ %lu Hz = %.2f s)",
                         (unsigned long)s_valid_samples,
                         (unsigned long)s_sample_rate_hz,
                         (float)s_valid_samples / (float)(s_sample_rate_hz ? s_sample_rate_hz : 1));
                break;
            }
        }
    }

    xSemaphoreGive(s_mutex);
}

void psram_rec_trigger(uint32_t post_samples)
{
    if (!s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (post_samples == 0) {
        s_state = REC_STATE_FROZEN;
        ESP_LOGI(TAG, "PSRAM manual freeze (%lu samples @ %lu Hz)",
                 (unsigned long)s_valid_samples, (unsigned long)s_sample_rate_hz);
    } else {
        s_post_remaining = (post_samples < s_capacity) ? post_samples : (s_capacity / 2);
        s_state = REC_STATE_POST_TRIG;
        ESP_LOGI(TAG, "PSRAM post-trigger armed (%lu post samples)", (unsigned long)s_post_remaining);
    }
    xSemaphoreGive(s_mutex);
}

void psram_rec_arm(void)
{
    if (!s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_write_idx = 0;
    s_valid_samples = 0;
    s_post_remaining = 0;
    s_state = REC_STATE_RUNNING;
    ESP_LOGI(TAG, "PSRAM ring buffer re-armed (RUNNING)");
    xSemaphoreGive(s_mutex);
}

void psram_rec_get_status(psram_rec_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    out->state = s_state;
    out->in_psram = s_in_psram;
    out->capacity_samples = s_capacity;
    out->valid_samples = s_valid_samples;
    out->sample_rate_hz = s_sample_rate_hz;
    out->free_psram_kb = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024);
    xSemaphoreGive(s_mutex);
}

size_t psram_rec_read_snapshot(uint32_t start_idx, size_t max_count,
                               int16_t *out_ch1_mv, int32_t *out_btl_mv)
{
    if (!s_ring || !s_mutex || !out_ch1_mv || !out_btl_mv || max_count == 0) {
        return 0;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (start_idx >= s_valid_samples) {
        xSemaphoreGive(s_mutex);
        return 0;
    }

    const uint32_t oldest = (s_valid_samples < s_capacity) ? 0 : s_write_idx;
    size_t n = s_valid_samples - start_idx;
    if (n > max_count) n = max_count;

    uint32_t pos = (oldest + start_idx) % s_capacity;
    for (size_t i = 0; i < n; i++) {
        out_ch1_mv[i] = s_ring[pos].ch1_mv;
        out_btl_mv[i] = (int32_t)s_ring[pos].btl_10mv * 10;
        pos++;
        if (pos >= s_capacity) pos = 0;
    }

    xSemaphoreGive(s_mutex);
    return n;
}
