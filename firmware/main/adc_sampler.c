#include "adc_sampler.h"

#include <string.h>
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_continuous.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

static const char *TAG = "adc_sampler";

#define ADC_DMA_READ_LEN        (1024 * SOC_ADC_DIGI_DATA_BYTES_PER_CONV)
#define ADC_DMA_STORE_BUF_SIZE  (ADC_DMA_READ_LEN * 4)
#define ADC_FRAME_POOL_COUNT    4

typedef struct {
    uint32_t total_freq_hz;
    uint32_t per_ch_freq_hz;
    uint8_t num_channels;
    adc_channel_t channels[3];
} mode_spec_t;

static const mode_spec_t k_mode_specs[] = {
    [ADC_MODE_1CH_FAST] = {
        .total_freq_hz = 80000,
        .per_ch_freq_hz = 80000,
        .num_channels = 1,
        .channels = { ADC_SAMPLER_CH1_CHANNEL },
    },
    [ADC_MODE_2CH_BTL] = {
        .total_freq_hz = 80000,
        .per_ch_freq_hz = 40000,
        .num_channels = 2,
        .channels = { ADC_SAMPLER_CH2P_CHANNEL, ADC_SAMPLER_CH2M_CHANNEL },
    },
    [ADC_MODE_3CH_ALL] = {
        .total_freq_hz = 81000,
        .per_ch_freq_hz = 27000,
        .num_channels = 3,
        .channels = { ADC_SAMPLER_CH1_CHANNEL, ADC_SAMPLER_CH2P_CHANNEL, ADC_SAMPLER_CH2M_CHANNEL },
    },
};

static adc_continuous_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_cali_enabled = false;

static TaskHandle_t s_task_handle = NULL;
static QueueHandle_t s_frame_queue = NULL;
static SemaphoreHandle_t s_ctrl_mutex = NULL;

static volatile adc_sampler_mode_t s_mode = ADC_MODE_3CH_ALL;
static volatile adc_sampler_mode_t s_pending_mode = ADC_MODE_3CH_ALL;
static volatile bool s_mode_change_req = false;
static volatile bool s_want_running = false;
static volatile float s_btl_gain_ratio = 1.0f;
static volatile float s_btl_offset_mv = 0.0f;
static volatile bool s_running = false;
static uint32_t s_frame_seq = 0;

// Static zero-copy frame pool passed as (adc_frame_t *) via FreeRTOS queue
static adc_frame_t s_frame_pool[ADC_FRAME_POOL_COUNT];
static uint8_t s_pool_idx = 0;
static uint8_t s_dma_buf[ADC_DMA_READ_LEN];

static bool IRAM_ATTR s_conv_done_cb(adc_continuous_handle_t handle,
                                     const adc_continuous_evt_data_t *edata,
                                     void *user_data)
{
    BaseType_t must_yield = pdFALSE;
    if (s_task_handle != NULL) {
        vTaskNotifyGiveFromISR(s_task_handle, &must_yield);
    }
    return (must_yield == pdTRUE);
}

static inline float raw_to_mv(int raw)
{
    if (s_cali_enabled && s_cali_handle != NULL) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(s_cali_handle, raw, &mv) == ESP_OK) {
            return (float)mv;
        }
    }
    // Fallback linear estimate if eFuse calibration is unavailable
    return ((float)raw / 4095.0f) * 3100.0f;
}

static esp_err_t init_calibration(void)
{
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    esp_err_t ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle);
    if (ret == ESP_OK) {
        s_cali_enabled = true;
        ESP_LOGI(TAG, "ADC1 curve-fitting calibration enabled (12 dB / 12-bit)");
        return ESP_OK;
    }
    ESP_LOGW(TAG, "Curve-fitting calibration unavailable (%s), using fallback linear scale", esp_err_to_name(ret));
#else
    ESP_LOGW(TAG, "ADC curve-fitting scheme not supported on this target");
#endif
    s_cali_enabled = false;
    return ESP_OK;
}

static esp_err_t configure_adc_for_mode(adc_sampler_mode_t mode)
{
    const mode_spec_t *spec = &k_mode_specs[mode];
    adc_digi_pattern_config_t patterns[3] = { 0 };

    for (uint8_t i = 0; i < spec->num_channels; i++) {
        patterns[i].atten = ADC_ATTEN_DB_12;
        patterns[i].channel = spec->channels[i] & 0x7;
        patterns[i].unit = ADC_UNIT_1;
        patterns[i].bit_width = ADC_BITWIDTH_12;
    }

    adc_continuous_config_t dig_cfg = {
        .sample_freq_hz = spec->total_freq_hz,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
        .pattern_num = spec->num_channels,
        .adc_pattern = patterns,
    };

    ESP_RETURN_ON_ERROR(adc_continuous_config(s_adc_handle, &dig_cfg), TAG, "adc_continuous_config failed");
    s_mode = mode;
    ESP_LOGI(TAG, "Configured mode=%s (total=%lu Hz, per_ch=%lu Hz, ch=%u)",
             adc_sampler_mode_name(mode),
             (unsigned long)spec->total_freq_hz,
             (unsigned long)spec->per_ch_freq_hz,
             spec->num_channels);
    return ESP_OK;
}

static void adc_sampler_task(void *arg)
{
    uint16_t idx_ch1 = 0;
    uint16_t idx_ch2p = 0;
    uint16_t idx_ch2m = 0;
    uint16_t clip_cnt_ch1 = 0;
    uint16_t clip_cnt_ch2 = 0;

    adc_frame_t *cur = &s_frame_pool[s_pool_idx];
    memset(cur, 0, sizeof(*cur));

    while (true) {
        // Wait for GDMA conversion-done notification (or start/stop/mode-change request)
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));

        // ALL adc_continuous_start/stop/config calls MUST happen on this single owner task
        // because ESP-IDF adc_continuous acquires/releases a FreeRTOS mutex internally.
        if (s_want_running && !s_running && !s_mode_change_req) {
            if (adc_continuous_start(s_adc_handle) == ESP_OK) {
                s_running = true;
                ESP_LOGI(TAG, "ADC continuous GDMA started");
            }
        } else if (!s_want_running && s_running) {
            s_running = false;
            adc_continuous_stop(s_adc_handle);
            ESP_LOGI(TAG, "ADC continuous GDMA stopped");
        }

        if (s_mode_change_req) {
            const adc_sampler_mode_t target_mode = s_pending_mode;
            s_mode_change_req = false;
            if (s_running) {
                s_running = false;
                adc_continuous_stop(s_adc_handle);
            }
            adc_continuous_flush_pool(s_adc_handle);
            if (configure_adc_for_mode(target_mode) == ESP_OK && s_want_running) {
                if (adc_continuous_start(s_adc_handle) == ESP_OK) {
                    s_running = true;
                }
            }
            idx_ch1 = idx_ch2p = idx_ch2m = 0;
            clip_cnt_ch1 = clip_cnt_ch2 = 0;
            cur->ch1_clipped = false;
            cur->ch2_clipped = false;
            continue;
        }

        if (!s_running) {
            idx_ch1 = idx_ch2p = idx_ch2m = 0;
            clip_cnt_ch1 = clip_cnt_ch2 = 0;
            continue;
        }

        uint32_t out_len = 0;
        esp_err_t ret = adc_continuous_read(s_adc_handle, s_dma_buf, sizeof(s_dma_buf), &out_len, 0);
        if (ret != ESP_OK || out_len == 0) {
            continue;
        }

        const adc_sampler_mode_t mode = s_mode;
        const mode_spec_t *spec = &k_mode_specs[mode];
        const bool want_ch1 = (mode == ADC_MODE_1CH_FAST || mode == ADC_MODE_3CH_ALL);
        const bool want_ch2 = (mode == ADC_MODE_2CH_BTL || mode == ADC_MODE_3CH_ALL);
        const float btl_ratio = s_btl_gain_ratio;
        const float btl_offset = s_btl_offset_mv;

        for (uint32_t offset = 0; offset + SOC_ADC_DIGI_DATA_BYTES_PER_CONV <= out_len;
             offset += SOC_ADC_DIGI_DATA_BYTES_PER_CONV) {
            const adc_digi_output_data_t *p = (const adc_digi_output_data_t *)&s_dma_buf[offset];
            if (p->type2.unit != ADC_UNIT_1) {
                continue;
            }
            const uint32_t ch = p->type2.channel;
            const int raw = p->type2.data;
            const float mv = raw_to_mv(raw);
            const bool clipped = (mv <= (float)ADC_CLIP_LOW_MV || mv >= (float)ADC_CLIP_HIGH_MV);

            if (ch == ADC_SAMPLER_CH1_CHANNEL && want_ch1 && idx_ch1 < ADC_FRAME_SAMPLES) {
                cur->ch1_mv[idx_ch1++] = mv;
                if (clipped) {
                    cur->ch1_clipped = true;
                    clip_cnt_ch1++;
                }
            } else if (ch == ADC_SAMPLER_CH2P_CHANNEL && want_ch2 && idx_ch2p < ADC_FRAME_SAMPLES) {
                cur->ch2p_mv[idx_ch2p++] = mv;
                if (clipped) {
                    cur->ch2_clipped = true;
                    clip_cnt_ch2++;
                }
            } else if (ch == ADC_SAMPLER_CH2M_CHANNEL && want_ch2 && idx_ch2m < ADC_FRAME_SAMPLES) {
                cur->ch2m_mv[idx_ch2m++] = mv;
                if (clipped) {
                    cur->ch2_clipped = true;
                    clip_cnt_ch2++;
                }
            }

            const bool ch1_ready = !want_ch1 || (idx_ch1 >= ADC_FRAME_SAMPLES);
            const bool ch2_ready = !want_ch2 || (idx_ch2p >= ADC_FRAME_SAMPLES && idx_ch2m >= ADC_FRAME_SAMPLES);

            if (ch1_ready && ch2_ready) {
                cur->mode = mode;
                cur->sample_rate_per_ch_hz = spec->per_ch_freq_hz;
                cur->seq = ++s_frame_seq;
                cur->timestamp_us = esp_timer_get_time();
                cur->count = ADC_FRAME_SAMPLES;
                cur->has_ch1 = want_ch1;
                cur->has_ch2_btl = want_ch2;
                cur->ch1_clip_pct = ((float)clip_cnt_ch1 * 100.0f) / (float)ADC_FRAME_SAMPLES;
                cur->ch2_clip_pct = ((float)clip_cnt_ch2 * 100.0f) / (float)(ADC_FRAME_SAMPLES * 2);

                if (want_ch2) {
                    for (uint16_t i = 0; i < ADC_FRAME_SAMPLES; i++) {
                        cur->ch2_btl_mv[i] = ((cur->ch2p_mv[i] - cur->ch2m_mv[i] * btl_ratio) * ADC_BTL_DIVIDER_SCALE) - btl_offset;
                    }
                }

                // Non-blocking publish to downstream queue (drop oldest if consumer is slower)
                adc_frame_t *to_send = cur;
                if (xQueueSend(s_frame_queue, &to_send, 0) != pdTRUE) {
                    adc_frame_t *dropped = NULL;
                    xQueueReceive(s_frame_queue, &dropped, 0);
                    xQueueSend(s_frame_queue, &to_send, 0);
                }

                // Advance to next frame slot in static pool
                s_pool_idx = (uint8_t)((s_pool_idx + 1) % ADC_FRAME_POOL_COUNT);
                cur = &s_frame_pool[s_pool_idx];
                cur->ch1_clipped = false;
                cur->ch2_clipped = false;
                idx_ch1 = idx_ch2p = idx_ch2m = 0;
                clip_cnt_ch1 = clip_cnt_ch2 = 0;
            }
        }
    }
}

esp_err_t adc_sampler_init(const adc_sampler_config_t *cfg, QueueHandle_t *out_frame_queue)
{
    ESP_RETURN_ON_FALSE(cfg != NULL && out_frame_queue != NULL, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    s_ctrl_mutex = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_ctrl_mutex != NULL, ESP_ERR_NO_MEM, TAG, "Failed to create mutex");

    s_frame_queue = xQueueCreate(ADC_FRAME_POOL_COUNT - 1, sizeof(adc_frame_t *));
    ESP_RETURN_ON_FALSE(s_frame_queue != NULL, ESP_ERR_NO_MEM, TAG, "Failed to create frame queue");

    s_btl_gain_ratio = (cfg->btl_gain_ratio > 0.0f) ? cfg->btl_gain_ratio : 1.0f;

    ESP_RETURN_ON_ERROR(init_calibration(), TAG, "Calibration init failed");

    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = ADC_DMA_STORE_BUF_SIZE,
        .conv_frame_size = ADC_DMA_READ_LEN,
        .flags = {
            .flush_pool = 1,
        },
    };
    ESP_RETURN_ON_ERROR(adc_continuous_new_handle(&handle_cfg, &s_adc_handle), TAG, "adc_continuous_new_handle failed");

    ESP_RETURN_ON_ERROR(configure_adc_for_mode(cfg->initial_mode), TAG, "Initial ADC config failed");

    adc_continuous_evt_cbs_t cbs = {
        .on_conv_done = s_conv_done_cb,
    };
    ESP_RETURN_ON_ERROR(adc_continuous_register_event_callbacks(s_adc_handle, &cbs, NULL),
                        TAG, "Register callbacks failed");

    BaseType_t ok = xTaskCreatePinnedToCore(
        adc_sampler_task,
        "adc_sampler",
        4096,
        NULL,
        cfg->task_priority,
        &s_task_handle,
        cfg->core_id
    );
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "Failed to create adc_sampler task");

    *out_frame_queue = s_frame_queue;
    return ESP_OK;
}

esp_err_t adc_sampler_start(void)
{
    s_want_running = true;
    if (s_task_handle != NULL) {
        xTaskNotifyGive(s_task_handle);
    }
    return ESP_OK;
}

esp_err_t adc_sampler_stop(void)
{
    s_want_running = false;
    if (s_task_handle != NULL) {
        xTaskNotifyGive(s_task_handle);
    }
    return ESP_OK;
}

esp_err_t adc_sampler_set_mode(adc_sampler_mode_t mode)
{
    ESP_RETURN_ON_FALSE(mode <= ADC_MODE_3CH_ALL, ESP_ERR_INVALID_ARG, TAG, "Invalid mode");

    // Non-blocking request executed safely by Core 1 adc_sampler_task between DMA reads
    s_pending_mode = mode;
    s_mode_change_req = true;
    if (s_task_handle != NULL) {
        xTaskNotifyGive(s_task_handle);
    }
    return ESP_OK;
}

adc_sampler_mode_t adc_sampler_get_mode(void)
{
    return s_mode;
}

void adc_sampler_set_btl_gain_ratio(float ratio)
{
    if (ratio > 0.5f && ratio < 2.0f) {
        s_btl_gain_ratio = ratio;
    }
}

void adc_sampler_set_btl_offset_mv(float offset_mv)
{
    s_btl_offset_mv = offset_mv;
}

float adc_sampler_get_btl_offset_mv(void)
{
    return s_btl_offset_mv;
}

const char *adc_sampler_mode_name(adc_sampler_mode_t mode)
{
    switch (mode) {
        case ADC_MODE_1CH_FAST: return "1CH_FAST (GPIO1 @ 80kSPS)";
        case ADC_MODE_2CH_BTL:  return "2CH_BTL (GPIO2-GPIO3 @ 40kSPSx2)";
        case ADC_MODE_3CH_ALL:  return "3CH_ALL (GPIO1..3 @ 27kSPSx3)";
        default:                return "UNKNOWN";
    }
}
