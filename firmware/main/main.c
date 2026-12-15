#include <math.h>
#include <stdio.h>
#include "adc_sampler.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "app_main";

typedef struct {
    float avg_mv;
    float min_mv;
    float max_mv;
    float vpp_mv;
    float ac_rms_mv;
} signal_stats_t;

static signal_stats_t compute_stats(const float *buf, uint16_t n)
{
    signal_stats_t st = { 0 };
    if (n == 0) {
        return st;
    }

    float sum = 0.0f;
    float vmin = buf[0];
    float vmax = buf[0];
    for (uint16_t i = 0; i < n; i++) {
        const float v = buf[i];
        sum += v;
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }
    const float avg = sum / (float)n;

    float sq_sum = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        const float d = buf[i] - avg;
        sq_sum += d * d;
    }

    st.avg_mv = avg;
    st.min_mv = vmin;
    st.max_mv = vmax;
    st.vpp_mv = vmax - vmin;
    st.ac_rms_mv = sqrtf(sq_sum / (float)n);
    return st;
}

static void console_mode_task(void *arg)
{
    ESP_LOGI(TAG, "Console commands: '1' = 1ch 80kSPS, '2' = 2ch BTL 40kSPSx2, '3' = 3ch 27kSPSx3");
    while (true) {
        int c = fgetc(stdin);
        if (c == '1') {
            adc_sampler_set_mode(ADC_MODE_1CH_FAST);
        } else if (c == '2') {
            adc_sampler_set_mode(ADC_MODE_2CH_BTL);
        } else if (c == '3') {
            adc_sampler_set_mode(ADC_MODE_3CH_ALL);
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== esp32-s3-oscillo-dsp (Issue #3: GDMA 1-3ch ADC Sampler) ===");

    adc_sampler_config_t cfg = {
        .initial_mode = ADC_MODE_3CH_ALL,
        .btl_gain_ratio = 1.0f,
        .task_priority = configMAX_PRIORITIES - 2,
        .core_id = 1,  // Pin ADC/DSP acquisition to Core 1
    };

    QueueHandle_t frame_queue = NULL;
    ESP_ERROR_CHECK(adc_sampler_init(&cfg, &frame_queue));
    ESP_ERROR_CHECK(adc_sampler_start());

    xTaskCreatePinnedToCore(console_mode_task, "console_cmd", 2048, NULL, 2, NULL, 0);

    int64_t last_log_us = esp_timer_get_time();
    uint32_t frames_in_window = 0;

    while (true) {
        adc_frame_t *frame = NULL;
        if (xQueueReceive(frame_queue, &frame, pdMS_TO_TICKS(500)) != pdTRUE || frame == NULL) {
            continue;
        }
        frames_in_window++;

        const int64_t now_us = esp_timer_get_time();
        if (now_us - last_log_us >= 1000000) {
            const float dt_sec = (float)(now_us - last_log_us) / 1e6f;
            const float fps = (float)frames_in_window / dt_sec;
            const float eff_ksps = (fps * (float)frame->count) / 1000.0f;

            ESP_LOGI(TAG, "[%s] %.1f fps (eff %.1f kSPS/ch, seq=%lu)",
                     adc_sampler_mode_name(frame->mode),
                     fps, eff_ksps, (unsigned long)frame->seq);

            if (frame->has_ch1) {
                signal_stats_t s1 = compute_stats(frame->ch1_mv, frame->count);
                ESP_LOGI(TAG, "  CH1 (GPIO1): avg=%.1fmV  Vpp=%.1fmV  AC_rms=%.1fmV  [%.0f..%.0f mV]%s",
                         s1.avg_mv, s1.vpp_mv, s1.ac_rms_mv, s1.min_mv, s1.max_mv,
                         frame->ch1_clipped ? "  [CLIP!]" : "");
            }
            if (frame->has_ch2_btl) {
                signal_stats_t sp = compute_stats(frame->ch2p_mv, frame->count);
                signal_stats_t sm = compute_stats(frame->ch2m_mv, frame->count);
                signal_stats_t sb = compute_stats(frame->ch2_btl_mv, frame->count);
                ESP_LOGI(TAG, "  CH2+ (GPIO2): avg=%.1fmV  CH2- (GPIO3): avg=%.1fmV%s",
                         sp.avg_mv, sm.avg_mv, frame->ch2_clipped ? "  [CLIP!]" : "");
                ESP_LOGI(TAG, "  CH2 BTL (x21): avg=%.2fV  Vpp=%.2fV  AC_rms=%.2fV",
                         sb.avg_mv / 1000.0f, sb.vpp_mv / 1000.0f, sb.ac_rms_mv / 1000.0f);
            }

            last_log_us = now_us;
            frames_in_window = 0;
        }
    }
}
