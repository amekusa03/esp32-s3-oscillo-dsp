#include <math.h>
#include <stdio.h>
#include <string.h>
#include "adc_sampler.h"
#include "dsp_fft.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "app_main";

static volatile dsp_window_t s_fft_window = DSP_WINDOW_HANN;
static volatile bool s_run_bench_req = false;
static volatile bool s_zero_btl_req = false;

// 2 x 512-sample accumulation buffers for 1024-pt real-time FFT
static float s_ch1_ring[DSP_FFT_RT_SIZE];
static float s_btl_ring[DSP_FFT_RT_SIZE];
static dsp_fft_result_t s_fft_ch1;
static dsp_fft_result_t s_fft_btl;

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
    ESP_LOGI(TAG, "Console: '1'=1ch 80k, '2'=2ch BTL, '3'=3ch, 'w'=Hann/Blackman, 'z'=Zero BTL, 'b'=Bench+THD test");
    while (true) {
        int c = fgetc(stdin);
        if (c == '1') {
            adc_sampler_set_mode(ADC_MODE_1CH_FAST);
        } else if (c == '2') {
            adc_sampler_set_mode(ADC_MODE_2CH_BTL);
        } else if (c == '3') {
            adc_sampler_set_mode(ADC_MODE_3CH_ALL);
        } else if (c == 'w' || c == 'W') {
            s_fft_window = (s_fft_window == DSP_WINDOW_HANN) ? DSP_WINDOW_BLACKMAN : DSP_WINDOW_HANN;
            ESP_LOGI(TAG, "FFT window switched to: %s", dsp_fft_window_name(s_fft_window));
        } else if (c == 'z' || c == 'Z') {
            s_zero_btl_req = true;
        } else if (c == 'b' || c == 'B') {
            s_run_bench_req = true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== esp32-s3-oscillo-dsp (Issue #3+#4+#5: GDMA + PIE SIMD FFT + THD+N) ===");

    ESP_ERROR_CHECK(dsp_fft_init());
    dsp_fft_run_benchmark();
    dsp_fft_run_thd_self_test();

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
    uint8_t half_idx = 0;
    bool ring_ready = false;

    while (true) {
        if (s_run_bench_req) {
            s_run_bench_req = false;
            dsp_fft_run_benchmark();
            dsp_fft_run_thd_self_test();
        }

        adc_frame_t *frame = NULL;
        if (xQueueReceive(frame_queue, &frame, pdMS_TO_TICKS(500)) != pdTRUE || frame == NULL) {
            continue;
        }
        frames_in_window++;

        if (s_zero_btl_req && frame->has_ch2_btl) {
            s_zero_btl_req = false;
            signal_stats_t sb = compute_stats(frame->ch2_btl_mv, frame->count);
            float new_off = adc_sampler_get_btl_offset_mv() + sb.avg_mv;
            adc_sampler_set_btl_offset_mv(new_off);
            ESP_LOGI(TAG, "BTL Zero-offset calibrated: %.2f V", new_off / 1000.0f);
        }

        // Stitch two 512-sample frames into 1024-sample FFT buffer
        const size_t offset = (size_t)half_idx * ADC_FRAME_SAMPLES;
        if (frame->has_ch1) {
            memcpy(&s_ch1_ring[offset], frame->ch1_mv, ADC_FRAME_SAMPLES * sizeof(float));
        }
        if (frame->has_ch2_btl) {
            memcpy(&s_btl_ring[offset], frame->ch2_btl_mv, ADC_FRAME_SAMPLES * sizeof(float));
        }
        half_idx ^= 1;
        if (half_idx == 0) {
            ring_ready = true;
        }

        const int64_t now_us = esp_timer_get_time();
        if (ring_ready && (now_us - last_log_us >= 1000000)) {
            const float dt_sec = (float)(now_us - last_log_us) / 1e6f;
            const float fps = (float)frames_in_window / dt_sec;
            const float eff_ksps = (fps * (float)frame->count) / 1000.0f;
            const dsp_window_t win = s_fft_window;

            ESP_LOGI(TAG, "[%s] %.1f fps (eff %.1f kSPS/ch, win=%s, seq=%lu)",
                     adc_sampler_mode_name(frame->mode),
                     fps, eff_ksps, dsp_fft_window_name(win), (unsigned long)frame->seq);

            if (frame->has_ch1) {
                signal_stats_t s1 = compute_stats(frame->ch1_mv, frame->count);
                dsp_fft_compute_1024(s_ch1_ring, frame->sample_rate_per_ch_hz, win, &s_fft_ch1);
                if (s_fft_ch1.thd_valid) {
                    ESP_LOGI(TAG, "  CH1 (GPIO1): avg=%.1fmV Vpp=%.1fmV rms=%.1fmV clip=%.1f%% | f1=%.1fHz (%.1fdBV) THD=%.2f%% THD+N=%.2f%% (%lldus)",
                             s1.avg_mv, s1.vpp_mv, s1.ac_rms_mv, frame->ch1_clip_pct,
                             s_fft_ch1.peak_freq_hz, s_fft_ch1.peak_dbv,
                             s_fft_ch1.thd_pct, s_fft_ch1.thd_n_pct, (long long)s_fft_ch1.elapsed_us);
                } else {
                    ESP_LOGI(TAG, "  CH1 (GPIO1): avg=%.1fmV Vpp=%.1fmV rms=%.1fmV clip=%.1f%% | peak=%.0fHz (%.1fdBV, no tone) (%lldus)",
                             s1.avg_mv, s1.vpp_mv, s1.ac_rms_mv, frame->ch1_clip_pct,
                             s_fft_ch1.peak_freq_hz, s_fft_ch1.peak_dbv, (long long)s_fft_ch1.elapsed_us);
                }
            }
            if (frame->has_ch2_btl) {
                signal_stats_t sb = compute_stats(frame->ch2_btl_mv, frame->count);
                dsp_fft_compute_1024(s_btl_ring, frame->sample_rate_per_ch_hz, win, &s_fft_btl);
                if (s_fft_btl.thd_valid) {
                    ESP_LOGI(TAG, "  CH2 BTL(x23): avg=%.2fV Vpp=%.2fV rms=%.2fV clip=%.1f%% | f1=%.1fHz (%.1fdBV) THD=%.2f%% THD+N=%.2f%% (%lldus)",
                             sb.avg_mv / 1000.0f, sb.vpp_mv / 1000.0f, sb.ac_rms_mv / 1000.0f, frame->ch2_clip_pct,
                             s_fft_btl.peak_freq_hz, s_fft_btl.peak_dbv,
                             s_fft_btl.thd_pct, s_fft_btl.thd_n_pct, (long long)s_fft_btl.elapsed_us);
                } else {
                    ESP_LOGI(TAG, "  CH2 BTL(x23): avg=%.2fV Vpp=%.2fV rms=%.2fV clip=%.1f%% | peak=%.0fHz (%.1fdBV, no tone) (%lldus)",
                             sb.avg_mv / 1000.0f, sb.vpp_mv / 1000.0f, sb.ac_rms_mv / 1000.0f, frame->ch2_clip_pct,
                             s_fft_btl.peak_freq_hz, s_fft_btl.peak_dbv, (long long)s_fft_btl.elapsed_us);
                }
            }

            last_log_us = now_us;
            frames_in_window = 0;
        }
    }
}
