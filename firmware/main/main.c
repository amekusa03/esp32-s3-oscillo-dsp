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
#include "psram_recorder.h"
#include "web_server.h"

static const char *TAG = "app_main";

#define WS_WAVE_PTS      256
#define WS_FFT_BINS      256
#define WS_INTERVAL_US   80000  // ~12.5 fps WebSocket stream

static volatile dsp_window_t s_fft_window = DSP_WINDOW_HANN;
static volatile bool s_run_bench_req = false;
static volatile bool s_zero_btl_req = false;
static volatile bool s_usb_stream_on = false;
static volatile bool s_usb_dump_req = false;

// 2 x 512-sample accumulation buffers for 1024-pt real-time FFT
static float s_ch1_ring[DSP_FFT_RT_SIZE];
static float s_btl_ring[DSP_FFT_RT_SIZE];
static dsp_fft_result_t s_fft_ch1;
static dsp_fft_result_t s_fft_btl;
static char s_json_buf[8192];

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

// Find rising-edge crossing of signal mean within first 256 samples for stable scope trace
static uint16_t find_trigger_index(const float *buf, uint16_t len, float level)
{
    if (len <= WS_WAVE_PTS + 2) {
        return 0;
    }
    const uint16_t max_start = len - WS_WAVE_PTS;
    for (uint16_t i = 1; i < max_start; i++) {
        if (buf[i - 1] < level && buf[i] >= level) {
            return i;
        }
    }
    return 0;
}

static size_t append_channel_json(char *dst, size_t cap, size_t pos,
                                  const char *key,
                                  const float *wave_buf, uint16_t wave_len,
                                  const signal_stats_t *st,
                                  float clip_pct,
                                  const dsp_fft_result_t *fft)
{
    const uint16_t trig = find_trigger_index(wave_buf, wave_len, st->avg_mv);
    int n = snprintf(dst + pos, cap - pos,
                     "\"%s\":{\"avg\":%.1f,\"vpp\":%.1f,\"rms\":%.1f,\"clip\":%.1f,"
                     "\"f1\":%.1f,\"pk\":%.1f,\"thdOk\":%d,\"thd\":%.2f,\"thdn\":%.2f,\"us\":%lld,\"w\":[",
                     key, st->avg_mv, st->vpp_mv, st->ac_rms_mv, clip_pct,
                     fft->peak_freq_hz, fft->peak_dbv,
                     fft->thd_valid ? 1 : 0, fft->thd_pct, fft->thd_n_pct,
                     (long long)fft->elapsed_us);
    if (n <= 0 || pos + (size_t)n >= cap) return pos;
    pos += (size_t)n;

    for (uint16_t i = 0; i < WS_WAVE_PTS; i++) {
        n = snprintf(dst + pos, cap - pos, "%s%.0f", (i ? "," : ""), wave_buf[trig + i]);
        if (n <= 0 || pos + (size_t)n >= cap) return pos;
        pos += (size_t)n;
    }

    n = snprintf(dst + pos, cap - pos, "],\"f\":[");
    if (n <= 0 || pos + (size_t)n >= cap) return pos;
    pos += (size_t)n;

    // Peak-hold downsample 512 FFT bins -> 256 bins for compact Wi-Fi streaming
    for (uint16_t i = 0; i < WS_FFT_BINS; i++) {
        const float d0 = fft->mag_dbv[2 * i];
        const float d1 = fft->mag_dbv[2 * i + 1];
        const float db = (d0 > d1) ? d0 : d1;
        n = snprintf(dst + pos, cap - pos, "%s%.1f", (i ? "," : ""), db);
        if (n <= 0 || pos + (size_t)n >= cap) return pos;
        pos += (size_t)n;
    }

    n = snprintf(dst + pos, cap - pos, "]}");
    if (n > 0 && pos + (size_t)n < cap) pos += (size_t)n;
    return pos;
}

static void on_web_cmd(const char *cmd)
{
    if (strcmp(cmd, "mode:1") == 0) {
        adc_sampler_set_mode(ADC_MODE_1CH_FAST);
    } else if (strcmp(cmd, "mode:2") == 0) {
        adc_sampler_set_mode(ADC_MODE_2CH_BTL);
    } else if (strcmp(cmd, "mode:3") == 0) {
        adc_sampler_set_mode(ADC_MODE_3CH_ALL);
    } else if (strcmp(cmd, "win:hann") == 0) {
        s_fft_window = DSP_WINDOW_HANN;
    } else if (strcmp(cmd, "win:blackman") == 0) {
        s_fft_window = DSP_WINDOW_BLACKMAN;
    } else if (strcmp(cmd, "zero:btl") == 0) {
        s_zero_btl_req = true;
    } else if (strcmp(cmd, "rec:trig") == 0) {
        // Capture 1/4 buffer post-trigger (3/4 pre-trigger + 1/4 post-trigger)
        psram_rec_trigger(PSRAM_REC_CAPACITY_SAMPLES / 4);
    } else if (strcmp(cmd, "rec:arm") == 0) {
        psram_rec_arm();
    }
}

static void usb_dump_psram_csv(void)
{
    psram_rec_status_t st;
    psram_rec_get_status(&st);
    if (st.state == REC_STATE_RUNNING) {
        psram_rec_trigger(0);
        psram_rec_get_status(&st);
    }

    const uint32_t max_rows = 16384;
    const uint32_t start = (st.valid_samples > max_rows) ? (st.valid_samples - max_rows) : 0;
    const uint32_t total = st.valid_samples - start;
    const float ms_per_sample = (st.sample_rate_hz > 0) ? (1000.0f / (float)st.sample_rate_hz) : 0.0f;

    printf("===CSV_BEGIN fs_hz=%lu samples=%lu in_psram=%d===\n",
           (unsigned long)st.sample_rate_hz, (unsigned long)total, st.in_psram ? 1 : 0);
    printf("idx,time_ms,ch1_mv,btl_mv\n");

    static int16_t s_ch1_blk[128];
    static int32_t s_btl_blk[128];
    uint32_t sent = 0;
    while (sent < total) {
        size_t got = psram_rec_read_snapshot(start + sent, 128, s_ch1_blk, s_btl_blk);
        if (got == 0) break;
        for (size_t i = 0; i < got; i++) {
            uint32_t idx = sent + (uint32_t)i;
            printf("%lu,%.3f,%d,%ld\n",
                   (unsigned long)idx,
                   (float)idx * ms_per_sample,
                   (int)s_ch1_blk[i],
                   (long)s_btl_blk[i]);
        }
        sent += (uint32_t)got;
        vTaskDelay(1);  // Yield briefly to keep USB TX buffer flowing cleanly
    }
    printf("===CSV_END===\n");
    fflush(stdout);
}

static void console_mode_task(void *arg)
{
    ESP_LOGI(TAG, "Console: '1'/'2'/'3'=mode, 'w'=Hann/Blackman, 'z'=Zero BTL, 'r'=PSRAM Freeze, 'a'=Re-Arm, 'd'=USB CSV Dump, 's'=USB Stream, 'b'=Bench");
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
        } else if (c == 'r' || c == 'R') {
            psram_rec_trigger(PSRAM_REC_CAPACITY_SAMPLES / 4);
        } else if (c == 'a' || c == 'A') {
            psram_rec_arm();
        } else if (c == 'd' || c == 'D') {
            s_usb_dump_req = true;
        } else if (c == 's' || c == 'S') {
            s_usb_stream_on = !s_usb_stream_on;
            ESP_LOGI(TAG, "USB JSON stream: %s", s_usb_stream_on ? "ON" : "OFF");
        } else if (c == 'b' || c == 'B') {
            s_run_bench_req = true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== esp32-s3-oscillo-dsp (Issue #3+#4+#5+#7: GDMA + SIMD FFT + THD + Wi-Fi Web UI) ===");

    ESP_ERROR_CHECK(dsp_fft_init());
    ESP_ERROR_CHECK(psram_rec_init());
    dsp_fft_run_benchmark();
    dsp_fft_run_thd_self_test();

    // Core 0: Wi-Fi SoftAP + HTTP/WebSocket server
    ESP_ERROR_CHECK(web_server_start(on_web_cmd));

    // Core 1: GDMA continuous ADC sampler
    adc_sampler_config_t cfg = {
        .initial_mode = ADC_MODE_3CH_ALL,
        .btl_gain_ratio = 1.0f,
        .task_priority = configMAX_PRIORITIES - 2,
        .core_id = 1,
    };

    QueueHandle_t frame_queue = NULL;
    ESP_ERROR_CHECK(adc_sampler_init(&cfg, &frame_queue));
    ESP_ERROR_CHECK(adc_sampler_start());

    xTaskCreatePinnedToCore(console_mode_task, "console_cmd", 2048, NULL, 2, NULL, 0);

    int64_t last_log_us = esp_timer_get_time();
    int64_t last_ws_us = last_log_us;
    uint32_t frames_in_window = 0;
    uint8_t half_idx = 0;
    bool ring_ready = false;

    while (true) {
        if (s_run_bench_req) {
            s_run_bench_req = false;
            dsp_fft_run_benchmark();
            dsp_fft_run_thd_self_test();
        }
        if (s_usb_dump_req) {
            s_usb_dump_req = false;
            usb_dump_psram_csv();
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

        // Push every GDMA frame into the 1MB PSRAM long-memory ring buffer
        psram_rec_push_frame(frame->ch1_mv, frame->has_ch1,
                             frame->ch2_btl_mv, frame->has_ch2_btl,
                             frame->count, frame->sample_rate_per_ch_hz);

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
        const bool do_ws = ring_ready && (web_server_has_clients() || s_usb_stream_on) && (now_us - last_ws_us >= WS_INTERVAL_US);
        const bool do_log = ring_ready && !s_usb_stream_on && (now_us - last_log_us >= 1000000);

        if (!do_ws && !do_log) {
            continue;
        }

        const dsp_window_t win = s_fft_window;
        signal_stats_t s1 = { 0 }, sb = { 0 };

        if (frame->has_ch1) {
            s1 = compute_stats(frame->ch1_mv, frame->count);
            dsp_fft_compute_1024(s_ch1_ring, frame->sample_rate_per_ch_hz, win, &s_fft_ch1);
        }
        if (frame->has_ch2_btl) {
            sb = compute_stats(frame->ch2_btl_mv, frame->count);
            dsp_fft_compute_1024(s_btl_ring, frame->sample_rate_per_ch_hz, win, &s_fft_btl);
        }

        if (do_ws) {
            psram_rec_status_t rst;
            psram_rec_get_status(&rst);
            size_t pos = 0;
            int n = snprintf(s_json_buf, sizeof(s_json_buf),
                             "{\"mode\":%d,\"fs\":%lu,\"win\":%d,\"rec\":{\"st\":%d,\"n\":%lu,\"ps\":%d}",
                             (int)frame->mode, (unsigned long)frame->sample_rate_per_ch_hz, (int)win,
                             (int)rst.state, (unsigned long)rst.valid_samples, rst.in_psram ? 1 : 0);
            if (n > 0) pos = (size_t)n;

            if (frame->has_ch1 && pos + 2 < sizeof(s_json_buf)) {
                s_json_buf[pos++] = ',';
                pos = append_channel_json(s_json_buf, sizeof(s_json_buf), pos,
                                          "ch1", frame->ch1_mv, frame->count, &s1,
                                          frame->ch1_clip_pct, &s_fft_ch1);
            }
            if (frame->has_ch2_btl && pos + 2 < sizeof(s_json_buf)) {
                s_json_buf[pos++] = ',';
                pos = append_channel_json(s_json_buf, sizeof(s_json_buf), pos,
                                          "btl", frame->ch2_btl_mv, frame->count, &sb,
                                          frame->ch2_clip_pct, &s_fft_btl);
            }
            if (pos + 2 < sizeof(s_json_buf)) {
                s_json_buf[pos++] = '}';
                s_json_buf[pos] = '\0';
                if (web_server_has_clients()) {
                    web_server_broadcast_text(s_json_buf, pos);
                }
                if (s_usb_stream_on) {
                    printf("JSON:%s\n", s_json_buf);
                }
            }
            last_ws_us = now_us;
        }

        if (do_log) {
            const float dt_sec = (float)(now_us - last_log_us) / 1e6f;
            const float fps = (float)frames_in_window / dt_sec;
            const float eff_ksps = (fps * (float)frame->count) / 1000.0f;

            ESP_LOGI(TAG, "[%s] %.1f fps (eff %.1f kSPS/ch, win=%s, ws=%d, seq=%lu)",
                     adc_sampler_mode_name(frame->mode),
                     fps, eff_ksps, dsp_fft_window_name(win),
                     web_server_has_clients() ? 1 : 0,
                     (unsigned long)frame->seq);

            if (frame->has_ch1) {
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
