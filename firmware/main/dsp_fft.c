#include "dsp_fft.h"

#include <math.h>
#include <string.h>
#include "dsps_fft2r.h"
#include "dsps_mul.h"
#include "dsps_wind_blackman.h"
#include "dsps_wind_hann.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "dsp_fft";

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 16-byte alignment is required for ESP32-S3 128-bit PIE SIMD vector loads/stores
static float __attribute__((aligned(16))) s_win_hann[DSP_FFT_RT_SIZE];
static float __attribute__((aligned(16))) s_win_blackman[DSP_FFT_RT_SIZE];
static float __attribute__((aligned(16))) s_windowed[DSP_FFT_RT_SIZE];

// Shared work buffers for up to 4096-pt complex FFT (float32 and int16)
static float __attribute__((aligned(16))) s_fft_fc32[DSP_FFT_MAX_SIZE * 2];
static int16_t __attribute__((aligned(16))) s_fft_sc16[DSP_FFT_MAX_SIZE * 2];
static float s_mag_lin[DSP_FFT_RT_BINS];
static float s_pwr_lin[DSP_FFT_RT_BINS];

static bool s_initialized = false;

esp_err_t dsp_fft_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(dsps_fft2r_init_fc32(NULL, DSP_FFT_MAX_SIZE), TAG, "dsps_fft2r_init_fc32 failed");
    ESP_RETURN_ON_ERROR(dsps_fft2r_init_sc16(NULL, DSP_FFT_MAX_SIZE), TAG, "dsps_fft2r_init_sc16 failed");

    dsps_wind_hann_f32(s_win_hann, DSP_FFT_RT_SIZE);
    dsps_wind_blackman_f32(s_win_blackman, DSP_FFT_RT_SIZE);

    s_initialized = true;
    ESP_LOGI(TAG, "esp-dsp initialized (max N=%d, PIE SIMD aes3 enabled=%d)",
             DSP_FFT_MAX_SIZE,
#if (dsps_fft2r_fc32_aes3_enabled == 1)
             1
#else
             0
#endif
    );
    return ESP_OK;
}

static void fill_test_tone_fc32(float *buf, int n, float fs_hz, float freq_hz)
{
    for (int i = 0; i < n; i++) {
        buf[2 * i] = sinf(2.0f * (float)M_PI * freq_hz * (float)i / fs_hz);
        buf[2 * i + 1] = 0.0f;
    }
}

static void fill_test_tone_sc16(int16_t *buf, int n, float fs_hz, float freq_hz)
{
    for (int i = 0; i < n; i++) {
        buf[2 * i] = (int16_t)(16000.0f * sinf(2.0f * (float)M_PI * freq_hz * (float)i / fs_hz));
        buf[2 * i + 1] = 0;
    }
}

void dsp_fft_run_benchmark(void)
{
    if (!s_initialized && dsp_fft_init() != ESP_OK) {
        return;
    }

    const int sizes[] = { 1024, 2048, 4096 };
    const int iters = 10;

    ESP_LOGI(TAG, "================ ESP32-S3 PIE SIMD vs ANSI C FFT Benchmark ================");
    ESP_LOGI(TAG, "  N    | fc32 SIMD   fc32 ANSI  Speedup | sc16 SIMD   sc16 ANSI  Speedup");
    ESP_LOGI(TAG, "-------+--------------------------------+----------------------------------");

    for (size_t s = 0; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
        const int n = sizes[s];

        int64_t sum_fc32_simd = 0;
        for (int k = 0; k < iters; k++) {
            fill_test_tone_fc32(s_fft_fc32, n, 40000.0f, 1000.0f);
            int64_t t0 = esp_timer_get_time();
            dsps_fft2r_fc32_aes3(s_fft_fc32, n);
            dsps_bit_rev_fc32(s_fft_fc32, n);
            sum_fc32_simd += (esp_timer_get_time() - t0);
        }
        float us_fc32_simd = (float)sum_fc32_simd / (float)iters;

        int64_t sum_fc32_ansi = 0;
        for (int k = 0; k < iters; k++) {
            fill_test_tone_fc32(s_fft_fc32, n, 40000.0f, 1000.0f);
            int64_t t0 = esp_timer_get_time();
            dsps_fft2r_fc32_ansi(s_fft_fc32, n);
            dsps_bit_rev_fc32(s_fft_fc32, n);
            sum_fc32_ansi += (esp_timer_get_time() - t0);
        }
        float us_fc32_ansi = (float)sum_fc32_ansi / (float)iters;

        int64_t sum_sc16_simd = 0;
        for (int k = 0; k < iters; k++) {
            fill_test_tone_sc16(s_fft_sc16, n, 40000.0f, 1000.0f);
            int64_t t0 = esp_timer_get_time();
            dsps_fft2r_sc16_aes3(s_fft_sc16, n);
            dsps_bit_rev_sc16_ansi(s_fft_sc16, n);
            sum_sc16_simd += (esp_timer_get_time() - t0);
        }
        float us_sc16_simd = (float)sum_sc16_simd / (float)iters;

        int64_t sum_sc16_ansi = 0;
        for (int k = 0; k < iters; k++) {
            fill_test_tone_sc16(s_fft_sc16, n, 40000.0f, 1000.0f);
            int64_t t0 = esp_timer_get_time();
            dsps_fft2r_sc16_ansi(s_fft_sc16, n);
            dsps_bit_rev_sc16_ansi(s_fft_sc16, n);
            sum_sc16_ansi += (esp_timer_get_time() - t0);
        }
        float us_sc16_ansi = (float)sum_sc16_ansi / (float)iters;

        ESP_LOGI(TAG, " %4d  | %7.1f us  %7.1f us   %4.2fx  | %7.1f us  %7.1f us   %4.2fx",
                 n,
                 us_fc32_simd, us_fc32_ansi, us_fc32_ansi / (us_fc32_simd > 0.1f ? us_fc32_simd : 0.1f),
                 us_sc16_simd, us_sc16_ansi, us_sc16_ansi / (us_sc16_simd > 0.1f ? us_sc16_simd : 0.1f));
    }
    ESP_LOGI(TAG, "===========================================================================");
}

static float sum_bin_power(int center_bin, int half_width, int max_bin)
{
    int lo = center_bin - half_width;
    int hi = center_bin + half_width;
    if (lo < 1) lo = 1;
    if (hi > max_bin) hi = max_bin;
    float p = 0.0f;
    for (int b = lo; b <= hi; b++) {
        p += s_pwr_lin[b];
    }
    return p;
}

esp_err_t dsp_fft_compute_1024(const float *input_mv,
                               uint32_t sample_rate_hz,
                               dsp_window_t window,
                               dsp_fft_result_t *out)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Not initialized");
    ESP_RETURN_ON_FALSE(input_mv != NULL && out != NULL && sample_rate_hz > 0,
                        ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    const int64_t t0 = esp_timer_get_time();

    // 1. Remove DC mean & convert mV -> V
    float sum = 0.0f;
    for (int i = 0; i < DSP_FFT_RT_SIZE; i++) {
        sum += input_mv[i];
    }
    const float mean_mv = sum / (float)DSP_FFT_RT_SIZE;
    for (int i = 0; i < DSP_FFT_RT_SIZE; i++) {
        s_windowed[i] = (input_mv[i] - mean_mv) * 0.001f;
    }

    // 2. Apply window function using esp-dsp vector multiply
    const float *win_tbl = (window == DSP_WINDOW_BLACKMAN) ? s_win_blackman : s_win_hann;
    const float coherent_gain = (window == DSP_WINDOW_BLACKMAN) ? 0.42f : 0.50f;
    const int lobe_hw = (window == DSP_WINDOW_BLACKMAN) ? 3 : 2;
    dsps_mul_f32(s_windowed, win_tbl, s_windowed, DSP_FFT_RT_SIZE, 1, 1, 1);

    // 3. Pack real input into interleaved complex buffer
    for (int i = 0; i < DSP_FFT_RT_SIZE; i++) {
        s_fft_fc32[2 * i] = s_windowed[i];
        s_fft_fc32[2 * i + 1] = 0.0f;
    }

    // 4. Execute ESP32-S3 PIE SIMD Radix-2 FFT + bit reversal
    dsps_fft2r_fc32_aes3(s_fft_fc32, DSP_FFT_RT_SIZE);
    dsps_bit_rev_fc32(s_fft_fc32, DSP_FFT_RT_SIZE);

    // 5. Magnitude (linear + dBV), power spectrum, and peak bin search (skip DC & near-DC bins 0..2)
    const float scale = 2.0f / ((float)DSP_FFT_RT_SIZE * coherent_gain);
    float peak_db = -140.0f;
    uint16_t peak_bin = 3;
    float sum_db = 0.0f;

    for (uint16_t k = 0; k < DSP_FFT_RT_BINS; k++) {
        const float re = s_fft_fc32[2 * k];
        const float im = s_fft_fc32[2 * k + 1];
        const float mag_v = sqrtf(re * re + im * im) * scale;
        const float dbv = 20.0f * log10f(mag_v + 1e-7f);
        s_mag_lin[k] = mag_v;
        s_pwr_lin[k] = mag_v * mag_v;
        out->mag_dbv[k] = dbv;
        if (k >= 1) {
            sum_db += dbv;
        }
        if (k >= 3 && dbv > peak_db) {
            peak_db = dbv;
            peak_bin = k;
        }
    }

    // 6. Parabolic interpolation around peak_bin for sub-bin fundamental frequency accuracy
    float bin_f = (float)peak_bin;
    if (peak_bin > 1 && peak_bin < DSP_FFT_RT_BINS - 1) {
        const float y0 = out->mag_dbv[peak_bin - 1];
        const float y1 = out->mag_dbv[peak_bin];
        const float y2 = out->mag_dbv[peak_bin + 1];
        const float denom = (y0 - 2.0f * y1 + y2);
        if (fabsf(denom) > 1e-6f) {
            float delta = 0.5f * (y0 - y2) / denom;
            if (delta > -0.5f && delta < 0.5f) {
                bin_f += delta;
            }
        }
    }

    const float bin_hz = (float)sample_rate_hz / (float)DSP_FFT_RT_SIZE;
    out->sample_rate_hz = sample_rate_hz;
    out->window = window;
    out->peak_bin = peak_bin;
    out->peak_freq_hz = bin_f * bin_hz;
    out->peak_dbv = peak_db;
    out->noise_floor_dbv = sum_db / (float)(DSP_FFT_RT_BINS - 1);

    // 7. Onboard THD (2nd..5th harmonics) & THD+N calculation (Issue #5)
    for (int h = 0; h < DSP_MAX_HARMONICS; h++) {
        out->harmonic_dbv[h] = -140.0f;
    }

    const float snr_db = out->peak_dbv - out->noise_floor_dbv;
    const float p_fund = sum_bin_power((int)peak_bin, lobe_hw, DSP_FFT_RT_BINS - 1);

    if (snr_db >= 15.0f && p_fund > 1e-12f && peak_bin >= 3) {
        out->thd_valid = true;
        out->harmonic_dbv[0] = 10.0f * log10f(p_fund + 1e-14f);

        float p_harm = 0.0f;
        for (int h = 2; h <= DSP_MAX_HARMONICS; h++) {
            const int h_bin = (int)lroundf(bin_f * (float)h);
            if (h_bin + lobe_hw >= DSP_FFT_RT_BINS) {
                break;
            }
            const float ph = sum_bin_power(h_bin, lobe_hw, DSP_FFT_RT_BINS - 1);
            p_harm += ph;
            out->harmonic_dbv[h - 1] = 10.0f * log10f(ph + 1e-14f);
        }

        // Total AC power excluding DC lobe (0..lobe_hw)
        float p_total = 0.0f;
        for (int b = lobe_hw + 1; b < DSP_FFT_RT_BINS; b++) {
            p_total += s_pwr_lin[b];
        }
        float p_dist_noise = p_total - p_fund;
        if (p_dist_noise < 0.0f) {
            p_dist_noise = 0.0f;
        }

        const float thd_ratio = sqrtf(p_harm / p_fund);
        const float thdn_ratio = sqrtf(p_dist_noise / p_fund);
        out->thd_pct = thd_ratio * 100.0f;
        out->thd_n_pct = thdn_ratio * 100.0f;
        out->thd_db = 20.0f * log10f(thd_ratio + 1e-7f);
    } else {
        out->thd_valid = false;
        out->thd_pct = 0.0f;
        out->thd_n_pct = 0.0f;
        out->thd_db = -140.0f;
    }

    out->elapsed_us = esp_timer_get_time() - t0;
    return ESP_OK;
}

void dsp_fft_run_thd_self_test(void)
{
    if (!s_initialized && dsp_fft_init() != ESP_OK) {
        return;
    }

    static float s_test_mv[DSP_FFT_RT_SIZE];
    static dsp_fft_result_t s_res;
    const float fs = 40000.0f;
    const float f1 = 1000.0f;

    ESP_LOGI(TAG, "===================== Onboard THD+N Self-Test (1kHz) ======================");

    // Case 1: Pure 1000 Hz sine wave (expected THD ~0.0%)
    for (int i = 0; i < DSP_FFT_RT_SIZE; i++) {
        s_test_mv[i] = 1650.0f + 1000.0f * sinf(2.0f * (float)M_PI * f1 * (float)i / fs);
    }
    dsp_fft_compute_1024(s_test_mv, (uint32_t)fs, DSP_WINDOW_BLACKMAN, &s_res);
    ESP_LOGI(TAG, "  [Pure Sine]   f1=%.1fHz  THD=%.3f%%  THD+N=%.3f%%  (%lld us)",
             s_res.peak_freq_hz, s_res.thd_pct, s_res.thd_n_pct, (long long)s_res.elapsed_us);

    // Case 2: 5% 2nd harmonic + 3% 3rd harmonic -> theoretical THD = sqrt(5^2 + 3^2) = 5.83%
    for (int i = 0; i < DSP_FFT_RT_SIZE; i++) {
        const float ph = 2.0f * (float)M_PI * f1 * (float)i / fs;
        s_test_mv[i] = 1650.0f + 1000.0f * (sinf(ph) + 0.05f * sinf(2.0f * ph) + 0.03f * sinf(3.0f * ph));
    }
    dsp_fft_compute_1024(s_test_mv, (uint32_t)fs, DSP_WINDOW_BLACKMAN, &s_res);
    ESP_LOGI(TAG, "  [5%%H2+3%%H3]   f1=%.1fHz  THD=%.2f%% (exp 5.83%%)  THD+N=%.2f%%  (%lld us)",
             s_res.peak_freq_hz, s_res.thd_pct, s_res.thd_n_pct, (long long)s_res.elapsed_us);

    // Case 3: Hard-clipped sine wave (+/-1.5V clipped at +/-1.0V) -> high odd harmonics
    for (int i = 0; i < DSP_FFT_RT_SIZE; i++) {
        float v = 1500.0f * sinf(2.0f * (float)M_PI * f1 * (float)i / fs);
        if (v > 1000.0f) v = 1000.0f;
        if (v < -1000.0f) v = -1000.0f;
        s_test_mv[i] = 1650.0f + v;
    }
    dsp_fft_compute_1024(s_test_mv, (uint32_t)fs, DSP_WINDOW_BLACKMAN, &s_res);
    ESP_LOGI(TAG, "  [Hard Clip]   f1=%.1fHz  THD=%.2f%%  THD+N=%.2f%%  (%lld us)",
             s_res.peak_freq_hz, s_res.thd_pct, s_res.thd_n_pct, (long long)s_res.elapsed_us);

    ESP_LOGI(TAG, "===========================================================================");
}

const char *dsp_fft_window_name(dsp_window_t window)
{
    return (window == DSP_WINDOW_BLACKMAN) ? "Blackman" : "Hann";
}
