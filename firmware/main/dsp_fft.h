#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DSP_FFT_MAX_SIZE   4096
#define DSP_FFT_RT_SIZE    1024
#define DSP_FFT_RT_BINS    (DSP_FFT_RT_SIZE / 2)
#define DSP_MAX_HARMONICS  5

typedef enum {
    DSP_WINDOW_HANN = 0,
    DSP_WINDOW_BLACKMAN,
} dsp_window_t;

typedef struct {
    uint32_t sample_rate_hz;
    dsp_window_t window;
    int64_t elapsed_us;

    uint16_t peak_bin;
    float peak_freq_hz;       // Parabolic-interpolated fundamental frequency (Hz)
    float peak_dbv;           // 20 * log10(V_peak)
    float noise_floor_dbv;

    // Onboard THD / THD+N analysis (Issue #5)
    bool thd_valid;           // True when fundamental SNR is high enough for valid THD
    float thd_pct;            // Total Harmonic Distortion (2nd..5th harmonics) in %
    float thd_n_pct;          // THD + Noise in %
    float thd_db;             // 20 * log10(thd_pct / 100)
    float harmonic_dbv[DSP_MAX_HARMONICS];  // [0]=f1, [1]=2*f1, ..., [4]=5*f1

    float mag_dbv[DSP_FFT_RT_BINS];  // Bins 0 .. (N/2 - 1)
} dsp_fft_result_t;

esp_err_t dsp_fft_init(void);
void dsp_fft_run_benchmark(void);
void dsp_fft_run_thd_self_test(void);
esp_err_t dsp_fft_compute_1024(const float *input_mv,
                               uint32_t sample_rate_hz,
                               dsp_window_t window,
                               dsp_fft_result_t *out);
const char *dsp_fft_window_name(dsp_window_t window);

#ifdef __cplusplus
}
#endif
