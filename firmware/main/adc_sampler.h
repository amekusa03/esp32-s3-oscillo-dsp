#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#ifdef __cplusplus
extern "C" {
#endif

// ESP32-S3 ADC1 pin mapping (avoids GPIO33-37 reserved by Octal PSRAM)
// GPIO1 = ADC1_CH0 (CH1: Car Power / Line / Ripple)
// GPIO2 = ADC1_CH1 (CH2+: BTL Speaker SP+)
// GPIO3 = ADC1_CH2 (CH2-: BTL Speaker SP-)
#define ADC_SAMPLER_CH1_CHANNEL   ADC_CHANNEL_0
#define ADC_SAMPLER_CH2P_CHANNEL  ADC_CHANNEL_1
#define ADC_SAMPLER_CH2M_CHANNEL  ADC_CHANNEL_2

// Samples per channel per frame (power of 2 for downstream FFT in Issue #4)
#define ADC_FRAME_SAMPLES         512

// Passive BTL divider ratio: 20k||20k = 10k, 220k + 10k = 230k => 230/10 = 23.0
#define ADC_BTL_DIVIDER_SCALE     23.0f

// ADC saturation / clipping thresholds in mV (12 dB attenuation linear window)
#define ADC_CLIP_LOW_MV           150
#define ADC_CLIP_HIGH_MV          3150

typedef enum {
    ADC_MODE_1CH_FAST = 0,  // CH1 only @ 80 kSPS
    ADC_MODE_2CH_BTL,       // CH2+ & CH2- @ 40 kSPS/ch (total 80 kSPS)
    ADC_MODE_3CH_ALL,       // CH1, CH2+, CH2- @ 27 kSPS/ch (total 81 kSPS)
} adc_sampler_mode_t;

typedef struct {
    adc_sampler_mode_t mode;
    uint32_t sample_rate_per_ch_hz;
    uint32_t seq;
    int64_t timestamp_us;
    uint16_t count;  // valid samples per active channel (<= ADC_FRAME_SAMPLES)

    bool has_ch1;
    bool has_ch2_btl;
    bool ch1_clipped;
    bool ch2_clipped;
    float ch1_clip_pct;
    float ch2_clip_pct;

    // Calibrated millivolts at ADC pins (0..3300 mV)
    float ch1_mv[ADC_FRAME_SAMPLES];
    float ch2p_mv[ADC_FRAME_SAMPLES];
    float ch2m_mv[ADC_FRAME_SAMPLES];

    // Software pseudo-differential reconstructed speaker voltage (mV):
    // ch2_btl_mv[i] = (ch2p_mv[i] - ch2m_mv[i] * btl_gain_ratio) * ADC_BTL_DIVIDER_SCALE
    float ch2_btl_mv[ADC_FRAME_SAMPLES];
} adc_frame_t;

typedef struct {
    adc_sampler_mode_t initial_mode;
    float btl_gain_ratio;  // Calibration factor for R11..R17 1% mismatch (default 1.0f)
    UBaseType_t task_priority;
    BaseType_t core_id;    // Recommended: 1 (Core 1 for DSP/ADC, Core 0 for Wi-Fi/USB)
} adc_sampler_config_t;

esp_err_t adc_sampler_init(const adc_sampler_config_t *cfg, QueueHandle_t *out_frame_queue);
esp_err_t adc_sampler_start(void);
esp_err_t adc_sampler_stop(void);
esp_err_t adc_sampler_set_mode(adc_sampler_mode_t mode);
adc_sampler_mode_t adc_sampler_get_mode(void);
void adc_sampler_set_btl_gain_ratio(float ratio);
void adc_sampler_set_btl_offset_mv(float offset_mv);
float adc_sampler_get_btl_offset_mv(void);
const char *adc_sampler_mode_name(adc_sampler_mode_t mode);

#ifdef __cplusplus
}
#endif
