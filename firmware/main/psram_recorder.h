#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// 262,144 samples x 2 ch (CH1 + BTL) x 2 bytes (int16_t) = 1,048,576 bytes (1 MB in PSRAM)
// At 80 kSPS: 3.27 s | At 40 kSPS: 6.55 s | At 27 kSPS: 9.71 s of continuous dual-channel history!
#define PSRAM_REC_CAPACITY_SAMPLES   (262144)

typedef enum {
    REC_STATE_RUNNING = 0,   // Continuously writing into circular PSRAM ring buffer
    REC_STATE_POST_TRIG,     // Trigger fired; collecting post-trigger tail
    REC_STATE_FROZEN,        // Snapshot frozen in PSRAM, ready for CSV export
} psram_rec_state_t;

typedef struct {
    psram_rec_state_t state;
    bool in_psram;
    uint32_t capacity_samples;
    uint32_t valid_samples;
    uint32_t sample_rate_hz;
    uint32_t free_psram_kb;
} psram_rec_status_t;

esp_err_t psram_rec_init(void);
void psram_rec_push_frame(const float *ch1_mv, bool has_ch1,
                          const float *btl_mv, bool has_btl,
                          uint16_t count, uint32_t sample_rate_hz);
void psram_rec_trigger(uint32_t post_samples);
void psram_rec_arm(void);
void psram_rec_get_status(psram_rec_status_t *out);

// Read chronological snapshot samples [start_idx .. start_idx + max_count) for CSV export.
// Values are in mV (int16_t for CH1, int32_t for BTL = stored 10mV unit * 10).
size_t psram_rec_read_snapshot(uint32_t start_idx, size_t max_count,
                               int16_t *out_ch1_mv, int32_t *out_btl_mv);

#ifdef __cplusplus
}
#endif
