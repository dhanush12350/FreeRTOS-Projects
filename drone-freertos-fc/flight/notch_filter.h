#ifndef NOTCH_FILTER_H
#define NOTCH_FILTER_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * 2nd-Order Biquad Notch & Low-Pass Filter Bank (Gyro / D-Term)
 * ============================================================================ */

typedef enum {
    BIQUAD_LPF = 0,
    BIQUAD_NOTCH
} biquad_type_t;

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} biquad_filter_t;

void biquad_init(biquad_filter_t *f, biquad_type_t type, float center_hz, float sample_hz, float q_factor);
void biquad_reset(biquad_filter_t *f);
float biquad_apply(biquad_filter_t *f, float input);
float biquad_compute_notch_q(float center_hz, float cutoff_hz);

#endif /* NOTCH_FILTER_H */
