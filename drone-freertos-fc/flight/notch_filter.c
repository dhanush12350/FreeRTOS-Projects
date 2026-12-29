#include "notch_filter.h"
#include <math.h>

#define M_PI_F 3.14159265358979323846f

void biquad_reset(biquad_filter_t *f)
{
    if (f == NULL) {
        return;
    }
    f->x1 = 0.0f;
    f->x2 = 0.0f;
    f->y1 = 0.0f;
    f->y2 = 0.0f;
}

float biquad_compute_notch_q(float center_hz, float cutoff_hz)
{
    if (center_hz <= 0.0f || cutoff_hz <= 0.0f || cutoff_hz >= center_hz) {
        return 1.0f;
    }
    float octaves = log2f(center_hz / cutoff_hz) * 2.0f;
    float q = sqrtf(powf(2.0f, octaves)) / (powf(2.0f, octaves) - 1.0f);
    return (q < 0.5f) ? 0.5f : q;
}

void biquad_init(biquad_filter_t *f, biquad_type_t type, float center_hz, float sample_hz, float q_factor)
{
    if (f == NULL || sample_hz <= 0.0f || center_hz <= 0.0f || center_hz >= (sample_hz * 0.49f)) {
        if (f != NULL) {
            f->b0 = 1.0f; f->b1 = 0.0f; f->b2 = 0.0f;
            f->a1 = 0.0f; f->a2 = 0.0f;
            biquad_reset(f);
        }
        return;
    }

    float q = (q_factor > 0.1f) ? q_factor : 0.70710678f;
    float omega = 2.0f * M_PI_F * center_hz / sample_hz;
    float sn = sinf(omega);
    float cs = cosf(omega);
    float alpha = sn / (2.0f * q);

    float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    float a0 = 1.0f, a1 = 0.0f, a2 = 0.0f;

    if (type == BIQUAD_LPF) {
        b0 = (1.0f - cs) * 0.5f;
        b1 =  1.0f - cs;
        b2 = (1.0f - cs) * 0.5f;
        a0 =  1.0f + alpha;
        a1 = -2.0f * cs;
        a2 =  1.0f - alpha;
    } else {
        b0 =  1.0f;
        b1 = -2.0f * cs;
        b2 =  1.0f;
        a0 =  1.0f + alpha;
        a1 = -2.0f * cs;
        a2 =  1.0f - alpha;
    }

    float inv_a0 = 1.0f / a0;
    f->b0 = b0 * inv_a0;
    f->b1 = b1 * inv_a0;
    f->b2 = b2 * inv_a0;
    f->a1 = a1 * inv_a0;
    f->a2 = a2 * inv_a0;
    biquad_reset(f);
}

float biquad_apply(biquad_filter_t *f, float input)
{
    if (f == NULL) {
        return input;
    }

    float out = f->b0 * input
              + f->b1 * f->x1
              + f->b2 * f->x2
              - f->a1 * f->y1
              - f->a2 * f->y2;

    f->x2 = f->x1;
    f->x1 = input;
    f->y2 = f->y1;
    f->y1 = out;
    return out;
}
