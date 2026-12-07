/*
 * Gimbal Direct Form II Transposed Biquad IIR Filter
 * 64-bit fixed-point Q31 precision for high-order lowpass, bandpass, and notch filtering.
 */

#include "sensors.h"
#include "fixed_math.h"

/* Convert a normalized float coefficient to Q4.28, saturating at the format limits. */
static int32_t biquad_coef(float c) {
    float scaled = c * (float)(1L << BIQUAD_COEF_SHIFT);
    if (scaled >= 2147483520.0f) return INT32_MAX;
    if (scaled <= -2147483648.0f) return INT32_MIN;
    return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

void biquad_init_notch(biquad_df2t_t *filter, q16_t f0_hz, q16_t bw_hz, q16_t fs_hz) {
    if (!filter || fs_hz <= 0) return;
    
    float f0 = q16_to_float(f0_hz);
    float bw = q16_to_float(bw_hz);
    float fs = q16_to_float(fs_hz);
    
    float w0 = 2.0f * 3.14159265f * f0 / fs;
    float sin_w0 = 0.0f;
    float cos_w0 = 1.0f;
    
    q16_t w0_q16 = q16_from_float(w0);
    q16_t s_q, c_q;
    q16_cordic_sin_cos(w0_q16, &s_q, &c_q);
    sin_w0 = q16_to_float(s_q);
    cos_w0 = q16_to_float(c_q);
    
    float alpha = sin_w0 * (bw / (2.0f * f0));
    float b0 = 1.0f;
    float b1 = -2.0f * cos_w0;
    float b2 = 1.0f;
    float a0 = 1.0f + alpha;
    float a1 = -2.0f * cos_w0;
    float a2 = 1.0f - alpha;
    
    /* Normalize by a0 and convert to Q4.28 */
    filter->b0 = biquad_coef(b0 / a0);
    filter->b1 = biquad_coef(b1 / a0);
    filter->b2 = biquad_coef(b2 / a0);
    filter->a1 = biquad_coef(a1 / a0);
    filter->a2 = biquad_coef(a2 / a0);
    
    filter->s1 = 0;
    filter->s2 = 0;
}

void biquad_init_lowpass(biquad_df2t_t *filter, q16_t fc_hz, q16_t q_factor, q16_t fs_hz) {
    if (!filter || fs_hz <= 0) return;
    
    float fc = q16_to_float(fc_hz);
    float q = q16_to_float(q_factor);
    float fs = q16_to_float(fs_hz);
    
    float w0 = 2.0f * 3.14159265f * fc / fs;
    q16_t w0_q16 = q16_from_float(w0);
    q16_t s_q, c_q;
    q16_cordic_sin_cos(w0_q16, &s_q, &c_q);
    float sin_w0 = q16_to_float(s_q);
    float cos_w0 = q16_to_float(c_q);
    
    float alpha = sin_w0 / (2.0f * q);
    float b0 = (1.0f - cos_w0) * 0.5f;
    float b1 = 1.0f - cos_w0;
    float b2 = (1.0f - cos_w0) * 0.5f;
    float a0 = 1.0f + alpha;
    float a1 = -2.0f * cos_w0;
    float a2 = 1.0f - alpha;
    
    filter->b0 = biquad_coef(b0 / a0);
    filter->b1 = biquad_coef(b1 / a0);
    filter->b2 = biquad_coef(b2 / a0);
    filter->a1 = biquad_coef(a1 / a0);
    filter->a2 = biquad_coef(a2 / a0);
    
    filter->s1 = 0;
    filter->s2 = 0;
}

q16_t biquad_process_sample(biquad_df2t_t *filter, q16_t input) {
    /*
     * Direct Form II Transposed:
     * y[n] = b0*x[n] + s1[n-1]
     * s1[n] = b1*x[n] - a1*y[n] + s2[n-1]
     * s2[n] = b2*x[n] - a2*y[n]
     *
     * x is Q16 and coefficients are Q4.28, so b*x and the states are Q44.
     * The feedback path uses y in Q20 (4 extra fraction bits over the Q16
     * output) to keep low-cutoff filters free of quantization limit cycles
     * while leaving 64-bit headroom for outputs up to about +/-8000.
     */
    const int extra = BIQUAD_COEF_SHIFT - 4; /* Q44 -> Q20 */
    int64_t x = (int64_t)input;
    int64_t y_q44 = (int64_t)filter->b0 * x + filter->s1;
    int64_t y_q20 = y_q44 >> extra;

    filter->s1 = (int64_t)filter->b1 * x - (((int64_t)filter->a1 * y_q20) >> 4) + filter->s2;
    filter->s2 = (int64_t)filter->b2 * x - (((int64_t)filter->a2 * y_q20) >> 4);

    int64_t y_q16 = y_q20 >> 4;
    if (y_q16 > INT32_MAX) return INT32_MAX;
    if (y_q16 < INT32_MIN) return INT32_MIN;
    return (q16_t)y_q16;
}

void biquad_reset(biquad_df2t_t *filter) {
    if (filter) {
        filter->s1 = 0;
        filter->s2 = 0;
    }
}
