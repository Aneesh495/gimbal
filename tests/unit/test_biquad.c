/*
 * Unit Test Suite: Biquad IIR filters (accel lowpass and gyro notch bank)
 *
 * Runs the filters exactly as sensor_manager configures them (10 kHz rate)
 * and checks behaviour in engineering units: a lowpass must pass DC and
 * attenuate high frequencies, a notch must pass DC and reject its centre
 * frequency. Inputs above 1.0 (Q16) are normal: gravity is 9.81 m/s^2.
 */

#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <math.h>
#include "sensors.h"
#include "fixed_math.h"

#define FS 10000.0f
#define PI_F 3.14159265f

static float settle_dc(biquad_df2t_t *f, float value, int n) {
    q16_t out = 0;
    for (int i = 0; i < n; i++) out = biquad_process_sample(f, q16_from_float(value));
    return q16_to_float(out);
}

/* Peak absolute output over the last half of n samples of a sine input. */
static float sine_peak(biquad_df2t_t *f, float amp, float freq, int n) {
    float peak = 0.0f;
    for (int i = 0; i < n; i++) {
        float x = amp * sinf(2.0f * PI_F * freq * (float)i / FS);
        float y = q16_to_float(biquad_process_sample(f, q16_from_float(x)));
        if (i >= n / 2 && fabsf(y) > peak) peak = fabsf(y);
    }
    return peak;
}

static void check(int cond, const char *what, float got) {
    if (!cond) {
        printf("FAILED: %s (got %.4f)\n", what, got);
        exit(1);
    }
}

int main(void) {
    printf("Running test_biquad... ");
    q16_t fs = q16_from_float(FS);
    biquad_df2t_t lp;
    float y;

    /* Accel lowpass (150 Hz, Q 0.707): DC passes unchanged for small and large inputs. */
    const float dc_in[] = {0.5f, 1.0f, 9.81f, -9.81f, 40.0f, 156.9f, -2000.0f};
    for (unsigned k = 0; k < sizeof dc_in / sizeof dc_in[0]; k++) {
        biquad_init_lowpass(&lp, q16_from_float(150.0f), q16_from_float(0.707f), fs);
        y = settle_dc(&lp, dc_in[k], 2000);
        check(fabsf(y - dc_in[k]) < 0.01f * fabsf(dc_in[k]) + 0.002f, "lowpass DC gain", y);
    }

    /* Lowpass passes 10 Hz and attenuates 2 kHz by well over 20 dB. */
    biquad_init_lowpass(&lp, q16_from_float(150.0f), q16_from_float(0.707f), fs);
    y = sine_peak(&lp, 9.0f, 10.0f, 4000);
    check(y > 8.5f && y < 9.3f, "lowpass passband amplitude", y);
    biquad_init_lowpass(&lp, q16_from_float(150.0f), q16_from_float(0.707f), fs);
    y = sine_peak(&lp, 9.0f, 2000.0f, 4000);
    check(y < 0.6f, "lowpass stopband amplitude", y);

    /* Single notch at 180 Hz (25 Hz bandwidth): DC passes, centre is rejected. */
    biquad_df2t_t notch;
    biquad_init_notch(&notch, q16_from_float(180.0f), q16_from_float(25.0f), fs);
    y = settle_dc(&notch, 3.0f, 4000);
    check(fabsf(y - 3.0f) < 0.03f, "notch DC gain", y);
    biquad_init_notch(&notch, q16_from_float(180.0f), q16_from_float(25.0f), fs);
    y = sine_peak(&notch, 3.0f, 180.0f, 20000);
    check(y < 0.3f, "notch centre rejection", y);

    /* Full gyro notch bank as configured by sensor_manager_init. */
    notch_bank_axis_t bank;
    notch_bank_init(&bank, fs);
    q16_t out = 0;
    for (int i = 0; i < 8000; i++) out = notch_bank_process(&bank, q16_from_float(2.5f));
    y = q16_to_float(out);
    check(fabsf(y - 2.5f) < 0.05f, "notch bank DC gain", y);

    biquad_reset(&lp);
    check(lp.s1 == 0 && lp.s2 == 0, "reset clears state", 0.0f);

    printf("PASSED\n");
    return 0;
}
