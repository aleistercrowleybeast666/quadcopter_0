#ifndef __RIPPLE_H
#define __RIPPLE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pwm_hz;
    float min_hz, max_hz;           /* Observable commutation ripple band, Hz. */
    float min_signal_a;
    float min_snr;                 /* RMS signal/noise amplitude ratio. */
    float pulses_per_revolution;   /* 0 means uncalibrated. */
    float current_limit_a;         /* Acquisition plausibility limit, A. */
    float max_period_error;        /* Fraction of predicted period. */
    float dc_cutoff_hz, lowpass_cutoff_hz, power_cutoff_hz;
    float pll_bandwidth_hz, pll_damping;
    float harmonic_tolerance, alternating_peak_ratio;
    float noise_floor_a, full_confidence_snr, coherence_alpha;
    float tap_tolerance;           /* Relative timer interval tolerance. */
    uint8_t warmup_periods;        /* At min_hz. */
    uint32_t timeout_us;
    uint16_t taps_per_cycle;       /* Fixed, evenly spaced timer-triggered ADC taps. */
    uint16_t cycles_per_point;     /* Average this many complete PWM cycles. */
    uint8_t lock_periods;
} RippleConfig;

typedef struct {
    uint64_t sample_us;
    float current_a;
    uint32_t pwm_cycle;            /* Monotonic timer cycle counter, wrapping uint32_t. */
    bool valid;
} RippleSample;

typedef enum {
    RIPPLE_FLAG_NONE = 0,
    RIPPLE_FLAG_ACQUIRING = 1u << 0, RIPPLE_FLAG_UNCALIBRATED = 1u << 1,
    RIPPLE_FLAG_LOW_SNR = 1u << 2, RIPPLE_FLAG_HARMONIC = 1u << 3,
    RIPPLE_FLAG_PERIOD = 1u << 4, RIPPLE_FLAG_TIMEOUT = 1u << 5,
    RIPPLE_FLAG_SAMPLE = 1u << 6
} RippleFlags;

typedef struct {
    uint64_t sample_us;            /* Time of last qualified crossing, not polling time. */
    float omega_rad_s, ripple_hz, confidence, snr;
    bool valid;                   /* Calibrated speed and qualified lock. */
    bool ripple_valid;            /* Qualified frequency, including prior to calibration. */
    RippleFlags flags;
} RippleEstimate;

typedef enum { RIPPLE_OK, RIPPLE_WAITING, RIPPLE_INVALID_CONFIG, RIPPLE_BAD_SAMPLE } RippleResult;

typedef struct {
    RippleEstimate estimate;
    const RippleConfig *config_ref;
    uint64_t input_us, filtered_us, crossing_us, warmup_us;
    uint32_t pwm_cycle;
    uint16_t taps, cycles;
    uint8_t good_periods;
    bool have_input, cycle_aligned, have_filter, have_crossing, crossing_armed, harmonic_hold;
    float tap_mean, cycle_mean;
    float dc_a, lowpass1_a, lowpass2_a, previous_input_a, previous_delta_a;
    float signal_sq, noise_sq, peak_a, previous_peak_a;
    float pll_hz, phase, coherence, dc_alpha, lp_alpha, power_alpha, nominal_tap_us;
} RippleState;

void Ripple_Reset(RippleState *state);
/* Zero-init or reset first. The configuration must stay immutable while a channel
 * is running. Stop acquisition and reset the channel before applying new gains. */
RippleResult Ripple_Update(RippleState *state, const RippleConfig *config,
                           const RippleSample *sample, RippleEstimate *out);

#endif
