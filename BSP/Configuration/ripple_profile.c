#include "ripple_profile.h"

/* Synthetic current acquisition. No mechanical pulse count is assumed. */
static const RippleConfig simulation = {
    .pwm_hz = 25000.0f, .min_hz = 100.0f, .max_hz = 750.0f,
    .min_signal_a = 0.008f, .min_snr = 2.0f, .pulses_per_revolution = 0.0f,
    .current_limit_a = 2.0f, .max_period_error = 0.22f, .timeout_us = 30000,
    .dc_cutoff_hz = 100.0f, .lowpass_cutoff_hz = 750.0f, .power_cutoff_hz = 12.0f,
    .pll_bandwidth_hz = 18.0f, .pll_damping = 0.82f,
    .harmonic_tolerance = 0.12f, .alternating_peak_ratio = 2.8f,
    .noise_floor_a = 0.002f, .full_confidence_snr = 4.0f, .coherence_alpha = 0.25f,
    .tap_tolerance = 0.5f, .warmup_periods = 2,
    .taps_per_cycle = 4, .cycles_per_point = 4, .lock_periods = 5
};

const RippleConfig *RippleProfile_GetSimulation(void)
{
    return &simulation;
}
