#include "ripple.h"

#include <float.h>
#include <math.h>

#define RIPPLE_TWO_PI 6.28318530718f

void Ripple_Reset(RippleState *s)
{
    if (s) *s = (RippleState){.estimate = {.flags = RIPPLE_FLAG_ACQUIRING}};
}

static bool Ripple_IsConfigValid(const RippleConfig *c)
{
    if (!c || !isfinite(c->pwm_hz) || c->pwm_hz <= 0.0f || !c->taps_per_cycle ||
        !c->cycles_per_point || c->lock_periods < 3) return false;
    float point_hz = c->pwm_hz/(float)c->cycles_per_point;
    return isfinite(c->min_hz) && isfinite(c->max_hz) && c->min_hz > 0.0f &&
           c->max_hz > c->min_hz && c->max_hz*6.0f < point_hz &&
           isfinite(c->min_signal_a) && c->min_signal_a > 0.0f &&
           isfinite(c->current_limit_a) && c->current_limit_a > c->min_signal_a &&
           c->current_limit_a < sqrtf(FLT_MAX)/4.0f &&
           isfinite(c->pulses_per_revolution) && c->pulses_per_revolution >= 0.0f &&
           isfinite(c->min_snr) && c->min_snr > 1.0f &&
           isfinite(c->dc_cutoff_hz) && c->dc_cutoff_hz > 0.0f &&
           isfinite(c->lowpass_cutoff_hz) && c->lowpass_cutoff_hz > c->dc_cutoff_hz &&
           c->lowpass_cutoff_hz < 0.5f*point_hz &&
           isfinite(c->power_cutoff_hz) && c->power_cutoff_hz > 0.0f && c->power_cutoff_hz < c->min_hz &&
           isfinite(c->pll_bandwidth_hz) && c->pll_bandwidth_hz > 0.0f && c->pll_bandwidth_hz < c->min_hz &&
           isfinite(c->pll_damping) && c->pll_damping > 0.0f && c->pll_damping <= 2.0f &&
           isfinite(c->harmonic_tolerance) && c->harmonic_tolerance > 0.0f && c->harmonic_tolerance < 0.2f &&
           isfinite(c->alternating_peak_ratio) && c->alternating_peak_ratio > 1.0f &&
           isfinite(c->noise_floor_a) && c->noise_floor_a > 0.0f &&
           isfinite(c->full_confidence_snr) && c->full_confidence_snr >= c->min_snr &&
           isfinite(c->coherence_alpha) && c->coherence_alpha > 0.0f && c->coherence_alpha <= 1.0f &&
           isfinite(c->tap_tolerance) && c->tap_tolerance > 0.0f && c->tap_tolerance < 1.0f && c->warmup_periods &&
           isfinite(c->max_period_error) && c->max_period_error > 0.0f && c->max_period_error < 0.45f &&
           c->timeout_us > 1.0e6f/c->min_hz && c->pwm_hz*(float)c->taps_per_cycle <= 1.0e6f;
}

static float Ripple_GetPole(float normalized_cutoff)
{
    float pole = RIPPLE_TWO_PI * normalized_cutoff;
    return pole/(1.0f + pole);
}

static void Ripple_Reject(RippleState *s, RippleFlags reason)
{
    s->estimate.flags = reason;
    s->estimate.valid = false;
    s->estimate.ripple_valid = false;
    s->estimate.confidence = 0.0f;
    s->estimate.omega_rad_s = 0.0f;
    s->good_periods = 0;
}

static RippleResult Ripple_DropInput(RippleState *s, RippleEstimate *out)
{
    Ripple_Reset(s);
    Ripple_Reject(s, RIPPLE_FLAG_SAMPLE);
    *out = s->estimate;
    return RIPPLE_BAD_SAMPLE;
}

static void Ripple_TrackPeriod(RippleState *s, const RippleConfig *c, uint64_t edge_us,
                               float peak, float previous_peak)
{
    if (!s->have_crossing) {
        s->crossing_us = edge_us;
        s->have_crossing = true;
        return;
    }
    uint64_t elapsed_us = edge_us - s->crossing_us;
    s->crossing_us = edge_us;
    if (elapsed_us == 0) return;
    float observed_hz = 1.0e6f/(float)elapsed_us;
    if (observed_hz < c->min_hz || observed_hz > c->max_hz || peak < c->min_signal_a) {
        Ripple_Reject(s, RIPPLE_FLAG_PERIOD);
        return;
    }
    float ratio = s->pll_hz > 0.0f ? observed_hz/s->pll_hz : 1.0f;
    float multiple = ratio >= 1.0f ? ratio : 1.0f/ratio;
    bool harmonic_ratio = fabsf(multiple*0.5f - 1.0f) < c->harmonic_tolerance ||
                          fabsf(multiple/3.0f - 1.0f) < c->harmonic_tolerance;
    bool alternating_peaks = previous_peak > c->min_signal_a &&
        (peak > c->alternating_peak_ratio*previous_peak || previous_peak > c->alternating_peak_ratio*peak);
    if (harmonic_ratio || alternating_peaks || (s->harmonic_hold && fabsf(ratio - 1.0f) > c->max_period_error)) {
        s->harmonic_hold = true;
        Ripple_Reject(s, RIPPLE_FLAG_HARMONIC);
        return;
    }
    if (fabsf(1.0f/ratio - 1.0f) > c->max_period_error) {
        Ripple_Reject(s, RIPPLE_FLAG_PERIOD);
        return;
    }
    s->harmonic_hold = false;
    if (s->estimate.snr < c->min_snr) {
        Ripple_Reject(s, RIPPLE_FLAG_LOW_SNR);
        return;
    }
    if (s->good_periods == 0) {
        s->pll_hz = observed_hz;
        s->phase = 0.0f;
        s->coherence = 1.0f;
    } else {
        /* Phase is cycles since the loop's predicted rising edge, modulo one.
         * Advancing the loop when an edge arrives early increases frequency. */
        float phase_error = s->phase > 0.5f ? s->phase - 1.0f : s->phase;
        float step = RIPPLE_TWO_PI*c->pll_bandwidth_hz/observed_hz;
        float phase_term = 2.0f*c->pll_damping*step;
        float denom = 1.0f + phase_term + step*step;
        s->pll_hz += step/(1.0f+step)*(observed_hz - s->pll_hz) -
                     step*step/denom*phase_error*observed_hz;
        s->pll_hz = fminf(c->max_hz, fmaxf(c->min_hz, s->pll_hz));
        s->phase -= phase_term/denom*phase_error;
        s->phase -= floorf(s->phase);
        float period_quality = fmaxf(0.0f, 1.0f - fabsf(1.0f/ratio - 1.0f)/c->max_period_error);
        s->coherence += c->coherence_alpha*(period_quality - s->coherence);
    }
    if (s->good_periods < c->lock_periods) ++s->good_periods;
    s->estimate.sample_us = edge_us;
    s->estimate.ripple_hz = s->pll_hz;
    s->estimate.ripple_valid = s->good_periods >= c->lock_periods;
    s->estimate.confidence = s->coherence * fminf(1.0f, s->estimate.snr/c->full_confidence_snr) *
                             ((float)s->good_periods/(float)c->lock_periods);
    s->estimate.flags = s->estimate.ripple_valid ? RIPPLE_FLAG_NONE : RIPPLE_FLAG_ACQUIRING;
    s->estimate.valid = s->estimate.ripple_valid && c->pulses_per_revolution > 0.0f;
    if (c->pulses_per_revolution == 0.0f) {
        s->estimate.flags = (RippleFlags)(s->estimate.flags | RIPPLE_FLAG_UNCALIBRATED);
    }
    s->estimate.omega_rad_s = s->estimate.valid ? RIPPLE_TWO_PI*s->pll_hz/c->pulses_per_revolution : 0.0f;
    if (!isfinite(s->estimate.omega_rad_s)) Ripple_Reject(s, RIPPLE_FLAG_UNCALIBRATED);
}

static void Ripple_FilterPoint(RippleState *s, const RippleConfig *c, float input, uint64_t now)
{
    if (!s->have_filter) {
        s->have_filter = true;
        s->warmup_us = now;
        s->filtered_us = now;
        s->dc_a = input;
        s->previous_input_a = input;
        return;
    }
    uint64_t delta_us = now - s->filtered_us;
    uint64_t previous_us = s->filtered_us;
    s->filtered_us = now;
    float old = s->lowpass2_a;
    s->dc_a += s->dc_alpha*(input - s->dc_a);
    s->lowpass1_a += s->lp_alpha*(input - s->dc_a - s->lowpass1_a);
    s->lowpass2_a += s->lp_alpha*(s->lowpass1_a - s->lowpass2_a);
    float diff = input - s->previous_input_a;
    /* For independent white noise the second difference has 6 times its variance. */
    float noise = diff - s->previous_delta_a;
    s->previous_input_a = input;
    s->previous_delta_a = diff;
    s->noise_sq += s->power_alpha*(noise*noise/6.0f - s->noise_sq);
    s->signal_sq += s->power_alpha*(s->lowpass2_a*s->lowpass2_a - s->signal_sq);
    float noise_floor = c->noise_floor_a;
    s->estimate.snr = sqrtf(s->signal_sq / fmaxf(noise_floor*noise_floor, s->noise_sq));
    s->peak_a = fmaxf(s->peak_a, s->lowpass2_a);
    s->phase += (float)delta_us*1.0e-6f*s->pll_hz;
    s->phase -= floorf(s->phase);
    if (s->lowpass2_a < -c->min_signal_a) s->crossing_armed = true;
    if (s->crossing_armed && old <= 0.0f && s->lowpass2_a > 0.0f) {
        s->crossing_armed = false;
        float fraction = -old/(s->lowpass2_a - old);
        uint64_t edge_us = previous_us + (uint64_t)(fraction*(float)delta_us);
        if ((float)(now - s->warmup_us) >= (float)c->warmup_periods*1.0e6f/c->min_hz) {
            /* Evaluate PLL at the interpolated crossing then restore time to now. */
            float tail_s = (float)(now - edge_us)*1.0e-6f;
            s->phase -= tail_s*s->pll_hz;
            s->phase -= floorf(s->phase);
            Ripple_TrackPeriod(s, c, edge_us, s->peak_a, s->previous_peak_a);
            s->phase += tail_s*s->pll_hz;
            s->phase -= floorf(s->phase);
        }
        s->previous_peak_a = s->peak_a;
        s->peak_a = 0.0f;
    }
    if (s->have_crossing && now - s->crossing_us > c->timeout_us) {
        Ripple_Reject(s, RIPPLE_FLAG_TIMEOUT);
        s->have_crossing = false;
        s->pll_hz = 0.0f;
        s->harmonic_hold = false;
        s->previous_peak_a = 0.0f;
    } else if (!s->have_crossing && now - s->warmup_us > c->timeout_us) {
        Ripple_Reject(s, RIPPLE_FLAG_LOW_SNR);
    }
}

RippleResult Ripple_Update(RippleState *s, const RippleConfig *c, const RippleSample *in, RippleEstimate *out)
{
    if (!out) return RIPPLE_BAD_SAMPLE;
    *out = (RippleEstimate){.flags = RIPPLE_FLAG_SAMPLE};
    if (!s) return RIPPLE_BAD_SAMPLE;
    if (!s->config_ref || s->config_ref != c) {
        Ripple_Reset(s);
        if (!Ripple_IsConfigValid(c)) return RIPPLE_INVALID_CONFIG;
        s->config_ref = c;
        float point_hz = c->pwm_hz/(float)c->cycles_per_point;
        s->dc_alpha = Ripple_GetPole(c->dc_cutoff_hz / point_hz);
        s->lp_alpha = Ripple_GetPole(c->lowpass_cutoff_hz / point_hz);
        s->power_alpha = Ripple_GetPole(c->power_cutoff_hz / point_hz);
        s->nominal_tap_us = 1.0e6f/(c->pwm_hz*(float)c->taps_per_cycle);
    }
    if (!in || !in->valid || !isfinite(in->current_a) || fabsf(in->current_a) > c->current_limit_a)
        return Ripple_DropInput(s, out);
    if (s->have_input) {
        uint32_t cycle_delta = in->pwm_cycle - s->pwm_cycle;
        if (in->sample_us <= s->input_us) return Ripple_DropInput(s, out);
        float tap_us = (float)(in->sample_us - s->input_us);
        if (fabsf(tap_us - s->nominal_tap_us) > c->tap_tolerance*s->nominal_tap_us ||
            cycle_delta > 1 || (cycle_delta == 0 && s->taps == c->taps_per_cycle))
            return Ripple_DropInput(s, out);
        if (cycle_delta == 1) {
            if (s->taps == c->taps_per_cycle) {
                ++s->cycles;
                s->cycle_mean += (s->tap_mean - s->cycle_mean)/(float)s->cycles;
            } else if (s->cycle_aligned) {
                return Ripple_DropInput(s, out);
            }
            s->cycle_aligned = true;
            if (s->cycles == c->cycles_per_point) {
                /* Stamp the average at the center of the acquired aperture. */
                uint64_t back_us = (uint64_t)(0.5f*s->nominal_tap_us*
                    ((float)c->taps_per_cycle*(float)c->cycles_per_point + 1.0f));
                uint64_t midpoint_us = in->sample_us >= back_us ? in->sample_us - back_us : 0;
                Ripple_FilterPoint(s, c, s->cycle_mean, midpoint_us);
                s->cycles = 0;
                s->cycle_mean = 0.0f;
            }
            s->taps = 0;
            s->tap_mean = 0.0f;
        }
    }
    s->have_input = true;
    s->input_us = in->sample_us;
    s->pwm_cycle = in->pwm_cycle;
    ++s->taps;
    s->tap_mean += (in->current_a - s->tap_mean)/(float)s->taps;
    *out = s->estimate;
    return out->ripple_valid ? RIPPLE_OK : RIPPLE_WAITING;
}
