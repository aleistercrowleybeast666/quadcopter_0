#include "motor_sampling.h"
#include <math.h>
#include <string.h>

MotorResult MotorSampler_Init(MotorSampler *s, const MotorProfile *p)
{
    if (!s) return MOTOR_INVALID;
    *s = (MotorSampler){0};
    if (!p || !p->current_rate_hz || 1000000U % p->current_rate_hz ||
        !p->pwm_hz || p->current_rate_hz % p->pwm_hz || !p->publish_hz ||
        p->current_rate_hz % p->publish_hz || !p->adc_max_count ||
        !isfinite(p->adc_ref_v) || p->adc_ref_v <= 0) return MOTOR_UNAVAILABLE;
    s->step_us = 1000000U / p->current_rate_hz;
    s->taps = p->current_rate_hz / p->pwm_hz;
    for (unsigned m = 0; m < MOTOR_COUNT; ++m) {
        const MotorChannelProfile *c = &p->channel[m];
        float denominator = (float)p->adc_max_count * c->shunt_ohm * c->amplifier_gain;
        if (isfinite(denominator) && denominator > 0 && isfinite(c->current_trim) &&
            c->current_trim > 0 && isfinite(c->current_offset_count)) {
            float gain = p->adc_ref_v * c->current_trim / denominator;
            if (isfinite(gain)) s->current_a_per_count[m] = gain;
        }
    }
    s->profile = p;
    return MOTOR_OK;
}

static bool MotorSampler_IsChannelValid(const MotorProfile *p, const MotorCaptureSample *f, unsigned n)
{
    /* ADC rail values are ambiguous even with a valid DMA completion flag. */
    return (f->valid_mask & (1U << n)) && f->counts[n] > 0 && f->counts[n] < p->adc_max_count;
}

static void MotorSampler_DiscardHistory(MotorSampler *s)
{
    memset(s->motor, 0, sizeof(s->motor));
    memset(s->last_ripple, 0, sizeof(s->last_ripple));
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) Ripple_Reset(&s->ripple[i]);
    if (s->lost_blocks != UINT32_MAX) ++s->lost_blocks;
    s->have_block = false;
}

MotorResult MotorSampler_ProcessBlock(MotorSampler *s, const MotorDmaBlock *b, MotorMeasurements *out)
{
    if (!out) return MOTOR_INVALID;
    *out = (MotorMeasurements){0};
    if (!s || !s->profile || !b || !b->frames || !b->count) return MOTOR_INVALID;
    const MotorProfile *p = s->profile;
    if (b->count > p->current_rate_hz / p->publish_hz || b->first_tap >= s->taps ||
        !isfinite(b->phase_offset_us) || b->phase_offset_us < 0 || b->phase_offset_us >= s->step_us ||
        UINT64_MAX - b->first_us < (b->count - 1U) * s->step_us) return MOTOR_INVALID;
    if (s->have_block && (b->first_us <= s->last_us || b->first_us - s->last_us != s->step_us ||
        b->frames[0].trigger_index != s->next_trigger)) MotorSampler_DiscardHistory(s);
    unsigned tap = b->first_tap;
    uint32_t cycle = b->first_pwm_cycle;
    float period_us = (float)(s->step_us * s->taps);
    unsigned count[MOTOR_COUNT] = {0};
    MotorOffSample candidate[MOTOR_COUNT] = {0};
    for (size_t i = 0; i < b->count; ++i) {
        const MotorCaptureSample *f = &b->frames[i];
        if (f->trigger_index != b->frames[0].trigger_index + (uint32_t)i) {
            MotorSampler_DiscardHistory(s);
            return MOTOR_INVALID;
        }
        uint64_t time = b->first_us + i * s->step_us;
        float phase = (float)(tap * s->step_us) + b->phase_offset_us;
        bool battery_ok = MotorSampler_IsChannelValid(p, f, 8) && p->battery_v_per_count > 0;
        float battery_v = (float)f->counts[8] * p->battery_v_per_count + p->battery_offset_v;
        if (battery_ok && isfinite(battery_v) && battery_v > 0.0f) {
            out->battery_v = battery_v;
            out->battery_us = time;
            out->battery_valid = true;
        }
        if (MotorSampler_IsChannelValid(p, f, 9) && p->total_a_per_count > 0.0f) {
            float total = ((float)f->counts[9] - p->total_zero_count) * p->total_a_per_count;
            if (isfinite(total)) {
                out->total_current_a = total;
                out->total_current_us = time;
                out->total_current_valid = true;
            }
        }
        for (unsigned m = 0; m < MOTOR_COUNT; ++m) {
            const MotorChannelProfile *c = &p->channel[m];
            float current = ((float)f->counts[4+m] - c->current_offset_count) * s->current_a_per_count[m];
            bool valid = MotorSampler_IsChannelValid(p, f, 4+m) && s->current_a_per_count[m] > 0 &&
                         isfinite(current);
            if (valid) { out->mean_current_a[m] += current; ++count[m]; }
            RippleSample rs = {time, current, cycle, valid};
            (void)Ripple_Update(&s->ripple[m], &c->ripple, &rs, &s->last_ripple[m]);
            /* Only the last qualified off tap needs the heavier filter update. */
            if (valid && battery_ok && (f->bemf_window_mask & (1U << m)) &&
                MotorSampler_IsChannelValid(p, f, m) && c->switch_v_per_count > 0 &&
                phase >= period_us * b->duty[m] + c->estimate.blank_us &&
                phase + c->estimate.aperture_us + c->estimate.edge_guard_us <= period_us &&
                fabsf(current) < c->estimate.recirculation_max_a) {
                candidate[m] = (MotorOffSample){time, phase, period_us, b->duty[m],
                    battery_v,
                    (float)f->counts[m] * c->switch_v_per_count + c->switch_offset_v, current, true};
            }
        }
        if (++tap == s->taps) { tap = 0; ++cycle; }
    }
    s->last_us = b->first_us + (b->count - 1U) * s->step_us;
    s->next_trigger = b->frames[b->count-1].trigger_index + 1U;
    s->have_block = true;
    out->publish_us = s->last_us;
    for (unsigned m = 0; m < MOTOR_COUNT; ++m) {
        const MotorChannelProfile *c = &p->channel[m];
        RippleEstimate r = s->last_ripple[m];
        MotorSpeed ripple = {r.sample_us, r.omega_rad_s, r.confidence, SPEED_RIPPLE, r.valid};
        if (!isfinite(b->duty[m]) || b->duty[m] < 0.0f || b->duty[m] >= 1.0f ||
            (1.0f-b->duty[m])*period_us <= c->estimate.blank_us+c->estimate.aperture_us+
                                               c->estimate.edge_guard_us)
            s->motor[m].bemf.valid = false;
        if (candidate[m].valid) (void)Motor_UpdateBemf(&s->motor[m], &c->estimate, &candidate[m]);
        out->current_valid[m] = count[m] == b->count;
        if (count[m]) out->mean_current_a[m] /= (float)count[m];
        out->current_us[m] = out->publish_us;
        out->speed[m] = Motor_EstimateSpeed(&s->motor[m], &c->estimate, c->speed_mode,
            ripple, out->publish_us, out->mean_current_a[m], out->current_valid[m]);
    }
    return MOTOR_OK;
}
