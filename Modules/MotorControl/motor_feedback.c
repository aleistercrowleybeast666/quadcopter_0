#include "motor_feedback.h"
#include <math.h>
#include <stddef.h>

static bool Motor_IsPositive(float v) { return isfinite(v) && v > 0.0f; }
static bool Motor_IsNonnegative(float v) { return isfinite(v) && v >= 0.0f; }
static float Motor_Clamp(float x, float low, float high) { return fminf(high, fmaxf(low, x)); }
static bool Motor_IsFresh(uint64_t now, uint64_t stamp, uint32_t age)
{
    return now >= stamp && now - stamp <= age;
}

MotorResult Motor_UpdateBemf(MotorEstimator *s, const MotorEstimateConfig *c,
                            const MotorOffSample *v)
{
    if (!s || !c || !v) return MOTOR_INVALID;
    if (!Motor_IsPositive(c->ke_v_s_rad) || !Motor_IsPositive(c->max_rad_s) ||
        !Motor_IsPositive(c->aperture_us) || !Motor_IsPositive(c->blank_us) ||
        !Motor_IsNonnegative(c->edge_guard_us) || !Motor_IsPositive(c->recirculation_max_a) ||
        !Motor_IsNonnegative(c->voltage_tolerance_v) || !Motor_IsNonnegative(c->bemf_tau_s))
        return MOTOR_UNAVAILABLE;
    if (!v->valid || !Motor_IsPositive(v->battery_v) || !isfinite(v->switch_v) ||
        !Motor_IsPositive(v->period_us) || !Motor_IsNonnegative(v->phase_us) ||
        !Motor_IsNonnegative(v->duty) || v->duty >= 1.0f || !isfinite(v->current_a) ||
        fabsf(v->current_a) >= c->recirculation_max_a) return MOTOR_UNAVAILABLE;
    /* phase is the start of the ADC acquisition aperture relative to PWM rollover. */
    float first = v->period_us * v->duty + c->blank_us;
    float last = v->period_us - c->edge_guard_us - c->aperture_us;
    if (v->phase_us < first || v->phase_us > last || first >= last) return MOTOR_UNAVAILABLE;
    float emf = v->battery_v - v->switch_v;
    if (emf < -c->voltage_tolerance_v || emf > v->battery_v + c->voltage_tolerance_v)
        return MOTOR_UNAVAILABLE;
    float omega = fmaxf(0.0f, emf) / c->ke_v_s_rad;
    if (!isfinite(omega) || omega > c->max_rad_s) return MOTOR_UNAVAILABLE;
    if (s->bemf.valid && v->sample_us <= s->bemf.sample_us) return MOTOR_INVALID;
    if (s->bemf.valid && Motor_IsFresh(v->sample_us, s->bemf.sample_us, c->max_age_us)) {
        float dt = (float)(v->sample_us - s->bemf.sample_us) * 1.0e-6f;
        omega = s->bemf.omega_rad_s + dt / (c->bemf_tau_s + dt) * (omega - s->bemf.omega_rad_s);
    }
    float window = Motor_Clamp((last - first) / v->period_us, 0.0f, 1.0f);
    float residual = 1.0f - fabsf(v->current_a) / c->recirculation_max_a;
    s->bemf = (MotorSpeed){v->sample_us, omega, sqrtf(window * residual), SPEED_BEMF, true};
    return MOTOR_OK;
}

static bool Motor_IsUsable(MotorSpeed m, const MotorEstimateConfig *c, uint64_t now)
{
    return m.valid && Motor_IsNonnegative(m.omega_rad_s) && m.omega_rad_s <= c->max_rad_s &&
           isfinite(m.confidence) && m.confidence >= c->min_confidence && m.confidence <= 1.0f &&
           Motor_IsFresh(now, m.sample_us, c->max_age_us);
}

static MotorSpeed Motor_SelectSpeed(const MotorEstimateConfig *c, MotorSpeed b, MotorSpeed r)
{
    float difference = fabsf(b.omega_rad_s - r.omega_rad_s);
    float tolerance = c->agree_abs_rad_s + c->agree_fraction * fmaxf(b.omega_rad_s, r.omega_rad_s);
    if (difference > tolerance) {
        /* A harmonic/large disagreement with comparable support is ambiguous. */
        if (fabsf(b.confidence - r.confidence) < c->min_confidence) return (MotorSpeed){0};
        return b.confidence > r.confidence ? b : r;
    }
    float weight = r.confidence / (b.confidence + r.confidence);
    return (MotorSpeed){
        .sample_us=b.sample_us < r.sample_us ? b.sample_us : r.sample_us,
        .omega_rad_s=b.omega_rad_s + weight * (r.omega_rad_s - b.omega_rad_s),
        .confidence=fmaxf(b.confidence, r.confidence), .source=SPEED_FUSION, .valid=true
    };
}

MotorSpeed Motor_EstimateSpeed(MotorEstimator *s, const MotorEstimateConfig *c, MotorSpeedMode mode,
    MotorSpeed ripple, uint64_t now, float current_a, bool current_valid)
{
    if (!s || !c || !Motor_IsPositive(c->max_rad_s) || !Motor_IsPositive(c->min_confidence) ||
        c->min_confidence > 1.0f || !Motor_IsNonnegative(c->agree_fraction) ||
        !Motor_IsNonnegative(c->agree_abs_rad_s)) return (MotorSpeed){0};
    MotorSpeed b = s->bemf, r = ripple, measured = {0};
    bool bv = Motor_IsUsable(b, c, now), rv = r.source == SPEED_RIPPLE && Motor_IsUsable(r, c, now);
    switch (mode) {
    case MOTOR_BEMF: if (bv) measured = b; break;
    case MOTOR_RIPPLE: if (rv) measured = r; break;
    case MOTOR_MODEL:
    case MOTOR_FUSION:
        if (bv && rv) measured = Motor_SelectSpeed(c, b, r);
        else if (bv || rv) measured = bv ? b : r;
        break;
    default: s->last = (MotorSpeed){0}; return s->last;
    }
    if ((mode == MOTOR_FUSION || mode == MOTOR_MODEL) && bv && rv && !measured.valid) {
        s->anchor = (MotorSpeed){0};
        s->last = (MotorSpeed){0};
        return s->last;
    }
    if (measured.valid && (!s->anchor.valid || measured.sample_us > s->anchor.sample_us)) {
        s->anchor = measured;
        s->model_time_us = measured.sample_us;
        s->model_rad_s = measured.omega_rad_s;
    }
    if (mode != MOTOR_MODEL && (measured.valid || mode != MOTOR_FUSION || (bv && rv))) {
        s->last = measured;
        return measured;
    }
    /* Prediction never extends the age of the last independent measurement. */
    s->last = (MotorSpeed){0};
    if (!s->anchor.valid || !c->model_horizon_us ||
        !Motor_IsFresh(now, s->anchor.sample_us, c->model_horizon_us) || now < s->model_time_us ||
        !current_valid || !isfinite(current_a) || !Motor_IsPositive(c->kt_nm_a) ||
        !Motor_IsPositive(c->inertia_kg_m2) || !Motor_IsNonnegative(c->drag_nm_s_rad) ||
        !Motor_IsNonnegative(c->load_nm)) return s->last;
    float dt = (float)(now - s->model_time_us) * 1.0e-6f;
    /* Semi-implicit viscous drag: J*dω/dt = Kt*i - B*ω - load. */
    float omega = (s->model_rad_s + dt * (c->kt_nm_a * current_a - c->load_nm) / c->inertia_kg_m2)
                  / (1.0f + dt * c->drag_nm_s_rad / c->inertia_kg_m2);
    if (!isfinite(omega)) return s->last;
    s->model_rad_s = Motor_Clamp(omega, 0.0f, c->max_rad_s);
    s->model_time_us = now;
    float age_factor = 1.0f - (float)(now - s->anchor.sample_us) / (float)c->model_horizon_us;
    if (age_factor > 0.0f)
        s->last = (MotorSpeed){now, s->model_rad_s, s->anchor.confidence * age_factor, SPEED_MODEL, true};
    return s->last;
}

static uint32_t Motor_AddDuration(uint32_t value, uint32_t step)
{
    return step > UINT32_MAX - value ? UINT32_MAX : value + step;
}

bool Motor_IsFeedbackUsable(MotorSpeed speed, const MotorDriveConfig *c, uint64_t now)
{
    bool measured = speed.source == SPEED_BEMF || speed.source == SPEED_RIPPLE || speed.source == SPEED_FUSION;
    return c && speed.valid && measured && Motor_IsPositive(c->min_speed_confidence) &&
           Motor_IsNonnegative(speed.omega_rad_s) && Motor_IsPositive(speed.confidence) &&
           speed.confidence >= c->min_speed_confidence && speed.confidence <= 1.0f &&
           Motor_IsFresh(now, speed.sample_us, c->feedback_age_us);
}

MotorResult Motor_UpdateDrive(MotorDrive *s, const MotorDriveConfig *c, const MotorDriveInput *v)
{
    if (!s) return MOTOR_INVALID;
    if (!c || !v || !v->enabled || v->baseline_duty == 0.0f) {
        *s = (MotorDrive){0};
        return c && v ? MOTOR_STOPPED : MOTOR_INVALID;
    }
    if (!Motor_IsPositive(c->max_duty) || c->max_duty > 1.0f ||
        !Motor_IsNonnegative(v->baseline_duty) || v->baseline_duty > 1.0f ||
        (unsigned)v->mode > MOTOR_CURRENT_PI) { *s = (MotorDrive){0}; return MOTOR_INVALID; }
    float base = fminf(v->baseline_duty, c->max_duty);
    bool timed = s->running && v->now_us > s->last_us && v->now_us - s->last_us <= c->max_step_us;
    if (s->running && !timed) { *s = (MotorDrive){0}; return MOTOR_INVALID; }
    uint32_t step = timed ? (uint32_t)(v->now_us - s->last_us) : 0;
    float dt = (float)step * 1.0e-6f;
    bool current = v->current_valid && isfinite(v->mean_current_a) &&
                   Motor_IsFresh(v->now_us, v->current_us, c->feedback_age_us);
    bool speed = Motor_IsFeedbackUsable(v->speed, c, v->now_us);
    MotorDriveMode active = MOTOR_DIRECT_PWM;
    float error = 0.0f, ff = base, kp = 0.0f, ki = 0.0f;
    if (timed && Motor_IsPositive(v->battery_v) && Motor_IsPositive(c->duty_slew_per_s)) {
        if (v->mode == MOTOR_SPEED_PI && speed && Motor_IsPositive(c->max_rad_s) &&
            Motor_IsNonnegative(v->target_rad_s) && Motor_IsPositive(c->target_accel_rad_s2) &&
            Motor_IsPositive(c->ke_v_s_rad) && Motor_IsNonnegative(c->resistance_ohm) &&
            Motor_IsNonnegative(c->current_ff_weight) && c->current_ff_weight <= 1.0f &&
            Motor_IsNonnegative(c->current_ff_tau_s) &&
            Motor_IsNonnegative(c->ki_speed) && Motor_IsPositive(c->kp_speed)) {
            active = MOTOR_SPEED_PI;
            if (s->active != active) {
                s->target_rad_s = v->speed.omega_rad_s;
                s->ff_current_a = current ? v->mean_current_a : 0.0f;
            }
            float target = fminf(c->max_rad_s, v->target_rad_s);
            float ramp = c->target_accel_rad_s2 * dt;
            s->target_rad_s += Motor_Clamp(target - s->target_rad_s, -ramp, ramp);
            error = s->target_rad_s - v->speed.omega_rad_s;
            if (current) {
                s->ff_current_a += dt/(dt+c->current_ff_tau_s)*(v->mean_current_a-s->ff_current_a);
            } else {
                s->ff_current_a = 0.0f;
            }
            ff = (c->ke_v_s_rad*s->target_rad_s + c->current_ff_weight*c->resistance_ohm*s->ff_current_a) /
                 v->battery_v;
            kp = c->kp_speed; ki = c->ki_speed;
        } else if (v->mode == MOTOR_CURRENT_PI && current && Motor_IsPositive(c->max_current_a) &&
                   Motor_IsNonnegative(v->target_a) && Motor_IsPositive(c->kp_current) &&
                   Motor_IsNonnegative(c->ki_current)) {
            active = MOTOR_CURRENT_PI;
            error = fminf(v->target_a, c->max_current_a) - v->mean_current_a;
            kp = c->kp_current; ki = c->ki_current;
        }
    }
    float desired = base;
    if (active != MOTOR_DIRECT_PWM) {
        float proportional = ff + kp * error;
        if (s->active != active) s->integral = Motor_Clamp(s->duty - proportional, -c->max_duty, c->max_duty);
        float integral = Motor_Clamp(s->integral + ki * error * dt, -c->max_duty, c->max_duty);
        desired = proportional + integral;
        if (!isfinite(desired)) { *s = (MotorDrive){0}; return MOTOR_INVALID; }
        float step_limit = c->duty_slew_per_s * dt;
        float actual = Motor_Clamp(Motor_Clamp(desired, s->duty - step_limit, s->duty + step_limit),
                                   0.0f, c->max_duty);
        if ((desired - actual) * error <= 0.0f) s->integral = integral;
    } else {
        s->integral = 0.0f;
    }
    /* Direct PWM needs no calibration. Slew only when entering/leaving a feedback loop. */
    bool blend = timed && Motor_IsPositive(c->duty_slew_per_s) &&
                 (active != MOTOR_DIRECT_PWM || s->active != MOTOR_DIRECT_PWM || s->fallback);
    if (blend) {
        float limit = c->duty_slew_per_s * dt;
        desired = Motor_Clamp(desired, s->duty - limit, s->duty + limit);
    }
    s->duty = Motor_Clamp(desired, 0.0f, c->max_duty);
    s->fallback = active == MOTOR_DIRECT_PWM && (v->mode != MOTOR_DIRECT_PWM || (blend && s->duty != base));
    s->active = active;
    s->last_us = v->now_us;
    s->running = true;
    bool stalled = current && speed && c->diag_hold_us && Motor_IsPositive(c->stall_current_a) &&
        s->duty >= c->stall_duty && v->speed.omega_rad_s < c->stall_rad_s &&
        v->mean_current_a >= c->stall_current_a;
    bool overloaded = current && c->diag_hold_us && Motor_IsPositive(c->load_current_a) &&
                      v->mean_current_a >= c->load_current_a;
    s->stall_duration_us = stalled && timed ? Motor_AddDuration(s->stall_duration_us, step) : 0U;
    s->load_duration_us = overloaded && timed ? Motor_AddDuration(s->load_duration_us, step) : 0U;
    s->stalled = stalled && s->stall_duration_us >= c->diag_hold_us;
    s->overloaded = overloaded && s->load_duration_us >= c->diag_hold_us;
    return MOTOR_OK;
}

MotorResult Motor_AddIdentificationSample(MotorIdentification *fit, float u, float i, float w)
{
    if (!fit || !Motor_IsNonnegative(u) || !Motor_IsNonnegative(i) || !Motor_IsNonnegative(w) ||
        fit->count == UINT32_MAX) return MOTOR_INVALID;
    MotorIdentification next = {fit->ii+i*i, fit->iw+i*w, fit->ww+w*w, fit->iu+i*u,
                               fit->wu+w*u, fit->count+1};
    if (!isfinite(next.ii) || !isfinite(next.iw) || !isfinite(next.ww) ||
        !isfinite(next.iu) || !isfinite(next.wu)) return MOTOR_INVALID;
    *fit = next;
    return MOTOR_OK;
}

MotorResult Motor_FitElectricalModel(const MotorIdentification *f, float *r, float *ke)
{
    if (!f || !r || !ke || f->count < 2) return MOTOR_INVALID;
    float scale = f->ii * f->ww;
    float det = scale - f->iw * f->iw;
    if (!Motor_IsPositive(scale) || det <= 1.0e-5f * scale) return MOTOR_UNAVAILABLE;
    float resistance = (f->ww*f->iu - f->iw*f->wu) / det;
    float emf = (f->ii*f->wu - f->iw*f->iu) / det;
    if (!Motor_IsPositive(resistance) || !Motor_IsPositive(emf)) return MOTOR_UNAVAILABLE;
    *r = resistance; *ke = emf;
    return MOTOR_OK;
}
