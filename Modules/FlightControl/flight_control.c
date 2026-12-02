#include "flight_control.h"

#include <math.h>
#include <stddef.h>

static float FlightControl_Clamp(float value, float low, float high)
{
    return fminf(high, fmaxf(low, value));
}

static bool FlightControl_IsMixerValid(const FlightControlConfig *c)
{
    if (!c || !isfinite(c->nominal_voltage_v) || c->nominal_voltage_v <= 0.0f ||
        !isfinite(c->max_duty) || c->max_duty <= 0.0f || c->max_duty > 1.0f) return false;
    int roll = 0, pitch = 0, yaw = 0, rp = 0, ry = 0, py = 0;
    for (size_t i = 0; i < FLIGHT_MOTOR_COUNT; ++i) {
        const FlightMotorConfig *m = &c->motor[i];
        if (m->roll_sign*m->roll_sign != 1 || m->pitch_sign*m->pitch_sign != 1 ||
            m->yaw_sign*m->yaw_sign != 1 || !isfinite(m->duty_gain) || m->duty_gain <= 0.0f) return false;
        roll += m->roll_sign;
        pitch += m->pitch_sign;
        yaw += m->yaw_sign;
        rp += m->roll_sign*m->pitch_sign;
        ry += m->roll_sign*m->yaw_sign;
        py += m->pitch_sign*m->yaw_sign;
    }
    return roll == 0 && pitch == 0 && yaw == 0 && rp == 0 && ry == 0 && py == 0;
}

FlightControlResult FlightControl_Mix(const FlightControlConfig *c, float collective,
    NanoVector3 torque, float battery_v, FlightOutput *out)
{
    if (!out) return FLIGHT_CONTROL_INVALID;
    *out = (FlightOutput){0};
    if (!FlightControl_IsMixerValid(c)) return FLIGHT_CONTROL_BAD_CONFIG;
    if (!Vector_IsFinite(torque) || !isfinite(collective) || collective < 0.0f ||
        collective > 1.0f || !isfinite(battery_v) || battery_v <= 0.0f) return FLIGHT_CONTROL_INVALID;
    float voltage_ratio = battery_v / c->nominal_voltage_v;
    float max_gain = 0.0f, min_diff = 0.0f, max_diff = 0.0f;
    float diff[FLIGHT_MOTOR_COUNT];
    for (size_t i = 0; i < FLIGHT_MOTOR_COUNT; ++i) {
        const FlightMotorConfig *m = &c->motor[i];
        max_gain = fmaxf(max_gain, m->duty_gain);
        diff[i] = m->roll_sign*torque.x + m->pitch_sign*torque.y + m->yaw_sign*torque.z;
        if (!isfinite(diff[i])) return FLIGHT_CONTROL_INVALID;
        min_diff = fminf(min_diff, diff[i]);
        max_diff = fmaxf(max_diff, diff[i]);
    }
    /* Conservative common thrust ceiling keeps the realized differential ratios. */
    float max_speed = c->max_duty * voltage_ratio / max_gain;
    float thrust_limit = max_speed * max_speed;
    float span = max_diff - min_diff;
    if (!isfinite(thrust_limit) || thrust_limit <= 0.0f || !isfinite(span)) return FLIGHT_CONTROL_INVALID;
    float scale = (span > thrust_limit) ? thrust_limit/span : 1.0f;
    float base = FlightControl_Clamp(collective, -min_diff*scale, thrust_limit - max_diff*scale);
    FlightOutput mixed = {.torque = torque, .differential_scale = scale,
                          .saturated = scale < 1.0f || base != collective, .valid = true};
    for (size_t i = 0; i < FLIGHT_MOTOR_COUNT; ++i) {
        mixed.thrust[i] = FlightControl_Clamp(base + diff[i]*scale, 0.0f, thrust_limit);
        float duty = sqrtf(mixed.thrust[i]) * c->motor[i].duty_gain / voltage_ratio;
        if (!isfinite(duty)) return FLIGHT_CONTROL_INVALID;
        mixed.duty[i] = fminf(c->max_duty, duty);
    }
    *out = mixed;
    return FLIGHT_CONTROL_OK;
}

void FlightControl_Reset(FlightController *controller)
{
    if (controller) *controller = (FlightController){0};
}

static bool FlightControl_IsConfigValid(const FlightControlConfig *c)
{
    if (!c || !isfinite(c->attitude_kp) || c->attitude_kp <= 0.0f ||
        !isfinite(c->max_rate_rad_s) || c->max_rate_rad_s <= 0.0f ||
        !isfinite(c->derivative_tau_s) || c->derivative_tau_s <= 0.0f ||
        !c->max_sample_age_us || !c->max_command_age_us || !c->attitude_period_us) return false;
    for (size_t i = 0; i < 3; ++i) {
        const FlightPidConfig *p = &c->axis[i];
        if (!isfinite(p->kp) || !isfinite(p->ki) || !isfinite(p->kd) ||
            !isfinite(p->integral_limit) || !isfinite(p->output_limit) ||
            p->kp < 0.0f || p->ki < 0.0f || p->kd < 0.0f ||
            p->integral_limit < 0.0f || p->output_limit <= 0.0f) return false;
    }
    return true;
}

static NanoVector3 FlightControl_GetTarget(const FlightCommand *cmd, NanoQuaternion q,
                                         const FlightControlConfig *c)
{
    NanoVector3 target = cmd->rate_target_rad_s;
    if (cmd->mode == FLIGHT_CONTROL_ANGLE) {
        NanoQuaternion error = Quaternion_Multiply(Quaternion_Conjugate(q), cmd->attitude_target);
        float gain = 2.0f * c->attitude_kp * ((error.w < 0.0f) ? -1.0f : 1.0f);
        target = Vector_Scale((NanoVector3){error.x, error.y, error.z}, gain);
    }
    return (NanoVector3){FlightControl_Clamp(target.x, -c->max_rate_rad_s, c->max_rate_rad_s),
                         FlightControl_Clamp(target.y, -c->max_rate_rad_s, c->max_rate_rad_s),
                         FlightControl_Clamp(target.z, -c->max_rate_rad_s, c->max_rate_rad_s)};
}

FlightControlResult FlightControl_Step(FlightController *s, const FlightControlConfig *c,
    bool output_enabled, uint64_t now_us, const AttitudeState *a, const FlightCommand *cmd,
    float battery_v, FlightOutput *out)
{
    if (!out) {
        FlightControl_Reset(s);
        return FLIGHT_CONTROL_INVALID;
    }
    *out = (FlightOutput){.sample_us = now_us};
    if (!output_enabled) {
        FlightControl_Reset(s);
        return FLIGHT_CONTROL_DISABLED;
    }
    if (!FlightControl_IsConfigValid(c)) {
        FlightControl_Reset(s);
        return FLIGHT_CONTROL_BAD_CONFIG;
    }
    if (!s || !a || !cmd || !a->valid || !cmd->valid || !Quaternion_IsUnit(a->q_nb) ||
        !Vector_IsFinite(a->rate_rad_s) || (cmd->mode != FLIGHT_CONTROL_ACRO && cmd->mode != FLIGHT_CONTROL_ANGLE) ||
        (cmd->mode == FLIGHT_CONTROL_ANGLE && !Quaternion_IsUnit(cmd->attitude_target)) ||
        (cmd->mode == FLIGHT_CONTROL_ACRO && !Vector_IsFinite(cmd->rate_target_rad_s)) ||
        !isfinite(cmd->collective) || cmd->collective < 0.0f || cmd->collective > 1.0f ||
        !isfinite(battery_v) || battery_v <= 0.0f) {
        FlightControl_Reset(s);
        return FLIGHT_CONTROL_INVALID;
    }
    if (now_us < a->sample_us || now_us - a->sample_us > c->max_sample_age_us ||
        now_us < cmd->sample_us || now_us - cmd->sample_us > c->max_command_age_us ||
        (s->running && (a->sample_us <= s->previous_us ||
                        a->sample_us - s->previous_us > c->max_sample_age_us))) {
        FlightControl_Reset(s);
        return FLIGHT_CONTROL_STALE;
    }
    if (cmd->collective == 0.0f) {
        FlightControl_Reset(s);
        out->valid = true;
        return FLIGHT_CONTROL_OK;
    }
    if (s->running && cmd->mode != s->previous_mode) FlightControl_Reset(s);
    float dt = s->running ? (float)(a->sample_us - s->previous_us)*1.0e-6f : 0.0f;
    if (!s->running || cmd->mode == FLIGHT_CONTROL_ACRO ||
        a->sample_us - s->outer_us >= c->attitude_period_us) {
        s->rate_target = FlightControl_GetTarget(cmd, a->q_nb, c);
        s->outer_us = a->sample_us;
    }
    NanoVector3 e = Vector_Subtract(s->rate_target, a->rate_rad_s);
    NanoVector3 dr = s->running ? Vector_Subtract(a->rate_rad_s, s->previous_rate) : (NanoVector3){0};
    float error[] = {e.x, e.y, e.z}, delta[] = {dr.x, dr.y, dr.z};
    float control[3], candidate[3];
    for (size_t i = 0; i < 3; ++i) {
        const FlightPidConfig *p = &c->axis[i];
        /* Low-pass the derivative of measured rate. This form also handles first dt=0. */
        s->derivative[i] += (delta[i] - dt*s->derivative[i])/(c->derivative_tau_s + dt);
        candidate[i] = FlightControl_Clamp(s->integral[i] + p->ki*dt*error[i],
                                          -p->integral_limit, p->integral_limit);
        float command = p->kp*error[i] + candidate[i] - p->kd*s->derivative[i];
        if (!isfinite(command)) {
            FlightControl_Reset(s);
            return FLIGHT_CONTROL_INVALID;
        }
        control[i] = FlightControl_Clamp(command, -p->output_limit, p->output_limit);
        if ((command - control[i])*error[i] > 0.0f) candidate[i] = s->integral[i];
    }
    FlightControlResult result = FlightControl_Mix(c, cmd->collective,
        (NanoVector3){control[0], control[1], control[2]}, battery_v, out);
    out->sample_us = a->sample_us;
    if (result != FLIGHT_CONTROL_OK) {
        FlightControl_Reset(s);
        return result;
    }
    for (size_t i = 0; i < 3; ++i) {
        if (out->differential_scale >= 1.0f || error[i]*control[i] <= 0.0f)
            s->integral[i] = candidate[i];
    }
    s->running = true;
    s->previous_us = a->sample_us;
    s->previous_mode = cmd->mode;
    s->previous_rate = a->rate_rad_s;
    return FLIGHT_CONTROL_OK;
}
