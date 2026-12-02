#include "attitude.h"

#include <math.h>

ImuCalibrationResult ImuCalibration_FitSixFaces(ImuCalibration *calibration,
    NanoVector3 positive, NanoVector3 negative, float gravity_m_s2)
{
    if (!calibration || !Vector_IsFinite(positive) || !Vector_IsFinite(negative) ||
        !isfinite(gravity_m_s2) || gravity_m_s2 <= 0.0f) return IMU_CAL_INVALID;
    NanoVector3 half_span = Vector_Scale(Vector_Subtract(positive, negative), 0.5f);
    if (!Vector_IsFinite(half_span) || half_span.x <= 0.0f ||
        half_span.y <= 0.0f || half_span.z <= 0.0f) return IMU_CAL_INVALID;
    NanoVector3 bias = Vector_Add(negative, half_span);
    NanoVector3 gain = {gravity_m_s2/half_span.x, gravity_m_s2/half_span.y,
                        gravity_m_s2/half_span.z};
    if (!Vector_IsFinite(bias) || !Vector_IsFinite(gain)) return IMU_CAL_INVALID;
    calibration->accel_bias_m_s2 = bias;
    calibration->accel_gain = gain;
    return IMU_CAL_OK;
}

ImuCalibrationResult ImuCalibration_Apply(const ImuCalibration *calibration,
    const FlightImuSample *sensor, FlightImuSample *body)
{
    if (!body) return IMU_CAL_INVALID;
    if (!sensor || !calibration || !sensor->valid ||
        !Quaternion_IsUnit(calibration->sensor_to_body) ||
        !Vector_IsFinite(calibration->accel_gain) || calibration->accel_gain.x <= 0.0f ||
        calibration->accel_gain.y <= 0.0f || calibration->accel_gain.z <= 0.0f) {
        body->valid = false;
        return IMU_CAL_INVALID;
    }
    NanoVector3 a = Vector_Subtract(sensor->specific_force_m_s2, calibration->accel_bias_m_s2);
    a.x *= calibration->accel_gain.x;
    a.y *= calibration->accel_gain.y;
    a.z *= calibration->accel_gain.z;
    FlightImuSample result = *sensor;
    result.specific_force_m_s2 = Quaternion_Rotate(calibration->sensor_to_body, a);
    result.gyro_rad_s = Quaternion_Rotate(calibration->sensor_to_body, sensor->gyro_rad_s);
    result.valid = Vector_IsFinite(result.specific_force_m_s2) && Vector_IsFinite(result.gyro_rad_s);
    *body = result;
    return result.valid ? IMU_CAL_OK : IMU_CAL_INVALID;
}

void Attitude_Reset(AttitudeState *state)
{
    if (state) *state = (AttitudeState){.q_nb = {.w = 1.0f}};
}

static bool Attitude_IsConfigValid(const AttitudeConfig *c)
{
    return c && isfinite(c->gravity_m_s2) && c->gravity_m_s2 > 0.0f &&
        isfinite(c->accel_reject_m_s2) && c->accel_reject_m_s2 > 0.0f &&
        c->accel_reject_m_s2 < c->gravity_m_s2 && isfinite(c->static_accel_spread_m_s2) &&
        c->static_accel_spread_m_s2 > 0.0f && isfinite(c->static_gyro_max_rad_s) &&
        c->static_gyro_max_rad_s > 0.0f && c->alignment_samples >= 2 && c->max_gap_us > 0 &&
        isfinite(c->correction_kp) && c->correction_kp >= 0.0f &&
        isfinite(c->bias_ki) && c->bias_ki >= 0.0f &&
        isfinite(c->bias_limit_rad_s) && c->bias_limit_rad_s >= c->static_gyro_max_rad_s;
}

static AttitudeResult Attitude_Align(AttitudeState *state, const AttitudeConfig *c,
                                    const FlightImuSample *sample, float norm)
{
    bool moving = fabsf(norm - c->gravity_m_s2) > c->static_accel_spread_m_s2 ||
                  Vector_Norm(sample->gyro_rad_s) > c->static_gyro_max_rad_s;
    if (state->alignment_count > 0 &&
        Vector_Norm(Vector_Subtract(sample->specific_force_m_s2, state->alignment_accel_mean)) >
            c->static_accel_spread_m_s2) moving = true;
    if (moving) {
        state->alignment_count = 0;
        state->alignment_accel_mean = (NanoVector3){0};
        state->gyro_bias_rad_s = (NanoVector3){0};
        return ATTITUDE_ALIGNING;
    }
    float weight = 1.0f / (float)++state->alignment_count;
    state->gyro_bias_rad_s = Vector_Add(state->gyro_bias_rad_s,
        Vector_Scale(Vector_Subtract(sample->gyro_rad_s, state->gyro_bias_rad_s), weight));
    state->alignment_accel_mean = Vector_Add(state->alignment_accel_mean,
        Vector_Scale(Vector_Subtract(sample->specific_force_m_s2, state->alignment_accel_mean), weight));
    if (state->alignment_count < c->alignment_samples) return ATTITUDE_ALIGNING;
    NanoVector3 a = state->alignment_accel_mean;
    float pitch = atan2f(-a.x, sqrtf(a.y*a.y + a.z*a.z));
    state->q_nb = Quaternion_FromEuler((NanoVector3){atan2f(a.y, a.z), pitch, 0.0f});
    state->rate_rad_s = Vector_Subtract(sample->gyro_rad_s, state->gyro_bias_rad_s);
    state->valid = Quaternion_IsUnit(state->q_nb);
    return state->valid ? ATTITUDE_OK : ATTITUDE_INVALID_SAMPLE;
}

AttitudeResult Attitude_Update(AttitudeState *state, const AttitudeConfig *c,
                               const FlightImuSample *sample)
{
    if (!state || !Attitude_IsConfigValid(c)) {
        Attitude_Reset(state);
        return ATTITUDE_INVALID_CONFIG;
    }
    if (!sample || !sample->valid || !Vector_IsFinite(sample->gyro_rad_s) ||
        !Vector_IsFinite(sample->specific_force_m_s2)) {
        Attitude_Reset(state);
        return ATTITUDE_INVALID_SAMPLE;
    }
    if (state->have_time && (sample->sample_us <= state->sample_us ||
        sample->sample_us - state->sample_us > c->max_gap_us)) {
        Attitude_Reset(state);
        return ATTITUDE_TIME_ERROR;
    }
    float dt = state->have_time ? (float)(sample->sample_us - state->sample_us)*1.0e-6f : 0.0f;
    state->have_time = true;
    state->sample_us = sample->sample_us;
    float norm = Vector_Norm(sample->specific_force_m_s2);
    if (!isfinite(norm)) {
        Attitude_Reset(state);
        return ATTITUDE_INVALID_SAMPLE;
    }
    state->accel_weight = fmaxf(0.0f, 1.0f - fabsf(norm - c->gravity_m_s2)/c->accel_reject_m_s2);
    if (!state->valid) return Attitude_Align(state, c, sample, norm);
    NanoVector3 error = {0};
    if (state->accel_weight > 0.0f) {
        NanoVector3 up_body = Quaternion_Rotate(Quaternion_Conjugate(state->q_nb),
                                               (NanoVector3){0.0f, 0.0f, 1.0f});
        error = Vector_Scale(Vector_Cross(sample->specific_force_m_s2, up_body),
                             state->accel_weight / norm);
        state->gyro_bias_rad_s = Vector_Subtract(state->gyro_bias_rad_s,
                                                 Vector_Scale(error, c->bias_ki*dt));
        float bias_norm = Vector_Norm(state->gyro_bias_rad_s);
        if (bias_norm > c->bias_limit_rad_s)
            state->gyro_bias_rad_s = Vector_Scale(state->gyro_bias_rad_s, c->bias_limit_rad_s/bias_norm);
    }
    state->rate_rad_s = Vector_Subtract(sample->gyro_rad_s, state->gyro_bias_rad_s);
    NanoVector3 corrected = Vector_Add(state->rate_rad_s, Vector_Scale(error, c->correction_kp));
    state->q_nb = Quaternion_Multiply(state->q_nb,
        Quaternion_FromRotationVector(Vector_Scale(corrected, dt)));
    if (Quaternion_Normalize(&state->q_nb) != NANO_MATH_OK) {
        Attitude_Reset(state);
        return ATTITUDE_INVALID_SAMPLE;
    }
    return ATTITUDE_OK;
}
