#include "imu_filter.h"

ImuFilterResult ImuFilter_Init(ImuFilter *f, uint32_t in_hz, uint32_t out_hz, uint32_t tolerance)
{
    if (!f) return IMU_FILTER_INVALID;
    *f = (ImuFilter){0};
    if (!in_hz || !out_hz || 1000000U % in_hz || in_hz % out_hz ||
        in_hz / out_hz > UINT16_MAX || tolerance >= 1000000U / in_hz) return IMU_FILTER_INVALID;
    f->period_us = 1000000U / in_hz;
    f->tolerance_us = tolerance;
    f->samples_per_output = (uint16_t)(in_hz / out_hz);
    return IMU_FILTER_OK;
}

ImuFilterResult ImuFilter_Update(ImuFilter *f, const FlightImuSample *s, FlightImuSample *out)
{
    if (!out) return IMU_FILTER_INVALID;
    FlightImuSample input = s ? *s : (FlightImuSample){0};
    *out = (FlightImuSample){0};
    if (!f || !f->samples_per_output) return IMU_FILTER_INVALID;
    if (!input.valid || !Vector_IsFinite(input.specific_force_m_s2) || !Vector_IsFinite(input.gyro_rad_s)) {
        f->count = 0;
        f->have_time = false;
        return IMU_FILTER_INVALID;
    }
    if (f->have_time && (input.sample_us <= f->last_us ||
        input.sample_us - f->last_us < f->period_us - f->tolerance_us ||
        input.sample_us - f->last_us > f->period_us + f->tolerance_us)) {
        f->count = 0;
        f->have_time = false;
        return IMU_FILTER_GAP;
    }
    if (!f->count) {
        f->first_us = input.sample_us;
        f->gyro_sum = f->accel_sum = (NanoVector3){0};
    }
    f->last_us = input.sample_us;
    f->have_time = true;
    f->gyro_sum = Vector_Add(f->gyro_sum, input.gyro_rad_s);
    f->accel_sum = Vector_Add(f->accel_sum, input.specific_force_m_s2);
    if (++f->count < f->samples_per_output) return IMU_FILTER_WAIT;
    float weight = 1.0f / (float)f->count;
    f->count = 0;
    out->sample_us = f->first_us + (f->last_us - f->first_us)/2U;
    out->gyro_rad_s = Vector_Scale(f->gyro_sum, weight);
    out->specific_force_m_s2 = Vector_Scale(f->accel_sum, weight);
    out->valid = Vector_IsFinite(out->gyro_rad_s) && Vector_IsFinite(out->specific_force_m_s2);
    return out->valid ? IMU_FILTER_OK : IMU_FILTER_INVALID;
}
