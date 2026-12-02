#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include "nano_math.h"
#include <stdint.h>

/* Inputs are FLU specific force and angular rate at acquisition time. */
typedef struct {
    uint64_t sample_us;
    NanoVector3 gyro_rad_s;
    NanoVector3 specific_force_m_s2;
    bool valid;
} FlightImuSample;

typedef struct {
    float gravity_m_s2;
    float accel_reject_m_s2;
    float static_gyro_max_rad_s;
    float static_accel_spread_m_s2;
    float correction_kp;
    float bias_ki;
    float bias_limit_rad_s;
    uint32_t alignment_samples;
    uint32_t max_gap_us;
} AttitudeConfig;

typedef struct {
    NanoQuaternion q_nb;
    NanoVector3 gyro_bias_rad_s;
    NanoVector3 rate_rad_s;
    NanoVector3 alignment_accel_mean;
    float accel_weight;
    uint64_t sample_us;
    uint32_t alignment_count;
    bool have_time;
    bool valid;
} AttitudeState;

typedef enum {
    ATTITUDE_OK, ATTITUDE_ALIGNING, ATTITUDE_INVALID_SAMPLE,
    ATTITUDE_TIME_ERROR, ATTITUDE_INVALID_CONFIG
} AttitudeResult;

typedef struct {
    NanoQuaternion sensor_to_body;
    NanoVector3 accel_bias_m_s2;
    NanoVector3 accel_gain;
} ImuCalibration;

typedef enum { IMU_CAL_OK, IMU_CAL_INVALID } ImuCalibrationResult;

/* Supply the three measured positive and negative face extrema, in sensor axes.
 * Each component is the mean on the corresponding stationary axis-aligned face. */
ImuCalibrationResult ImuCalibration_FitSixFaces(ImuCalibration *calibration,
    NanoVector3 positive, NanoVector3 negative, float gravity_m_s2);
ImuCalibrationResult ImuCalibration_Apply(const ImuCalibration *calibration,
    const FlightImuSample *sensor, FlightImuSample *body);
void Attitude_Reset(AttitudeState *state);
AttitudeResult Attitude_Update(AttitudeState *state, const AttitudeConfig *config,
                               const FlightImuSample *sample);

#endif
