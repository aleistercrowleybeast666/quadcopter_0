#ifndef __MOTOR_FEEDBACK_H
#define __MOTOR_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_COUNT 4U
typedef enum { MOTOR_BEMF, MOTOR_RIPPLE, MOTOR_FUSION, MOTOR_MODEL } MotorSpeedMode;
typedef enum { SPEED_NONE, SPEED_BEMF, SPEED_RIPPLE, SPEED_FUSION, SPEED_MODEL } MotorSpeedSource;
typedef enum { MOTOR_DIRECT_PWM, MOTOR_SPEED_PI, MOTOR_CURRENT_PI } MotorDriveMode;
typedef struct {
    uint64_t sample_us;
    float omega_rad_s, confidence;
    MotorSpeedSource source;
    bool valid;
} MotorSpeed;
typedef struct {
    float ke_v_s_rad, resistance_ohm, inductance_h, kt_nm_a, inertia_kg_m2;
    float drag_nm_s_rad, load_nm, max_rad_s;
    float blank_us, aperture_us, edge_guard_us, recirculation_max_a, voltage_tolerance_v;
    float bemf_tau_s, agree_abs_rad_s, agree_fraction, min_confidence;
    uint32_t max_age_us, model_horizon_us;
} MotorEstimateConfig;
typedef struct {
    uint64_t sample_us;
    float phase_us, period_us, duty, battery_v, switch_v, current_a;
    bool valid;
} MotorOffSample;
typedef struct {
    MotorSpeed bemf, last, anchor;
    uint64_t model_time_us;
    float model_rad_s;
} MotorEstimator;
typedef struct {
    float max_duty, max_rad_s, max_current_a, kp_speed, ki_speed, kp_current, ki_current;
    float ke_v_s_rad, resistance_ohm, target_accel_rad_s2, duty_slew_per_s;
    float current_ff_weight, current_ff_tau_s; /* R*i term only; 0 weight disables it. */
    float stall_duty, stall_rad_s, stall_current_a, load_current_a, min_speed_confidence;
    uint32_t diag_hold_us, max_step_us, feedback_age_us;
} MotorDriveConfig;
typedef struct {
    uint64_t now_us, current_us;
    float baseline_duty, target_rad_s, target_a, mean_current_a, battery_v;
    bool enabled, current_valid;
    MotorDriveMode mode;
    MotorSpeed speed;
} MotorDriveInput;
typedef struct {
    uint64_t last_us;
    uint32_t stall_duration_us, load_duration_us;
    float duty, integral, target_rad_s, ff_current_a;
    MotorDriveMode active;
    bool running, fallback, stalled, overloaded;
} MotorDrive;
typedef enum { MOTOR_OK, MOTOR_UNAVAILABLE, MOTOR_INVALID, MOTOR_STOPPED } MotorResult;

MotorResult Motor_UpdateBemf(MotorEstimator *state, const MotorEstimateConfig *config,
                            const MotorOffSample *sample);
MotorSpeed Motor_EstimateSpeed(MotorEstimator *state, const MotorEstimateConfig *config,
    MotorSpeedMode mode, MotorSpeed ripple, uint64_t now_us, float current_a, bool current_valid);
MotorResult Motor_UpdateDrive(MotorDrive *drive, const MotorDriveConfig *config,
                             const MotorDriveInput *input);
bool Motor_IsFeedbackUsable(MotorSpeed speed, const MotorDriveConfig *config, uint64_t now_us);

/* Least-squares fit on steady samples from an independent calibrated tachometer.
 * Supply mean armature voltage including bridge/freewheel losses, and mean current. */
typedef struct { float ii, iw, ww, iu, wu; uint32_t count; } MotorIdentification;
MotorResult Motor_AddIdentificationSample(MotorIdentification *fit, float voltage_v,
                                         float current_a, float reference_rad_s);
MotorResult Motor_FitElectricalModel(const MotorIdentification *fit, float *resistance_ohm,
                                    float *ke_v_s_rad);

#endif
