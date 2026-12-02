#include "flight_profile.h"

static const FlightProfile simulation_profile = {
    .attitude = {
        .gravity_m_s2 = 9.80665f, .accel_reject_m_s2 = 2.0f,
        .static_gyro_max_rad_s = 0.08f, .static_accel_spread_m_s2 = 0.4f,
        .correction_kp = 2.0f, .bias_ki = 0.04f, .bias_limit_rad_s = 0.15f,
        .alignment_samples = 256, .max_gap_us = 3000
    },
    .imu = {.sensor_to_body = {.w = 1.0f}, .accel_gain = {1.0f, 1.0f, 1.0f}},
    .control = {
        .axis = {{0.045f, 0.035f, 0.0007f, 0.12f, 0.40f},
                 {0.045f, 0.035f, 0.0007f, 0.12f, 0.40f},
                 {0.08f, 0.04f, 0.0008f, 0.12f, 0.35f}},
        .motor = {{1, -1, -1, 1.0f}, {-1, -1, 1, 1.0f},
                  {-1, 1, -1, 1.0f}, {1, 1, 1, 1.0f}},
        .attitude_kp = 4.0f, .max_rate_rad_s = 8.0f, .derivative_tau_s = 0.008f,
        .nominal_voltage_v = 3.8f, .max_duty = 0.95f,
        .max_sample_age_us = 3000, .max_command_age_us = 100000, .attitude_period_us = 4000
    }
};

const FlightProfile *FlightProfile_GetSimulation(void)
{
    return &simulation_profile;
}
