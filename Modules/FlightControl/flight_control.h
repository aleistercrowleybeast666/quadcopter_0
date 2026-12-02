#ifndef __FLIGHT_CONTROL_H
#define __FLIGHT_CONTROL_H

#include "attitude.h"

#define FLIGHT_MOTOR_COUNT 4

typedef enum { FLIGHT_CONTROL_ACRO, FLIGHT_CONTROL_ANGLE } FlightControlMode;
typedef struct {
    float kp, ki, kd;
    float integral_limit;
    float output_limit;
} FlightPidConfig;

typedef struct {
    /* Unit signs for a symmetric X. FLU roll=y, pitch=-x, yaw=reaction sign. */
    int8_t roll_sign, pitch_sign, yaw_sign;
    float duty_gain;
} FlightMotorConfig;

typedef struct {
    FlightPidConfig axis[3];
    FlightMotorConfig motor[FLIGHT_MOTOR_COUNT];
    float attitude_kp;
    float max_rate_rad_s;
    float derivative_tau_s;
    float nominal_voltage_v;
    float max_duty;
    uint32_t max_sample_age_us;
    uint32_t max_command_age_us;
    uint32_t attitude_period_us;
} FlightControlConfig;

typedef struct {
    uint64_t sample_us;
    NanoVector3 rate_target_rad_s;
    NanoQuaternion attitude_target;
    float collective; /* Normalized thrust at nominal voltage. */
    FlightControlMode mode;
    bool valid;
} FlightCommand;

typedef struct {
    float integral[3];
    float derivative[3];
    NanoVector3 previous_rate;
    NanoVector3 rate_target;
    uint64_t previous_us, outer_us;
    FlightControlMode previous_mode;
    bool running;
} FlightController;

typedef struct {
    uint64_t sample_us;
    float duty[FLIGHT_MOTOR_COUNT];
    float thrust[FLIGHT_MOTOR_COUNT]; /* Normalized to one motor at nominal voltage. */
    NanoVector3 torque;              /* Requested normalized mixer differentials. */
    float differential_scale;
    bool saturated;
    bool valid;
} FlightOutput;

typedef enum {
    FLIGHT_CONTROL_OK, FLIGHT_CONTROL_DISABLED, FLIGHT_CONTROL_INVALID,
    FLIGHT_CONTROL_STALE, FLIGHT_CONTROL_BAD_CONFIG
} FlightControlResult;

void FlightControl_Reset(FlightController *controller);
FlightControlResult FlightControl_Mix(const FlightControlConfig *config, float collective,
    NanoVector3 torque, float battery_v, FlightOutput *output);
/* Only the safety manager can grant output_enabled. False clears all PID history. */
FlightControlResult FlightControl_Step(FlightController *controller, const FlightControlConfig *config,
    bool output_enabled, uint64_t now_us, const AttitudeState *attitude, const FlightCommand *command,
    float battery_v, FlightOutput *output);

#endif
