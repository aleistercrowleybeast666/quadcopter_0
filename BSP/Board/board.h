#ifndef __BOARD_H
#define __BOARD_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BOARD_UNASSIGNED = 0,
    BOARD_SIL
} BoardRevision;

typedef struct {
    uint16_t imu, filter, propagation, rate, angle, eskf, motor_speed;
    uint16_t pwm, power, rc, telemetry, barometer, magnetometer;
    uint16_t height, position, log, osd, health;
} BoardRateHz;

typedef struct {
    uint32_t control_timeout_us, imu_timeout_us, link_timeout_us;
    uint32_t battery_timeout_us, test_duration_us;
    float arm_throttle_max, test_duty_max, critical_v, arm_min_v, max_tilt_rad;
} BoardSafetyLimits;

typedef struct {
    BoardRevision revision;
    const char *name;
    BoardRateHz hz;
    BoardSafetyLimits limits;
    /* Each FLU axis names a signed sensor axis, ±1..3. */
    int8_t imu_axis[3];
    bool adc_calibrated;
    float battery_v_per_count, current_a_per_count, current_zero_count;
} BoardConfig;

const BoardConfig *Board_GetConfig(BoardRevision revision);
bool Board_IsRotationValid(const int8_t axes[3]);

#endif
