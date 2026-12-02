#ifndef __MOTOR_PROFILE_H
#define __MOTOR_PROFILE_H

#include "board.h"
#include "motor_feedback.h"
#include "ripple.h"

typedef struct {
    float shunt_ohm, amplifier_gain, current_offset_count, current_trim;
    float switch_v_per_count, switch_offset_v;
    MotorEstimateConfig estimate;
    MotorDriveConfig drive;
    RippleConfig ripple;
    MotorSpeedMode speed_mode;
} MotorChannelProfile;
typedef struct {
    uint32_t current_rate_hz, publish_hz, pwm_hz;
    uint16_t adc_max_count;
    float adc_ref_v, battery_v_per_count, battery_offset_v, total_a_per_count, total_zero_count;
    MotorChannelProfile channel[MOTOR_COUNT];
} MotorProfile;
void MotorProfile_Load(MotorProfile *profile, BoardRevision board);

#endif
