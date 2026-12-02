#ifndef __MOTOR_SAMPLING_H
#define __MOTOR_SAMPLING_H

#include "motor_profile.h"
#include "motor_capture.h"

/* A sealed DMA block starts on a known timer trigger. Duty stays constant
 * within each block; split the descriptor at a timer shadow-register update. */
typedef struct {
    const MotorCaptureSample *frames;
    size_t count;
    uint64_t first_us;
    uint32_t first_pwm_cycle;
    uint16_t first_tap;
    float phase_offset_us, duty[MOTOR_COUNT];
} MotorDmaBlock;
typedef struct {
    uint64_t publish_us, current_us[MOTOR_COUNT];
    uint64_t battery_us, total_current_us;
    float battery_v, total_current_a;
    bool battery_valid, total_current_valid;
    MotorSpeed speed[MOTOR_COUNT];
    float mean_current_a[MOTOR_COUNT];
    bool current_valid[MOTOR_COUNT];
} MotorMeasurements;
typedef struct {
    const MotorProfile *profile;
    RippleState ripple[MOTOR_COUNT];
    RippleEstimate last_ripple[MOTOR_COUNT];
    MotorEstimator motor[MOTOR_COUNT];
    float current_a_per_count[MOTOR_COUNT];
    uint32_t step_us, taps, next_trigger;
    uint64_t last_us;
    uint32_t lost_blocks;
    bool have_block;
} MotorSampler;

MotorResult MotorSampler_Init(MotorSampler *sampler, const MotorProfile *profile);
MotorResult MotorSampler_ProcessBlock(MotorSampler *sampler, const MotorDmaBlock *block,
                                     MotorMeasurements *out);

#endif
