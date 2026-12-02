#ifndef __MOTOR_CAPTURE_H
#define __MOTOR_CAPTURE_H

#include <stddef.h>
#include <stdint.h>

#define MOTOR_CAPTURE_CHANNELS 10U
#define MOTOR_CAPTURE_MASK     0x03FFU
#define MOTOR_CAPTURE_HEADER_BYTES 106U
#define MOTOR_CAPTURE_MAX_SAMPLE_BYTES 30U

/* Channel order: Vsw M1..4, independent current M1..4, VBAT, total current. */
typedef struct
{
    uint32_t rate_hz;
    uint32_t pwm_hz;
    uint64_t start_us;
    uint16_t channel_mask;
    uint8_t adc_bits;
    float gain[MOTOR_CAPTURE_CHANNELS];   /* V/count or A/count; zero = uncalibrated */
    float offset[MOTOR_CAPTURE_CHANNELS]; /* V or A after applying gain */
} MotorCaptureConfig;

typedef struct
{
    uint32_t trigger_index;
    uint16_t valid_mask;
    uint8_t bemf_window_mask; /* M1..M4: observed valid off-window after decay. */
    uint16_t counts[MOTOR_CAPTURE_CHANNELS];
} MotorCaptureSample;

typedef enum
{
    MOTOR_CAPTURE_OK, MOTOR_CAPTURE_INVALID, MOTOR_CAPTURE_NO_SPACE
} MotorCaptureResult;

/* Encode sealed bench buffers outside the DMA/flight-control path. */
MotorCaptureResult MotorCapture_EncodeHeader(const MotorCaptureConfig *config, uint8_t *output,
                                            size_t capacity, size_t *written);
MotorCaptureResult MotorCapture_EncodeSample(const MotorCaptureConfig *config,
                                            const MotorCaptureSample *sample, uint8_t *output,
                                            size_t capacity, size_t *written);

#endif
