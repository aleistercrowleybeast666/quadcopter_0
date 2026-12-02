#include "motor_capture.h"
#include "Modules/Communication/wire.h"
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128, "capture format requires binary32");

static void MotorCapture_WriteFloat(uint8_t *dest, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    Wire_WriteU32(dest, bits);
}

static bool MotorCapture_IsShapeValid(const MotorCaptureConfig *config)
{
    return config && config->rate_hz && config->adc_bits > 0U && config->adc_bits <= 16U &&
           config->channel_mask && !(config->channel_mask & ~MOTOR_CAPTURE_MASK);
}

MotorCaptureResult MotorCapture_EncodeHeader(const MotorCaptureConfig *config, uint8_t *output,
                                            size_t capacity, size_t *written)
{
    if (!written) return MOTOR_CAPTURE_INVALID;
    *written = 0;
    if (!MotorCapture_IsShapeValid(config) || !output) return MOTOR_CAPTURE_INVALID;
    if (capacity < MOTOR_CAPTURE_HEADER_BYTES) return MOTOR_CAPTURE_NO_SPACE;
    for (unsigned i = 0; i < MOTOR_CAPTURE_CHANNELS; ++i)
    {
        if (!isfinite(config->gain[i]) || !isfinite(config->offset[i])) return MOTOR_CAPTURE_INVALID;
    }
    memcpy(output, "NADC", 4);
    output[4] = 1;
    output[5] = config->adc_bits;
    Wire_WriteU16(output + 6, config->channel_mask);
    Wire_WriteU32(output + 8, config->rate_hz);
    Wire_WriteU32(output + 12, config->pwm_hz);
    Wire_WriteU64(output + 16, config->start_us);
    for (unsigned i = 0; i < MOTOR_CAPTURE_CHANNELS; ++i)
    {
        MotorCapture_WriteFloat(output + 24 + 8 * i, config->gain[i]);
        MotorCapture_WriteFloat(output + 28 + 8 * i, config->offset[i]);
    }
    Wire_WriteU16(output + 104, Wire_Crc16(output, 104));
    *written = MOTOR_CAPTURE_HEADER_BYTES;
    return MOTOR_CAPTURE_OK;
}

MotorCaptureResult MotorCapture_EncodeSample(const MotorCaptureConfig *config,
                                            const MotorCaptureSample *sample, uint8_t *output,
                                            size_t capacity, size_t *written)
{
    if (!written) return MOTOR_CAPTURE_INVALID;
    *written = 0;
    if (!MotorCapture_IsShapeValid(config) || !sample || !output ||
        (sample->valid_mask & ~config->channel_mask) ||
        (sample->bemf_window_mask & ~(sample->valid_mask & 0x0FU))) return MOTOR_CAPTURE_INVALID;
    size_t count = 0;
    for (unsigned i = 0; i < MOTOR_CAPTURE_CHANNELS; ++i)
    {
        if (config->channel_mask & (1U << i))
        {
            if (sample->counts[i] >= (1UL << config->adc_bits)) return MOTOR_CAPTURE_INVALID;
            ++count;
        }
    }
    size_t size = 10U + 2U * count;
    if (capacity < size) return MOTOR_CAPTURE_NO_SPACE;
    Wire_WriteU32(output, sample->trigger_index);
    Wire_WriteU16(output + 4, sample->valid_mask);
    Wire_WriteU16(output + 6, sample->bemf_window_mask);
    size_t pos = 8;
    for (unsigned i = 0; i < MOTOR_CAPTURE_CHANNELS; ++i)
    {
        if (config->channel_mask & (1U << i))
        {
            Wire_WriteU16(output + pos, sample->counts[i]);
            pos += 2;
        }
    }
    Wire_WriteU16(output + pos, Wire_Crc16(output, pos));
    *written = size;
    return MOTOR_CAPTURE_OK;
}
