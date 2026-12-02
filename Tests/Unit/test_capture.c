#include "Modules/MotorControl/motor_capture.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/* With a path, also emit a constant-speed calibration fixture for the PC tool. */
int main(int argc, char **argv)
{
    MotorCaptureConfig config = {
        .rate_hz=100000, .pwm_hz=25000, .start_us=123456,
        .channel_mask=MOTOR_CAPTURE_MASK, .adc_bits=12
    };
    config.gain[4] = 0.001f;
    config.offset[4] = -2.0f;
    uint8_t bytes[MOTOR_CAPTURE_HEADER_BYTES];
    size_t written;
    assert(MotorCapture_EncodeHeader(&config, bytes, 105, &written) == MOTOR_CAPTURE_NO_SPACE);
    config.gain[0] = NAN;
    assert(MotorCapture_EncodeHeader(&config, bytes, sizeof(bytes), &written) == MOTOR_CAPTURE_INVALID);
    config.gain[0] = 0;
    MotorCaptureSample sample = {.valid_mask=MOTOR_CAPTURE_MASK, .bemf_window_mask=1};
    assert(MotorCapture_EncodeSample(&config, &sample, bytes, 29, &written) == MOTOR_CAPTURE_NO_SPACE);
    sample.counts[9] = 4096;
    assert(MotorCapture_EncodeSample(&config, &sample, bytes, sizeof(bytes), &written) == MOTOR_CAPTURE_INVALID);
    sample.counts[9] = 0;
    sample.valid_mask = 0;
    assert(MotorCapture_EncodeSample(&config, &sample, bytes, sizeof(bytes), &written) == MOTOR_CAPTURE_INVALID);
    sample.valid_mask = MOTOR_CAPTURE_MASK;
    assert(MotorCapture_EncodeHeader(&config, bytes, sizeof(bytes), &written) == MOTOR_CAPTURE_OK);
    assert(written == MOTOR_CAPTURE_HEADER_BYTES && bytes[0] == 'N');
    FILE *file = NULL;
    if (argc == 2)
    {
        file = fopen(argv[1], "wb");
        assert(file && fwrite(bytes, 1, written, file) == written);
    }
    for (uint32_t i = 0; i < 4096; ++i)
    {
        sample.trigger_index = i;
        float phase = 6.28318530718f * (float)i / (float)config.rate_hz;
        /* PWM carrier dominates; 2nd ripple harmonic is stronger than fundamental. */
        sample.counts[4] = (uint16_t)(2000.0f + 120.0f * sinf(1250.0f * phase)
            + 180.0f * sinf(2500.0f * phase) + 550.0f * sinf(25000.0f * phase));
        sample.counts[5] = (uint16_t)(1600.0f + 70.0f * sinf(1800.0f * phase));
        sample.counts[7] = sample.counts[5];
        /* M3 has DC only. M4 has an invalid sample in every 4096-sample window. */
        sample.valid_mask = i == 10 ? MOTOR_CAPTURE_MASK & ~(1U << 7) : MOTOR_CAPTURE_MASK;
        assert(MotorCapture_EncodeSample(&config, &sample, bytes, sizeof(bytes), &written) == MOTOR_CAPTURE_OK);
        assert(written == MOTOR_CAPTURE_MAX_SAMPLE_BYTES);
        if (file) assert(fwrite(bytes, 1, written, file) == written);
    }
    if (file) assert(fclose(file) == 0);
    return 0;
}
