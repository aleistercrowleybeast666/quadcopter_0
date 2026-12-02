/* Averaged electrical/mechanical model with a separate synthetic ADC front end. */
#include "motor_sampling.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "motor SIL %d: %s\n", __LINE__, #expr); exit(1); } } while (0)

enum { TAPS_PER_BLOCK = 100 };

typedef struct {
    float omega, current, electrical_phase;
} SilMotor;

static const float ke = 0.001f, resistance = 1.2f, kt = 0.001f;
static const float inertia = 2.0e-7f, drag = 5.0e-7f;

static void Plant_Advance(SilMotor *motor, float duty, float battery)
{
    const float dt_s = 0.00001f;
    /* Positive-only averaged winding current. Inductance is omitted in this fixture. */
    motor->current = fmaxf(0.0f, (battery*duty - ke*motor->omega)/resistance);
    float torque = kt*motor->current - drag*motor->omega;
    motor->omega = fmaxf(0.0f, motor->omega + dt_s*torque/inertia);
    motor->electrical_phase += dt_s*5.0f*motor->omega; /* Independently generated 5 pulses/rev. */
    if (motor->electrical_phase >= 6.283185307f) motor->electrical_phase -= 6.283185307f;
}

static uint16_t Adc_Quantize(float value, float gain, float bias_count)
{
    return (uint16_t)fminf(4094.0f, fmaxf(1.0f, roundf(value/gain + bias_count)));
}

static void Plant_Capture(SilMotor plant[MOTOR_COUNT], const MotorProfile *p, const MotorDrive drive[MOTOR_COUNT],
    uint32_t index, float battery, bool speed_loss, MotorCaptureSample *sample)
{
    *sample = (MotorCaptureSample){.trigger_index = index, .valid_mask = MOTOR_CAPTURE_MASK};
    unsigned tap = index % 4;
    float total = 0;
    sample->counts[8] = Adc_Quantize(battery, p->battery_v_per_count, 0);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        const MotorChannelProfile *c = &p->channel[i];
        Plant_Advance(&plant[i], drive[i].duty, battery);
        total += plant[i].current;
        /* Model the measured periodic current shape; cycle mean carries shaft ripple.
         * Tap 3 samples after freewheel decay when confirmed by the window bit. */
        float ripple = 0.055f*sinf(plant[i].electrical_phase);
        float current = tap == 3 ? 0.008f : fmaxf(0.0f, (4.0f*(plant[i].current + ripple) - 0.008f)/3.0f);
        float gain = p->adc_ref_v / ((float)p->adc_max_count*c->shunt_ohm*c->amplifier_gain);
        sample->counts[4+i] = Adc_Quantize(current, gain, c->current_offset_count);
        sample->counts[i] = Adc_Quantize(battery - ke*plant[i].omega, c->switch_v_per_count, 0);
        if (tap == 3 && drive[i].duty <= 0.675f)
            sample->bemf_window_mask |= (uint8_t)(1u << i);
        if (speed_loss) sample->valid_mask &= (uint16_t)~((1u << i) | (1u << (4+i)));
    }
    sample->counts[9] = Adc_Quantize(total, p->total_a_per_count, 0);
}

typedef struct {
    float low_error, high_error, estimate_error, current_error, max_duty_span;
    unsigned dual_blocks, fallback_blocks;
} SilMetrics;

static SilMetrics Test_RunFeedback(bool raw_feedforward)
{
    MotorProfile profile;
    MotorProfile_Load(&profile, BOARD_SIL);
    MotorSampler sampler;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        profile.channel[i].ripple.pulses_per_revolution = 5;
        profile.channel[i].ripple.cycles_per_point = 1;
        profile.channel[i].ripple.max_hz = 2000.0f;
        profile.channel[i].current_offset_count = 50;
        profile.channel[i].ripple.lowpass_cutoff_hz = 2000.0f;
        profile.channel[i].drive.resistance_ohm = resistance;
        if (raw_feedforward) {
            profile.channel[i].drive.current_ff_tau_s = 0.0f;
            profile.channel[i].drive.current_ff_weight = 1.0f;
        }
        profile.channel[i].estimate.inertia_kg_m2 = inertia;
        profile.channel[i].estimate.drag_nm_s_rad = drag;
    }
    CHECK(MotorSampler_Init(&sampler, &profile) == MOTOR_OK);
    SilMotor plant[MOTOR_COUNT] = {0};
    MotorDrive drive[MOTOR_COUNT] = {0};
    MotorCaptureSample frames[TAPS_PER_BLOCK];
    float settled_low = 0, settled_high = 0, settled_current = 0, estimate_error = 0;
    unsigned fallback_blocks = 0, dual_blocks = 0;
    float min_duty[MOTOR_COUNT] = {1.0f,1.0f,1.0f,1.0f}, max_duty[MOTOR_COUNT] = {0};
    for (unsigned ms = 0; ms < 8900; ++ms) {
        float battery = ms < 2700 ? 3.8f : 3.55f;
        bool loss = ms >= 5000 && ms < 5550;
        MotorDmaBlock block = {.frames = frames, .count = TAPS_PER_BLOCK, .first_us = (uint64_t)ms*1000,
                               .first_pwm_cycle = ms*25};
        for (unsigned m = 0; m < MOTOR_COUNT; ++m) block.duty[m] = drive[m].duty;
        for (unsigned i = 0; i < TAPS_PER_BLOCK; ++i)
            Plant_Capture(plant, &profile, drive, ms*TAPS_PER_BLOCK + i, battery, loss, &frames[i]);
        MotorMeasurements measured;
        CHECK(MotorSampler_ProcessBlock(&sampler, &block, &measured) == MOTOR_OK);
        for (unsigned m = 0; m < MOTOR_COUNT; ++m) {
            float target = (ms < 2000 ? 900.0f : 1340.0f) + 22.0f*(float)m;
            float previous = drive[m].duty;
            MotorDriveInput input = {.now_us = measured.publish_us, .current_us = measured.current_us[m],
                .mean_current_a = measured.mean_current_a[m], .current_valid = measured.current_valid[m],
                .mode = ms < 6100 ? MOTOR_SPEED_PI : MOTOR_CURRENT_PI, .speed = measured.speed[m],
                .baseline_duty = 0.32f, .target_rad_s = target, .target_a = 0.49f + 0.01f*(float)m,
                .battery_v = battery, .enabled = true};
            CHECK(Motor_UpdateDrive(&drive[m], &profile.channel[m].drive, &input) == MOTOR_OK);
            if (ms > 0) CHECK(fabsf(drive[m].duty-previous) <= 0.00401f);
            if (ms >= 5200 && ms < 5500) {
                CHECK(!measured.current_valid[m] && !measured.speed[m].valid);
                CHECK(drive[m].fallback && drive[m].active == MOTOR_DIRECT_PWM);
                CHECK(fabsf(drive[m].duty-input.baseline_duty) < 1e-6f);
                ++fallback_blocks;
            }
            if (ms >= 1600 && ms < 2000) settled_low = fmaxf(settled_low, fabsf(plant[m].omega-target));
            if (ms >= 4500 && ms < 5000) {
                CHECK(drive[m].active == MOTOR_SPEED_PI && measured.speed[m].valid);
                settled_high = fmaxf(settled_high, fabsf(plant[m].omega-target));
                estimate_error = fmaxf(estimate_error, fabsf(plant[m].omega-measured.speed[m].omega_rad_s));
                min_duty[m] = fminf(min_duty[m], drive[m].duty);
                max_duty[m] = fmaxf(max_duty[m], drive[m].duty);
                if (measured.speed[m].source == SPEED_FUSION) ++dual_blocks;
            }
            if (ms >= 8500) {
                CHECK(drive[m].active == MOTOR_CURRENT_PI && measured.current_valid[m]);
                settled_current = fmaxf(settled_current, fabsf(plant[m].current-input.target_a));
            }
        }
    }
    float max_span = 0.0f;
    for (unsigned m = 0; m < MOTOR_COUNT; ++m) max_span = fmaxf(max_span, max_duty[m] - min_duty[m]);
    printf("motor SIL %s current FF: peak settled speed errors %.2f/%.2f rad/s, estimate %.2f rad/s,"
           " current %.3f A, max duty span %.4f; fused %u/2000, fallback %u/1200 blocks\n",
           raw_feedforward ? "raw" : "filtered", (double)settled_low, (double)settled_high,
           (double)estimate_error, (double)settled_current, (double)max_span, dual_blocks, fallback_blocks);
    return (SilMetrics){settled_low,settled_high,estimate_error,settled_current,max_span,dual_blocks,fallback_blocks};
}

int main(void)
{
    SilMetrics filtered = Test_RunFeedback(false);
    SilMetrics raw = Test_RunFeedback(true);
    CHECK(filtered.low_error < 60 && filtered.high_error < 20 && filtered.current_error < 0.05f);
    CHECK(filtered.estimate_error < 15 && filtered.dual_blocks > 1200);
    CHECK(filtered.fallback_blocks == 1200 && raw.fallback_blocks == 1200);
    CHECK(filtered.max_duty_span < 0.5f*raw.max_duty_span);
    return 0;
}
