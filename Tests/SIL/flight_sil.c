/* Three-axis rotational rig. Constants describe this synthetic plant only. */
#include "flight_profile.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define REQUIRE(expr) do { if (!(expr)) { fprintf(stderr, "SIL %d: %s\n", __LINE__, #expr); exit(1); } } while (0)

typedef struct {
    NanoQuaternion q_nb;
    NanoVector3 rate;
    float motor_speed[4]; /* Per-unit angular speed. */
} SilPlant;

static const float sil_dt_s = 0.001f;

static void Plant_Step(SilPlant *s, const float duty[4], float voltage_ratio)
{
    float thrust[4];
    for (size_t i = 0; i < 4; ++i) {
        const float tau_s = 0.018f;
        s->motor_speed[i] += sil_dt_s*(duty[i]*voltage_ratio - s->motor_speed[i])/tau_s;
        thrust[i] = 0.20f * s->motor_speed[i]*s->motor_speed[i]; /* N */
    }
    /* Body torques r cross F and alternating reaction drag. Motor order FL, FR, RR, RL. */
    const float xy_m = 0.028f;
    const float drag_arm_m = 0.006f;
    NanoVector3 moment = {
        xy_m*(thrust[0] - thrust[1] - thrust[2] + thrust[3]),
        xy_m*(-thrust[0] - thrust[1] + thrust[2] + thrust[3]),
        drag_arm_m*(-thrust[0] + thrust[1] - thrust[2] + thrust[3])
    };
    const NanoVector3 inertia = {0.000044f, 0.000052f, 0.000079f};
    NanoVector3 momentum = {inertia.x*s->rate.x, inertia.y*s->rate.y, inertia.z*s->rate.z};
    NanoVector3 torque = Vector_Subtract(moment, Vector_Cross(s->rate, momentum));
    NanoVector3 acceleration = {torque.x/inertia.x, torque.y/inertia.y, torque.z/inertia.z};
    s->rate = Vector_Add(s->rate, Vector_Scale(acceleration, sil_dt_s));
    NanoQuaternion dq = Quaternion_Multiply(s->q_nb, (NanoQuaternion){0,s->rate.x,s->rate.y,s->rate.z});
    s->q_nb.w += 0.5f*sil_dt_s*dq.w;
    s->q_nb.x += 0.5f*sil_dt_s*dq.x;
    s->q_nb.y += 0.5f*sil_dt_s*dq.y;
    s->q_nb.z += 0.5f*sil_dt_s*dq.z;
    REQUIRE(Quaternion_Normalize(&s->q_nb) == NANO_MATH_OK);
}

static uint32_t noise_state = 12817;

static float Plant_SampleNoise(void)
{
    noise_state = 1664525u * noise_state + 1013904223u;
    return (float)(noise_state >> 8) * (2.0f/16777216.0f) - 1.0f;
}

static FlightImuSample Plant_ReadImu(const SilPlant *p, uint64_t now_us, float gravity)
{
    NanoVector3 up = Quaternion_Rotate(Quaternion_Conjugate(p->q_nb), (NanoVector3){0,0,gravity});
    NanoVector3 gyro_noise = {0.002f*Plant_SampleNoise(), 0.002f*Plant_SampleNoise(), 0.002f*Plant_SampleNoise()};
    NanoVector3 accel_noise = {0.035f*Plant_SampleNoise(), 0.035f*Plant_SampleNoise(), 0.035f*Plant_SampleNoise()};
    return (FlightImuSample){.sample_us = now_us, .valid = true,
        .gyro_rad_s = Vector_Add(Vector_Add(p->rate, (NanoVector3){0.011f,-0.008f,0.013f}), gyro_noise),
        .specific_force_m_s2 = Vector_Add(up, accel_noise)};
}

static float Plant_GetAngleError(NanoQuaternion actual, NanoQuaternion target)
{
    NanoQuaternion e = Quaternion_Multiply(Quaternion_Conjugate(actual), target);
    return 2.0f*atan2f(Vector_Norm((NanoVector3){e.x,e.y,e.z}), fabsf(e.w));
}

int main(void)
{
    const FlightProfile *profile = FlightProfile_GetSimulation();
    const NanoVector3 target_rate = {0.55f, -0.40f, 0.35f};
    const NanoQuaternion target_q = Quaternion_FromEuler((NanoVector3){-0.12f,0.09f,-0.24f});
    SilPlant plant = {.q_nb = {.w = 1.0f}};
    AttitudeState estimator;
    Attitude_Reset(&estimator);
    FlightController controller = {0};
    FlightCommand cmd = {.valid = true, .collective = 0.4f, .mode = FLIGHT_CONTROL_ACRO,
                         .rate_target_rad_s = target_rate, .attitude_target = target_q};
    FlightOutput out = {0};
    float max_rate_error = 0.0f, max_angle_error = 0.0f, max_est_error = 0.0f;
    for (unsigned step = 0; step < 6500; ++step) {
        uint64_t now = (uint64_t)step*1000u;
        FlightImuSample imu = Plant_ReadImu(&plant, now, profile->attitude.gravity_m_s2);
        AttitudeResult ar = Attitude_Update(&estimator, &profile->attitude, &imu);
        REQUIRE(ar == ATTITUDE_ALIGNING || ar == ATTITUDE_OK);
        if (step % 10 == 0) cmd.sample_us = now; /* 100 Hz receiver, 1 kHz inner loop. */
        if (step == 2200) cmd.mode = FLIGHT_CONTROL_ANGLE;
        float battery_v = step < 3000 ? 3.8f : 3.35f;
        bool enable = step >= 300 && step < 6400;
        FlightControlResult cr = FlightControl_Step(&controller, &profile->control,
            enable, now, &estimator, &cmd, battery_v, &out);
        REQUIRE(cr == (enable ? FLIGHT_CONTROL_OK : FLIGHT_CONTROL_DISABLED));
        for (int i = 0; i < 4; ++i) {
            REQUIRE(isfinite(out.duty[i]) && out.duty[i] >= 0 && out.duty[i] <= profile->control.max_duty);
            if (!enable) REQUIRE(out.duty[i] == 0.0f);
        }
        Plant_Step(&plant, out.duty, battery_v / profile->control.nominal_voltage_v);
        if (step >= 1600 && step < 2200)
            max_rate_error = fmaxf(max_rate_error, Vector_Norm(Vector_Subtract(plant.rate, target_rate)));
        if (step >= 5900 && step < 6400)
            max_angle_error = fmaxf(max_angle_error, Plant_GetAngleError(plant.q_nb, target_q));
        if (estimator.valid)
            max_est_error = fmaxf(max_est_error, Plant_GetAngleError(estimator.q_nb, plant.q_nb));
    }
    printf("SIL peak settled rate error %.5f rad/s, angle error %.5f rad, peak estimate error %.5f rad\n",
           (double)max_rate_error, (double)max_angle_error, (double)max_est_error);
    REQUIRE(max_rate_error < 0.08f && max_angle_error < 0.025f && max_est_error < 0.015f);
    return 0;
}
