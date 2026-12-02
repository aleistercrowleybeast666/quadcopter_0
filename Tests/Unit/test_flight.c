#include "flight_profile.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "%s:%d %s\n", __FILE__, __LINE__, #expr); exit(1); } } while (0)

static void Test_CheckVector(NanoVector3 actual, NanoVector3 expected, float tolerance)
{
    CHECK(fabsf(actual.x - expected.x) < tolerance);
    CHECK(fabsf(actual.y - expected.y) < tolerance);
    CHECK(fabsf(actual.z - expected.z) < tolerance);
}

static void Test_Math(void)
{
    NanoVector3 x = {1, 0, 0}, y = {0, 1, 0}, z = {0, 0, 1};
    NanoMatrix3 cross = Matrix_FromCrossProduct(x);
    Test_CheckVector(Vector_Cross(x, y), z, 1e-6f);
    Test_CheckVector(Matrix_MultiplyVector(&cross, y), z, 1e-6f);
    NanoMatrix3 a = {{{0,2,1}, {3,0,2}, {1,4,-1}}};
    NanoVector3 expected = {-2,1,3}, solution;
    CHECK(Matrix_Solve(&a, Matrix_MultiplyVector(&a, expected), &solution) == NANO_MATH_OK);
    Test_CheckVector(solution, expected, 1e-5f);
    CHECK(Matrix_Solve(&cross, x, &solution) == NANO_MATH_SINGULAR);
    a.m[0][0] = NAN;
    CHECK(Matrix_Solve(&a, x, &solution) == NANO_MATH_INVALID);
    const float half_pi = 1.5707963268f;
    NanoQuaternion q = Quaternion_FromRotationVector(Vector_Scale(z, half_pi));
    Test_CheckVector(Quaternion_Rotate(q, x), y, 1e-6f);
    NanoMatrix3 matrix = Quaternion_ToMatrix(q);
    Test_CheckVector(Matrix_MultiplyVector(&matrix, x), y, 1e-6f);
    NanoVector3 angles = {0.3f, -0.4f, 0.7f};
    q = Quaternion_FromEuler(angles);
    Test_CheckVector(Quaternion_ToEuler(q), angles, 1e-5f);
    Test_CheckVector(Quaternion_Rotate(Quaternion_Conjugate(q), Quaternion_Rotate(q, x)), x, 1e-5f);
    q = (NanoQuaternion){0};
    CHECK(Quaternion_Normalize(&q) == NANO_MATH_INVALID);
}

static void Test_Calibrate(const FlightProfile *p)
{
    ImuCalibration calibration = p->imu;
    CHECK(ImuCalibration_FitSixFaces(&calibration, (NanoVector3){11,8,13},
          (NanoVector3){-9,-8,-11}, 10) == IMU_CAL_OK);
    Test_CheckVector(calibration.accel_bias_m_s2, (NanoVector3){1,0,1}, 1e-5f);
    calibration.sensor_to_body = Quaternion_FromEuler((NanoVector3){0,0,1.570796327f});
    FlightImuSample sample = {.sample_us = 891, .specific_force_m_s2 = {11,0,1}, .valid = true};
    CHECK(ImuCalibration_Apply(&calibration, &sample, &sample) == IMU_CAL_OK);
    Test_CheckVector(sample.specific_force_m_s2, (NanoVector3){0,10,0}, 1e-5f);
    CHECK(sample.valid && sample.sample_us == 891);
    calibration.accel_gain.x = NAN;
    CHECK(ImuCalibration_Apply(&calibration, &sample, &sample) == IMU_CAL_INVALID && !sample.valid);
    CHECK(ImuCalibration_FitSixFaces(&calibration, (NanoVector3){0}, (NanoVector3){0}, 10) == IMU_CAL_INVALID);
}

static void Test_Attitude(const FlightProfile *p)
{
    AttitudeState state;
    Attitude_Reset(&state);
    NanoVector3 angles = {0.35f, -0.25f, 0};
    NanoQuaternion q = Quaternion_FromEuler(angles);
    NanoVector3 up = {0, 0, p->attitude.gravity_m_s2};
    FlightImuSample sample = {.valid = true, .gyro_rad_s = {0.3f, 0, 0},
        .specific_force_m_s2 = Quaternion_Rotate(Quaternion_Conjugate(q), up)};
    for (uint32_t i = 0; i < p->attitude.alignment_samples; ++i) {
        CHECK(Attitude_Update(&state, &p->attitude, &sample) == ATTITUDE_ALIGNING);
        sample.sample_us += 1000;
    }
    CHECK(!state.valid && state.alignment_count == 0);
    sample.gyro_rad_s = (NanoVector3){0.01f, -0.02f, 0.004f};
    for (uint32_t i = 1; i <= p->attitude.alignment_samples; ++i) {
        AttitudeResult expected = i == p->attitude.alignment_samples ? ATTITUDE_OK : ATTITUDE_ALIGNING;
        CHECK(Attitude_Update(&state, &p->attitude, &sample) == expected);
        sample.sample_us += 1000;
    }
    Test_CheckVector(Quaternion_ToEuler(state.q_nb), angles, 1e-4f);
    Test_CheckVector(state.gyro_bias_rad_s, sample.gyro_rad_s, 1e-5f);
    /* Known right-hand turn about body Z, with acceleration correction gated out. */
    sample.specific_force_m_s2 = (NanoVector3){20,20,0};
    sample.gyro_rad_s.z += 1.0f;
    for (int i = 0; i < 1000; ++i) {
        CHECK(Attitude_Update(&state, &p->attitude, &sample) == ATTITUDE_OK);
        sample.sample_us += 1000;
    }
    CHECK(state.accel_weight == 0.0f);
    NanoQuaternion truth = Quaternion_Multiply(q, Quaternion_FromEuler((NanoVector3){0,0,1}));
    Test_CheckVector(Quaternion_ToEuler(state.q_nb), Quaternion_ToEuler(truth), 1e-4f);
    sample.sample_us += p->attitude.max_gap_us;
    CHECK(Attitude_Update(&state, &p->attitude, &sample) == ATTITUDE_TIME_ERROR && !state.valid);
    sample.specific_force_m_s2.x = INFINITY;
    CHECK(Attitude_Update(&state, &p->attitude, &sample) == ATTITUDE_INVALID_SAMPLE && !state.valid);

    /* A known tilt error must decay even when the gyro reports zero motion. */
    state = (AttitudeState){.q_nb = Quaternion_FromEuler((NanoVector3){0.12f,0,0}),
                            .valid = true, .have_time = true};
    sample = (FlightImuSample){.specific_force_m_s2 = up, .valid = true};
    for (int i = 0; i < 2000; ++i) {
        sample.sample_us += 1000;
        CHECK(Attitude_Update(&state, &p->attitude, &sample) == ATTITUDE_OK);
    }
    CHECK(fabsf(Quaternion_ToEuler(state.q_nb).x) < 0.01f);
    CHECK(Attitude_Update(&state, &p->attitude, &sample) == ATTITUDE_TIME_ERROR && !state.valid);
}

static void Test_Mix(const FlightProfile *p)
{
    FlightOutput out;
    float v = p->control.nominal_voltage_v;
    CHECK(FlightControl_Mix(&p->control, 0.25f, (NanoVector3){0}, v, &out) == FLIGHT_CONTROL_OK);
    for (int i = 0; i < 4; ++i) CHECK(fabsf(out.duty[i] - 0.5f) < 1e-5f);
    CHECK(FlightControl_Mix(&p->control, 0.25f, (NanoVector3){0}, 0.8f*v, &out) == FLIGHT_CONTROL_OK);
    CHECK(fabsf(out.duty[0] - 0.625f) < 1e-5f);
    CHECK(FlightControl_Mix(&p->control, 0.4f, (NanoVector3){0.1f,0,0}, v, &out) == FLIGHT_CONTROL_OK);
    CHECK(out.thrust[0] > out.thrust[1] && out.thrust[3] > out.thrust[2]);
    CHECK(FlightControl_Mix(&p->control, 0.4f, (NanoVector3){0,0.1f,0}, v, &out) == FLIGHT_CONTROL_OK);
    CHECK(out.thrust[3] > out.thrust[0] && out.thrust[2] > out.thrust[1]);
    CHECK(FlightControl_Mix(&p->control, 0.99f, (NanoVector3){0,0,0.8f}, v, &out) == FLIGHT_CONTROL_OK);
    CHECK(out.saturated && out.differential_scale < 1.0f && out.thrust[1] > out.thrust[0]);
    for (int i = 0; i < 4; ++i) CHECK(out.duty[i] >= 0.0f && out.duty[i] <= p->control.max_duty);
    FlightControlConfig bad = p->control;
    bad.motor[0].pitch_sign *= -1;
    CHECK(FlightControl_Mix(&bad, 0.4f, (NanoVector3){0}, v, &out) == FLIGHT_CONTROL_BAD_CONFIG);
    CHECK(!out.valid && out.duty[0] == 0);
    CHECK(FlightControl_Mix(&p->control, 0.4f, (NanoVector3){0}, NAN, &out) == FLIGHT_CONTROL_INVALID);
}

static void Test_Control(const FlightProfile *p)
{
    FlightController s = {0};
    AttitudeState a = {.valid = true, .q_nb = {.w = 1.0f}};
    FlightCommand cmd = {.valid = true, .mode = FLIGHT_CONTROL_ACRO, .rate_target_rad_s = {80,0,0},
                         .collective = 0.4f};
    FlightOutput out;
    FlightControlConfig c = p->control;
    c.axis[0].output_limit = 0.05f;
    for (int i = 0; i < 500; ++i) {
        a.sample_us += 1000;
        cmd.sample_us = a.sample_us;
        CHECK(FlightControl_Step(&s, &c, true, a.sample_us, &a, &cmd, 3.8f, &out) == FLIGHT_CONTROL_OK);
    }
    CHECK(fabsf(s.integral[0]) < 1e-7f && fabsf(out.torque.x - 0.05f) < 1e-5f);
    CHECK(FlightControl_Step(&s, &c, true, a.sample_us, &a, &cmd, 3.8f, &out) == FLIGHT_CONTROL_STALE);
    CHECK(!s.running && !out.valid && out.duty[0] == 0);
    a.sample_us = 1100000;
    CHECK(FlightControl_Step(&s, &c, true, a.sample_us, &a, &cmd, 3.8f, &out) == FLIGHT_CONTROL_STALE);
    CHECK(FlightControl_Step(&s, &c, false, 0, NULL, NULL, NAN, &out) == FLIGHT_CONTROL_DISABLED);
    cmd.sample_us = a.sample_us;
    cmd.mode = FLIGHT_CONTROL_ANGLE;
    cmd.attitude_target = (NanoQuaternion){.w = -1.0f};
    CHECK(FlightControl_Step(&s, &c, true, a.sample_us, &a, &cmd, 3.8f, &out) == FLIGHT_CONTROL_OK);
    Test_CheckVector(out.torque, (NanoVector3){0}, 1e-7f);
    a.sample_us += 1000;
    cmd.collective = 0.0f;
    CHECK(FlightControl_Step(&s, &c, true, a.sample_us, &a, &cmd, 3.8f, &out) == FLIGHT_CONTROL_OK);
    CHECK(!s.running && out.duty[2] == 0.0f);
    cmd.collective = NAN;
    CHECK(FlightControl_Step(&s, &c, true, a.sample_us, &a, &cmd, 3.8f, &out) == FLIGHT_CONTROL_INVALID);
}

int main(void)
{
    const FlightProfile *p = FlightProfile_GetSimulation();
    Test_Math();
    Test_Calibrate(p);
    Test_Attitude(p);
    Test_Mix(p);
    Test_Control(p);
    puts("PASS math, IMU calibration, alignment/propagation, X mixer, PID and input gates");
    return 0;
}
