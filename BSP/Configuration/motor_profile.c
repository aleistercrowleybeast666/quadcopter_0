#include "motor_profile.h"
#include "ripple_profile.h"

void MotorProfile_Load(MotorProfile *p, BoardRevision board)
{
    if (!p) return;
    *p = (MotorProfile){.current_rate_hz=100000, .publish_hz=1000, .pwm_hz=25000};
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        MotorChannelProfile *m = &p->channel[i];
        m->shunt_ohm = 0.020f;
        m->amplifier_gain = 50.0f;
        m->current_trim = 1.0f;
        m->speed_mode = MOTOR_FUSION;
        m->ripple = *RippleProfile_GetSimulation();
        /* Only simulated motors have known constants or valid ADC calibration. */
        if (board == BOARD_SIL) {
            m->switch_v_per_count = 0.00125f;
            m->estimate = (MotorEstimateConfig){.ke_v_s_rad=0.001f, .resistance_ohm=1.0f,
                .kt_nm_a=0.001f, .inertia_kg_m2=0.000001f, .drag_nm_s_rad=0.0000001f,
                .max_rad_s=4000, .blank_us=3, .aperture_us=1, .edge_guard_us=1,
                .recirculation_max_a=0.04f, .voltage_tolerance_v=0.02f, .bemf_tau_s=0.002f,
                .agree_abs_rad_s=60, .agree_fraction=0.12f, .min_confidence=0.2f,
                .max_age_us=7000, .model_horizon_us=20000};
            m->drive = (MotorDriveConfig){.max_duty=0.95f, .max_rad_s=3800, .max_current_a=1.2f,
                .kp_speed=0.0002f, .ki_speed=0.0003f, .kp_current=0.2f, .ki_current=1,
                .ke_v_s_rad=0.001f, .resistance_ohm=1.0f, .target_accel_rad_s2=30000,
                .current_ff_weight=0.85f, .current_ff_tau_s=0.015f,
                .duty_slew_per_s=4, .stall_duty=0.3f, .stall_rad_s=50, .stall_current_a=0.8f,
                .load_current_a=1.1f, .min_speed_confidence=0.2f, .diag_hold_us=50000,
                .max_step_us=6000, .feedback_age_us=7000};
        }
    }
    if (board == BOARD_SIL) {
        p->adc_max_count=4095;
        p->adc_ref_v=3.3f;
        p->battery_v_per_count=0.00125f;
        p->total_a_per_count=0.002f;
    }
}
