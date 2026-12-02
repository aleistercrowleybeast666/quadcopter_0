#include "board.h"
#include <stddef.h>

/* Software experiment profiles. The unassigned board cannot enable actuators. */
#define BOARD_INITIAL_RATES { .imu=2000, .filter=2000, .propagation=1000, .rate=1000, \
    .angle=250, .eskf=100, .motor_speed=250, .pwm=25000, .power=1000, .rc=100, \
    .telemetry=25, .barometer=25, .magnetometer=50, .height=50, .position=50, \
    .log=100, .osd=10, .health=100 }
#define BOARD_TEST_LIMITS { .control_timeout_us=3500, .imu_timeout_us=3000, \
    .link_timeout_us=100000, .battery_timeout_us=100000, .test_duration_us=1000000, \
    .arm_throttle_max=0.03f, .test_duty_max=0.12f, .critical_v=3.0f, .arm_min_v=3.4f, \
    .max_tilt_rad=0.5f }

static const BoardConfig unassigned = {
    .revision=BOARD_UNASSIGNED, .name="G474-unassigned", .hz=BOARD_INITIAL_RATES,
    .limits=BOARD_TEST_LIMITS, .imu_axis={1,2,3}
};
static const BoardConfig sil = {
    .revision=BOARD_SIL, .name="SIL-v1", .hz=BOARD_INITIAL_RATES,
    .limits=BOARD_TEST_LIMITS, .imu_axis={1,2,3}
};

const BoardConfig *Board_GetConfig(BoardRevision revision)
{
    switch (revision) {
    case BOARD_UNASSIGNED: return &unassigned;
    case BOARD_SIL: return &sil;
    default: return NULL;
    }
}

bool Board_IsRotationValid(const int8_t axes[3])
{
    if (!axes) return false;
    int a[3], sign = 1;
    for (unsigned i = 0; i < 3; ++i) {
        if (axes[i] == 0 || axes[i] < -3 || axes[i] > 3) return false;
        a[i] = axes[i];
        if (a[i] < 0) { sign = -sign; a[i] = -a[i]; }
        for (unsigned j = 0; j < i; ++j) {
            if (a[j] == a[i]) return false;
            if (a[j] > a[i]) sign = -sign;
        }
    }
    return sign == 1;
}
