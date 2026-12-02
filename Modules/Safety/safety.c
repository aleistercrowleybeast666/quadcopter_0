#include "safety.h"
#include <math.h>

static bool Safety_IsFresh(uint64_t now, uint64_t stamp, uint32_t limit)
{
    return now >= stamp && now - stamp <= limit;
}

static bool Safety_IsFlightMode(FlightMode mode)
{
    return mode == MODE_ACRO || mode == MODE_ANGLE;
}

static void Safety_Lock(SafetyManager *manager)
{
    manager->state = SAFETY_DISARMED;
    manager->mode = MODE_DISARMED;
    manager->test_duty = 0.0f;
}

void Safety_Init(SafetyManager *manager, const BoardConfig *board)
{
    if (!manager) return;
    *manager = (SafetyManager){ .board = board, .state = SAFETY_BOOT };
    if (!board) Safety_Trip(manager, FAULT_CONFIG);
}

void Safety_Trip(SafetyManager *manager, SafetyFault fault)
{
    if (!manager || fault == FAULT_NONE) return;
    if (manager->fault == FAULT_NONE) manager->fault = fault;
    manager->state = (manager->fault == FAULT_LINK || manager->fault == FAULT_BATTERY)
        ? SAFETY_FAILSAFE : SAFETY_FAULT;
    manager->mode = MODE_FAILSAFE;
    manager->test_duty = 0.0f;
}

bool Safety_IsDriving(const SafetyManager *manager)
{
    return manager && (manager->state == SAFETY_ARMED || manager->state == SAFETY_FLYING
                       || manager->state == SAFETY_MOTOR_TEST);
}

static SafetyFault Safety_CheckInputs(const BoardSafetyLimits *limits, uint64_t now,
                                      const SafetyInputs *inputs)
{
    if (!inputs->imu_valid || !inputs->estimate_valid ||
        !Safety_IsFresh(now, inputs->imu_us, limits->imu_timeout_us)) return FAULT_IMU;
    if (!inputs->rc_valid || !isfinite(inputs->throttle) || inputs->throttle < 0.0f ||
        inputs->throttle > 1.0f || !Safety_IsFresh(now, inputs->rc_us, limits->link_timeout_us))
        return FAULT_LINK;
    if (!inputs->battery_valid || !isfinite(inputs->battery_v) ||
        inputs->battery_v <= limits->critical_v ||
        !Safety_IsFresh(now, inputs->battery_us, limits->battery_timeout_us)) return FAULT_BATTERY;
    return inputs->motor_ok ? FAULT_NONE : FAULT_MOTOR;
}

SafetyUpdateResult Safety_Update(SafetyManager *manager, uint64_t now_us,
                                  const SafetyInputs *inputs, SafetyRequest request)
{
    if (!manager) return SAFETY_REFUSED;
    if (request.action == SAFETY_ESTOP) {
        Safety_Trip(manager, FAULT_ESTOP);
        return SAFETY_TRIPPED;
    }
    if (!manager->board || !inputs) {
        Safety_Trip(manager, FAULT_CONFIG);
        return SAFETY_TRIPPED;
    }
    const BoardSafetyLimits *limits = &manager->board->limits;
    SafetyFault fault = Safety_CheckInputs(limits, now_us, inputs);
    bool on_time = Safety_IsFresh(now_us, manager->last_step_us, limits->control_timeout_us);
    manager->last_step_us = now_us;
    if (manager->fault != FAULT_NONE) {
        if (request.action != SAFETY_ACK_FAULT || fault != FAULT_NONE ||
            inputs->throttle > limits->arm_throttle_max || manager->fault == FAULT_CONFIG)
            return SAFETY_TRIPPED;
        manager->fault = FAULT_NONE;
        Safety_Lock(manager);
        return SAFETY_OK;
    }
    if (manager->state == SAFETY_BOOT) {
        manager->state = SAFETY_SELF_TEST;
        return SAFETY_OK;
    }
    if (manager->state == SAFETY_SELF_TEST) {
        if (fault == FAULT_NONE) Safety_Lock(manager);
        return SAFETY_OK;
    }
    if (request.action == SAFETY_DISARM) {
        Safety_Lock(manager);
        return SAFETY_OK;
    }
    if (Safety_IsDriving(manager) && (!on_time || fault != FAULT_NONE)) {
        Safety_Trip(manager, !on_time ? FAULT_CONTROL_TIME : fault);
        return SAFETY_TRIPPED;
    }
    if (manager->state == SAFETY_MOTOR_TEST && (now_us < manager->test_start_us ||
        now_us - manager->test_start_us >= limits->test_duration_us ||
        inputs->throttle > limits->arm_throttle_max)) {
        Safety_Lock(manager);
        return SAFETY_OK;
    }
    if (manager->state == SAFETY_ARMED && inputs->throttle > limits->arm_throttle_max)
        manager->state = SAFETY_FLYING;
    if (request.action == SAFETY_NO_ACTION) return SAFETY_OK;
    if (request.action == SAFETY_CHANGE_MODE && Safety_IsFlightMode(manager->mode) &&
        Safety_IsFlightMode(request.mode)) {
        manager->mode = request.mode;
        return SAFETY_OK;
    }
    if (manager->state != SAFETY_DISARMED) return SAFETY_REFUSED;
    if (request.action == SAFETY_CALIBRATE) {
        manager->state = SAFETY_CALIBRATING;
        manager->mode = MODE_CALIBRATION;
        return SAFETY_OK;
    }
    if (manager->board->revision != BOARD_SIL || fault != FAULT_NONE ||
        !on_time || inputs->battery_v < limits->arm_min_v || inputs->throttle > limits->arm_throttle_max)
        return SAFETY_REFUSED;
    if (request.action == SAFETY_ARM && Safety_IsFlightMode(request.mode)) {
        manager->state = SAFETY_ARMED;
        manager->mode = request.mode;
        return SAFETY_OK;
    }
    if (request.action == SAFETY_TEST_MOTOR && request.bench_confirmed &&
        request.motor_index < 4 && isfinite(request.test_duty) &&
        request.test_duty > 0.0f && request.test_duty <= limits->test_duty_max) {
        manager->state = SAFETY_MOTOR_TEST;
        manager->mode = MODE_MOTOR_TEST;
        manager->test_motor = request.motor_index;
        manager->test_duty = request.test_duty;
        manager->test_start_us = now_us;
        return SAFETY_OK;
    }
    return SAFETY_REFUSED;
}
