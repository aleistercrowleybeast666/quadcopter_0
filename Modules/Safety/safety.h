#ifndef __SAFETY_H
#define __SAFETY_H

#include "board.h"

typedef enum {
    SAFETY_BOOT, SAFETY_SELF_TEST, SAFETY_DISARMED, SAFETY_ARMED,
    SAFETY_FLYING, SAFETY_MOTOR_TEST, SAFETY_CALIBRATING, SAFETY_FAILSAFE, SAFETY_FAULT
} SafetyState;
typedef enum {
    MODE_DISARMED, MODE_ACRO, MODE_ANGLE, MODE_ALT_HOLD, MODE_POS_HOLD,
    MODE_AUTO, MODE_MOTOR_TEST, MODE_CALIBRATION, MODE_FAILSAFE
} FlightMode;
typedef enum {
    SAFETY_NO_ACTION, SAFETY_ARM, SAFETY_DISARM, SAFETY_CHANGE_MODE,
    SAFETY_TEST_MOTOR, SAFETY_CALIBRATE, SAFETY_ACK_FAULT, SAFETY_ESTOP
} SafetyAction;
typedef enum {
    FAULT_NONE, FAULT_ESTOP, FAULT_CONTROL_TIME, FAULT_IMU, FAULT_LINK,
    FAULT_BATTERY, FAULT_MOTOR, FAULT_OUTPUT, FAULT_CONFIG
} SafetyFault;
typedef enum { SAFETY_OK, SAFETY_REFUSED, SAFETY_TRIPPED } SafetyUpdateResult;

typedef struct {
    uint64_t imu_us, rc_us, battery_us;
    float battery_v, throttle;
    bool imu_valid, estimate_valid, rc_valid, battery_valid, motor_ok;
} SafetyInputs;
typedef struct {
    SafetyAction action;
    FlightMode mode;
    /* Local bench authorization, issued independently of ordinary RC/parameters. */
    bool bench_confirmed;
    uint8_t motor_index;
    float test_duty;
} SafetyRequest;
typedef struct {
    const BoardConfig *board;
    SafetyState state;
    FlightMode mode;
    SafetyFault fault;
    uint64_t last_step_us, test_start_us;
    float test_duty;
    uint8_t test_motor;
} SafetyManager;

void Safety_Init(SafetyManager *manager, const BoardConfig *board);
void Safety_Trip(SafetyManager *manager, SafetyFault fault);
SafetyUpdateResult Safety_Update(SafetyManager *manager, uint64_t now_us,
                                  const SafetyInputs *inputs, SafetyRequest request);
bool Safety_IsDriving(const SafetyManager *manager);

#endif
