#ifndef __APP_H
#define __APP_H

#include "board.h"
#include "flight_profile.h"
#include "flight_log.h"
#include "parameters.h"
#include "motor_sampling.h"
#include "motor_pwm.h"
#include "icm42688.h"
#include "protocol.h"
#include "safety.h"
#include <stdatomic.h>

typedef struct {
    FlightImuSample imu;
    uint64_t battery_us;
    float battery_v;
    bool battery_valid, motor_ok;
    float total_current_a;
    bool total_current_valid;
    const MotorMeasurements *motors; /* immutable snapshot from the ADC worker */
} FlightCycleInputs;
typedef struct {
    ProtocolLink link;
    ProtocolRc sticks;
    uint64_t sticks_us, sticks_expire_us, action_expire_us;
    SafetyRequest pending;
    FlightMode selected_mode;
} FlightIngress;
typedef struct {
    BoardConfig board_settings;
    const BoardConfig *board;
    const FlightProfile *profile;
    AttitudeState attitude;
    FlightController controller;
    SafetyManager safety;
    FlightIngress ingress;
    FlightLog log;
    FlightControlConfig control;
    const MotorProfile *motors;
    MotorDriveMode drive_mode;
    MotorDrive drive[MOTOR_COUNT];
    MotorPwm *pwm;
    float yaw_target_rad;
    /* Mock actuator group. Normal reads/writes belong to the control task.
     * Other contexts can only inhibit the group, atomically. */
    FlightOutput output;
    atomic_uint inhibit_reason, last_control_us;
    atomic_bool drive_active;
} FlightApp;
typedef enum { APP_OK, APP_DENIED, APP_FAULTED, APP_OTHER_SERVICE } AppResult;

void FlightApp_Init(FlightApp *app, BoardRevision board);
/* Optional SIL timer model, bound once before producer/monitor tasks start. */
AppResult FlightApp_AttachSimulatedPwm(FlightApp *app, MotorPwm *pwm);
/* Single control owner consumes packets already queued by a bound transport.
 * Establish a fresh session in locked state before delivering packets. */
AppResult FlightApp_Bind(FlightApp *app, uint32_t session, uint32_t offset_ms);
AppResult FlightApp_Receive(FlightApp *app, const uint8_t *data, size_t size, uint64_t now_us,
                          ProtocolFrame *service_frame);
void FlightApp_FeedStream(FlightApp *app, ProtocolStream *stream, const uint8_t *bytes, size_t count,
                         uint64_t now_us, ProtocolDispatch service, void *service_context);
FlightImuSample FlightApp_ConvertImu(const IcmSample *sample);
FlightLogMetadata FlightApp_GetVersion(BoardRevision revision);
AppResult FlightApp_ApplyParameters(FlightApp *app, const ParamStore *parameters);
/* Profile is immutable and caller-owned for the life of the experiment. */
AppResult FlightApp_ConfigureDrives(FlightApp *app, const MotorProfile *profile, MotorDriveMode mode);
AppResult FlightApp_Step(FlightApp *app, const FlightCycleInputs *inputs, uint64_t now_us,
                         SafetyRequest local_request);
/* Safe from independent stop/monitor context. Restart is required after a latched inhibit. */
void FlightApp_EmergencyStop(FlightApp *app);
void FlightApp_CheckHeartbeat(FlightApp *app, uint64_t now_us);
void FlightApp_GetDuties(const FlightApp *app, float duties[FLIGHT_MOTOR_COUNT]);

/* G474 task entry points. The unassigned board supplies no synthetic sensor data. */
void App_InitLocked(void);
/* Bind before starting tasks. Callback returns a coherent sample and latest power data,
 * without waiting. The G474-unassigned profile still cannot arm. */
typedef void (*AppReadInputs)(void *context, uint64_t edge_us, FlightCycleInputs *out);
void App_BindInputSource(AppReadInputs read, void *context);
void App_ProcessControl(uint64_t sample_us, uint64_t process_us, const MotorMeasurements *motors);
void App_ProcessHealth(uint64_t now_us);
FlightLogResult App_DrainLog(FlightLogWrite write, void *context);
unsigned App_GetLogDrops(void);

#endif
