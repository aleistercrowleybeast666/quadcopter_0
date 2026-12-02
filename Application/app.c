#include "app.h"
#include <math.h>
#include <string.h>

static FlightApp target_app;
static AppReadInputs target_read;
static void *target_read_context;

FlightLogMetadata FlightApp_GetVersion(BoardRevision revision)
{
    return (FlightLogMetadata){NANO_FW_MAJOR,NANO_FW_MINOR,NANO_FW_PATCH,(uint16_t)revision,PARAM_FORMAT_VERSION};
}

FlightImuSample FlightApp_ConvertImu(const IcmSample *s)
{
    if (!s || !s->valid || !s->has_host_sample_time || s->received_us < s->sample_us)
        return (FlightImuSample){0};
    return (FlightImuSample){.sample_us=s->sample_us, .valid=true,
        .gyro_rad_s={s->gyro_rad_s[0],s->gyro_rad_s[1],s->gyro_rad_s[2]},
        .specific_force_m_s2={s->accel_m_s2[0],s->accel_m_s2[1],s->accel_m_s2[2]}};
}

AppResult FlightApp_AttachSimulatedPwm(FlightApp *app, MotorPwm *pwm)
{
    if (!app || !app->board || app->board->revision != BOARD_SIL || app->safety.state != SAFETY_BOOT ||
        app->pwm || !pwm || !pwm->configured || pwm->armed || atomic_load(&pwm->tripped)) return APP_DENIED;
    app->pwm = pwm;
    return APP_OK;
}

void FlightApp_Init(FlightApp *app, BoardRevision board)
{
    if (!app) return;
    *app = (FlightApp){0};
    atomic_init(&app->inhibit_reason, FAULT_NONE);
    atomic_init(&app->last_control_us, 0U);
    atomic_init(&app->drive_active, false);
    const BoardConfig *config = Board_GetConfig(board);
    if (config) {
        app->board_settings = *config;
        app->board = &app->board_settings;
    }
    app->profile = FlightProfile_GetSimulation();
    app->control = app->profile->control;
    app->ingress.selected_mode = MODE_ACRO;
    Safety_Init(&app->safety, app->board);
    Attitude_Reset(&app->attitude);
    if (config) (void)FlightLog_Init(&app->log, FlightApp_GetVersion(board),
                                     config->hz.log, FLIGHT_LOG_MASK_ALL);
}

AppResult FlightApp_ApplyParameters(FlightApp *app, const ParamStore *parameters)
{
    if (!app || !parameters || !app->board || !parameters->loaded || app->safety.state != SAFETY_DISARMED)
        return APP_DENIED;
    const ParamValues *p = &parameters->values;
    const ParamSpec *timeout = Param_GetSpec(PARAM_RC_TIMEOUT_MS);
    if (p->rc_timeout_ms < timeout->minimum || p->rc_timeout_ms > timeout->maximum ||
        FlightLog_Configure(&app->log, p->log_rate_hz, p->log_mask) != FLIGHT_LOG_OK) return APP_DENIED;
    app->board_settings.limits.link_timeout_us = p->rc_timeout_ms * 1000U;
    app->control.max_command_age_us = app->board_settings.limits.link_timeout_us;
    return APP_OK;
}

AppResult FlightApp_ConfigureDrives(FlightApp *app, const MotorProfile *profile, MotorDriveMode mode)
{
    if (!app || !app->board || app->board->revision != BOARD_SIL ||
        app->safety.state != SAFETY_DISARMED || (unsigned)mode > MOTOR_CURRENT_PI ||
        (!profile && mode != MOTOR_DIRECT_PWM)) return APP_DENIED;
    app->motors = profile;
    app->drive_mode = mode;
    memset(app->drive, 0, sizeof(app->drive));
    return APP_OK;
}

AppResult FlightApp_Bind(FlightApp *app, uint32_t session, uint32_t offset_ms)
{
    if (!app || !session || Safety_IsDriving(&app->safety) || app->safety.fault != FAULT_NONE)
        return APP_DENIED;
    app->ingress = (FlightIngress){.selected_mode=MODE_ACRO};
    Protocol_Open(&app->ingress.link, session, offset_ms);
    return APP_OK;
}

static void FlightApp_Inhibit(FlightApp *app, SafetyFault reason)
{
    unsigned expected = FAULT_NONE;
    atomic_compare_exchange_strong(&app->inhibit_reason, &expected, (unsigned)reason);
    if (app->pwm) MotorPwm_Trip(app->pwm);
}

void FlightApp_EmergencyStop(FlightApp *app)
{
    if (app) FlightApp_Inhibit(app, FAULT_ESTOP);
}

void FlightApp_CheckHeartbeat(FlightApp *app, uint64_t now_us)
{
    if (!app || !app->board || !atomic_load(&app->drive_active)) return;
    unsigned last = atomic_load(&app->last_control_us);
    uint32_t age = (uint32_t)now_us - last;
    /* A higher priority control task can post a newer timestamp after now_us was read. */
    if (age < 0x80000000U && age > app->board->limits.control_timeout_us)
        FlightApp_Inhibit(app, FAULT_CONTROL_TIME);
}

void FlightApp_GetDuties(const FlightApp *app, float duties[FLIGHT_MOTOR_COUNT])
{
    if (!duties) return;
    if (app && atomic_load(&app->drive_active) && !atomic_load(&app->inhibit_reason))
        memcpy(duties, app->output.duty, sizeof(app->output.duty));
    else
        memset(duties, 0, FLIGHT_MOTOR_COUNT * sizeof(*duties));
}

static AppResult FlightApp_Dispatch(FlightApp *app, const ProtocolFrame *packet, uint64_t now_us,
                                  ProtocolFrame *service_frame)
{
    FlightIngress *in = &app->ingress;
    const ProtocolFrame frame = *packet;
    uint32_t now_ms = (uint32_t)(now_us / 1000U);
    uint32_t age_ms = now_ms - (frame.sent_ms + in->link.peer_to_local_ms);
    uint64_t now_aligned = now_us - now_us % 1000U;
    if ((uint64_t)age_ms * 1000U > now_aligned) return APP_DENIED;
    uint64_t sent_us = now_aligned - age_ms * 1000U;
    uint64_t expires = sent_us + (uint64_t)frame.ttl_ms * 1000U;
    if (frame.type == PROTOCOL_ESTOP) {
        FlightApp_EmergencyStop(app);
        in->pending = (SafetyRequest){0};
        return APP_OK;
    }
    if (frame.type == PROTOCOL_RC) {
        if (Protocol_GetRc(&frame, &in->sticks) != PROTOCOL_OK) return APP_DENIED;
        in->sticks_us = sent_us;
        in->sticks_expire_us = expires;
        return APP_OK;
    }
    SafetyRequest request = {0};
    switch (frame.type) {
    case PROTOCOL_MODE:
        if (frame.payload[0] != MODE_ACRO && frame.payload[0] != MODE_ANGLE) return APP_DENIED;
        if (app->safety.state == SAFETY_DISARMED && in->pending.action == SAFETY_NO_ACTION) {
            in->selected_mode = (FlightMode)frame.payload[0];
            return APP_OK;
        }
        request.action = SAFETY_CHANGE_MODE;
        request.mode = (FlightMode)frame.payload[0];
        break;
    case PROTOCOL_ARM: request = (SafetyRequest){.action=SAFETY_ARM, .mode=in->selected_mode}; break;
    case PROTOCOL_DISARM:
        /* Invalidate pending motion immediately, even when the next IMU cycle is late. */
        atomic_store(&app->drive_active, false);
        if (app->pwm) MotorPwm_Disarm(app->pwm);
        request.action = SAFETY_DISARM;
        break;
    case PROTOCOL_CALIBRATE:
        if (frame.payload[0] != 0) return APP_DENIED;
        request.action = SAFETY_CALIBRATE;
        break;
    default:
        if (service_frame) *service_frame = frame;
        return APP_OTHER_SERVICE;
    }
    if (in->pending.action != SAFETY_NO_ACTION && request.action != SAFETY_DISARM)
        return APP_DENIED;
    in->pending = request;
    in->action_expire_us = expires;
    return APP_OK;
}

AppResult FlightApp_Receive(FlightApp *app, const uint8_t *data, size_t size, uint64_t now_us,
                          ProtocolFrame *service_frame)
{
    if (service_frame) *service_frame = (ProtocolFrame){0};
    ProtocolFrame frame;
    if (!app || Protocol_Receive(&app->ingress.link, data, size, (uint32_t)(now_us/1000),
                                 &frame) != PROTOCOL_OK) return APP_DENIED;
    return FlightApp_Dispatch(app, &frame, now_us, service_frame);
}

typedef struct {
    FlightApp *app;
    uint64_t now_us;
    ProtocolDispatch service;
    void *context;
} AppStreamContext;

static void FlightApp_DispatchStream(void *context, const ProtocolFrame *frame)
{
    AppStreamContext *c = context;
    if (FlightApp_Dispatch(c->app, frame, c->now_us, NULL) == APP_OTHER_SERVICE && c->service)
        c->service(c->context, frame);
}

void FlightApp_FeedStream(FlightApp *app, ProtocolStream *stream, const uint8_t *bytes, size_t count,
                         uint64_t now_us, ProtocolDispatch service, void *service_context)
{
    if (!app) return;
    AppStreamContext context = {app, now_us, service, service_context};
    Protocol_FeedStream(stream, &app->ingress.link, bytes, count, (uint32_t)(now_us/1000),
                        FlightApp_DispatchStream, &context);
}

static bool FlightApp_UpdateDrives(FlightApp *app, const FlightCycleInputs *inputs, uint64_t now,
                                  bool driving, FlightMode mode)
{
    if (!app->motors) return true;
    for (unsigned m = 0; m < MOTOR_COUNT; ++m) {
        const MotorDriveConfig *c = &app->motors->channel[m].drive;
        MotorDriveMode requested = app->drive_mode;
        if (requested == MOTOR_CURRENT_PI && mode != MODE_MOTOR_TEST) requested = MOTOR_DIRECT_PWM;
        float fraction = mode == MODE_MOTOR_TEST ? app->output.duty[m] : sqrtf(app->output.thrust[m]);
        MotorDriveInput input = {.now_us=now, .enabled=driving, .mode=requested,
            .baseline_duty=app->output.duty[m], .target_rad_s=fraction*c->max_rad_s,
            .target_a=fraction*c->max_current_a, .battery_v=inputs->battery_v};
        if (inputs->motors) {
            input.speed = inputs->motors->speed[m];
            input.mean_current_a = inputs->motors->mean_current_a[m];
            input.current_us = inputs->motors->current_us[m];
            input.current_valid = inputs->motors->current_valid[m];
        }
        MotorDrive *drive = &app->drive[m];
        if (requested == MOTOR_SPEED_PI && drive->active == MOTOR_SPEED_PI && driving &&
            input.baseline_duty > 0.0f && Motor_IsFeedbackUsable(input.speed, c, now) &&
            app->board->hz.motor_speed && now > drive->last_us &&
            now - drive->last_us < 1000000U/app->board->hz.motor_speed) {
            app->output.duty[m] = mode == MODE_MOTOR_TEST ?
                fminf(drive->duty, app->board->limits.test_duty_max) : drive->duty;
            continue;
        }
        MotorResult result = Motor_UpdateDrive(drive, c, &input);
        if (result == MOTOR_INVALID || drive->stalled || drive->overloaded) return false;
        app->output.duty[m] = mode == MODE_MOTOR_TEST ?
            fminf(drive->duty, app->board->limits.test_duty_max) : drive->duty;
    }
    return true;
}

static void FlightApp_Record(FlightApp *app, const FlightImuSample *imu, const FlightCycleInputs *inputs,
                            SafetyFault previous_fault, uint64_t now_us)
{
    if (imu->valid) {
        const float values[] = {imu->gyro_rad_s.x, imu->gyro_rad_s.y, imu->gyro_rad_s.z,
            imu->specific_force_m_s2.x, imu->specific_force_m_s2.y, imu->specific_force_m_s2.z};
        (void)FlightLog_PushSample(&app->log, FLIGHT_LOG_IMU, imu->sample_us, values, 6);
    }
    if (app->attitude.valid) {
        NanoQuaternion q = app->attitude.q_nb;
        const float values[] = {q.w,q.x,q.y,q.z};
        (void)FlightLog_PushSample(&app->log, FLIGHT_LOG_QUAT, imu->sample_us, values, 4);
    }
    if (inputs->battery_valid && inputs->total_current_valid) {
        const float values[] = {inputs->battery_v, inputs->total_current_a};
        (void)FlightLog_PushSample(&app->log, FLIGHT_LOG_POWER, inputs->battery_us, values, 2);
    }
    if (app->safety.fault != previous_fault && app->safety.fault != FAULT_NONE)
        (void)FlightLog_PushEvent(&app->log, now_us, 1U << (unsigned)app->safety.fault);
    float duty[MOTOR_COUNT];
    FlightApp_GetDuties(app, duty);
    FlightLogMotor motors[MOTOR_COUNT] = {0};
    for (unsigned m = 0; m < MOTOR_COUNT; ++m) {
        motors[m].duty = duty[m];
        if (!inputs->motors) continue;
        MotorSpeed speed = inputs->motors->speed[m];
        uint32_t age_limit = app->motors ? app->motors->channel[m].estimate.max_age_us :
                                          app->board->limits.control_timeout_us;
        if (speed.valid && speed.sample_us <= now_us && now_us - speed.sample_us <= age_limit &&
            (unsigned)speed.source >= SPEED_BEMF && (unsigned)speed.source <= SPEED_MODEL &&
            isfinite(speed.omega_rad_s) && speed.omega_rad_s >= 0.0f &&
            isfinite(speed.confidence) && speed.confidence >= 0.0f && speed.confidence <= 1.0f) {
            motors[m] = (FlightLogMotor){speed.sample_us,speed.omega_rad_s,speed.confidence,
                                         duty[m],(uint8_t)speed.source,true};
        }
    }
    (void)FlightLog_PushMotor(&app->log, now_us, motors);
}

AppResult FlightApp_Step(FlightApp *app, const FlightCycleInputs *inputs, uint64_t now_us,
                         SafetyRequest local_request)
{
    if (!app) return APP_DENIED;
    if (!app->board || !inputs) {
        FlightApp_Inhibit(app, FAULT_CONFIG);
        Safety_Trip(&app->safety, FAULT_CONFIG);
        return APP_FAULTED;
    }
    FlightIngress *in = &app->ingress;
    SafetyRequest request = local_request;
    SafetyFault previous_fault = app->safety.fault;
    if (in->pending.action == SAFETY_DISARM ||
        (request.action == SAFETY_NO_ACTION && now_us < in->action_expire_us))
        request = in->pending;
    in->pending = (SafetyRequest){0};
    if (local_request.action == SAFETY_ESTOP) FlightApp_EmergencyStop(app);
    unsigned inhibit = atomic_load(&app->inhibit_reason);
    if (inhibit) {
        Safety_Trip(&app->safety, (SafetyFault)inhibit);
        request = (SafetyRequest){0};
    }
    FlightImuSample body = {0};
    bool calibrated = ImuCalibration_Apply(&app->profile->imu, &inputs->imu, &body) == IMU_CAL_OK;
    AttitudeResult estimate = Attitude_Update(&app->attitude, &app->profile->attitude, &body);
    SafetyInputs health = {
        .imu_us=body.sample_us, .imu_valid=calibrated && body.valid, .estimate_valid=estimate == ATTITUDE_OK,
        .rc_us=in->sticks_us, .throttle=in->sticks.throttle, .rc_valid=now_us < in->sticks_expire_us,
        .battery_us=inputs->battery_us, .battery_valid=inputs->battery_valid,
        .battery_v=inputs->battery_v, .motor_ok=inputs->motor_ok
    };
    FlightMode previous = app->safety.mode;
    bool was_driving = Safety_IsDriving(&app->safety);
    uint64_t last_us = app->safety.last_step_us;
    SafetyUpdateResult safety = Safety_Update(&app->safety, now_us, &health, request);
    bool driving = Safety_IsDriving(&app->safety);
    FlightMode mode = app->safety.mode;
    const FlightControlConfig *control = &app->control;
    FlightCommand cmd = {.collective=in->sticks.throttle, .valid=health.rc_valid,
                         .sample_us=in->sticks_us, .mode=FLIGHT_CONTROL_ACRO};
    if (mode == MODE_ANGLE) {
        if (previous != MODE_ANGLE || cmd.collective == 0.0f)
            app->yaw_target_rad = Quaternion_ToEuler(app->attitude.q_nb).z;
        else {
            float dt = (float)(now_us - last_us) * 1.0e-6f;
            app->yaw_target_rad = remainderf(app->yaw_target_rad + in->sticks.yaw *
                control->max_rate_rad_s * dt, 6.28318530718f);
        }
        cmd.mode = FLIGHT_CONTROL_ANGLE;
        cmd.attitude_target = Quaternion_FromEuler((NanoVector3){
            in->sticks.roll * app->board->limits.max_tilt_rad,
            in->sticks.pitch * app->board->limits.max_tilt_rad, app->yaw_target_rad});
    } else {
        cmd.rate_target_rad_s = Vector_Scale((NanoVector3){in->sticks.roll, in->sticks.pitch,
                                             in->sticks.yaw}, control->max_rate_rad_s);
    }
    FlightControlResult result = FlightControl_Step(&app->controller, control,
        driving && mode != MODE_MOTOR_TEST, now_us, &app->attitude, &cmd,
        inputs->battery_v, &app->output);
    if (driving && mode == MODE_MOTOR_TEST) {
        app->output.duty[app->safety.test_motor] = app->safety.test_duty;
        app->output.valid = true;
    } else if (driving && result != FLIGHT_CONTROL_OK) {
        Safety_Trip(&app->safety, FAULT_OUTPUT);
        driving = false;
        safety = SAFETY_TRIPPED;
    }
    if (!FlightApp_UpdateDrives(app, inputs, now_us, driving, mode)) {
        app->output = (FlightOutput){0};
        Safety_Trip(&app->safety, FAULT_MOTOR);
        driving = false;
        safety = SAFETY_TRIPPED;
    }
    if (app->pwm) {
        MotorPwmResult pwm_result = MOTOR_PWM_OK;
        if (!driving) {
            MotorPwm_Disarm(app->pwm);
        } else {
            if (!was_driving) pwm_result = MotorPwm_ArmManual(app->pwm, MOTOR_PWM_MANUAL_PERMIT);
            if (pwm_result == MOTOR_PWM_OK) pwm_result = MotorPwm_Apply(app->pwm, app->output.duty);
        }
        if (pwm_result != MOTOR_PWM_OK) {
            FlightApp_Inhibit(app, FAULT_MOTOR);
            Safety_Trip(&app->safety, FAULT_MOTOR);
            driving = false;
            safety = SAFETY_TRIPPED;
        }
    }
    atomic_store(&app->last_control_us, (uint32_t)now_us);
    atomic_store(&app->drive_active, driving);
    FlightApp_Record(app, &body, inputs, previous_fault, now_us);
    if (safety == SAFETY_TRIPPED || atomic_load(&app->inhibit_reason)) return APP_FAULTED;
    return safety == SAFETY_REFUSED ? APP_DENIED : APP_OK;
}

void App_InitLocked(void)
{
    target_read = NULL;
    target_read_context = NULL;
    FlightApp_Init(&target_app, BOARD_UNASSIGNED);
}

void App_BindInputSource(AppReadInputs read, void *context)
{
    target_read = read;
    target_read_context = context;
}

void App_ProcessControl(uint64_t sample_us, uint64_t process_us, const MotorMeasurements *motors)
{
    FlightCycleInputs inputs = {.imu.sample_us=sample_us};
    if (target_read) target_read(target_read_context, sample_us, &inputs);
    if (motors && !target_read) {
        inputs.battery_us = motors->battery_us;
        inputs.battery_v = motors->battery_v;
        inputs.battery_valid = motors->battery_valid;
        inputs.total_current_a = motors->total_current_a;
        inputs.total_current_valid = motors->total_current_valid &&
                                     motors->total_current_us == motors->battery_us;
    }
    inputs.motors = motors;
    (void)FlightApp_Step(&target_app, &inputs, process_us, (SafetyRequest){0});
}

void App_ProcessHealth(uint64_t now_us)
{
    FlightApp_CheckHeartbeat(&target_app, now_us);
}

FlightLogResult App_DrainLog(FlightLogWrite write, void *context)
{
    return FlightLog_DrainOne(&target_app.log, write, context);
}

unsigned App_GetLogDrops(void)
{
    return FlightLog_GetDrops(&target_app.log);
}
