#include "app.h"
#include "wire.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static const uint32_t session = 98951;
typedef struct {
    FlightApp app; uint64_t us; uint16_t sequence; FlightCycleInputs inputs;
    MotorPwm pwm; bool gate, tripped; uint16_t compare[4];
} Rig;

static void Rig_GateOff(void *ctx) { ((Rig *)ctx)->gate=false; }
static void Rig_Trip(void *ctx) { Rig *r=ctx; r->tripped=true; r->gate=false; }
static MotorPwmResult Rig_Configure(void *ctx, uint16_t prescaler, uint16_t reload, uint8_t *mask)
{
    (void)ctx; (void)prescaler; assert(reload==6799); *mask=15; return MOTOR_PWM_OK;
}
static MotorPwmResult Rig_Write(void *ctx, const uint16_t compare[4])
{
    Rig *r=ctx; memcpy(r->compare,compare,sizeof(r->compare)); return MOTOR_PWM_OK;
}
static MotorPwmResult Rig_Enable(void *ctx)
{
    Rig *r=ctx; if (r->tripped) return MOTOR_PWM_TRIPPED;
    r->gate=true; return MOTOR_PWM_OK;
}

static AppResult Rig_Send(Rig *r, ProtocolType type, unsigned argument, uint16_t ttl, ProtocolFrame *other)
{
    ProtocolFrame f={.type=type,.ttl_ms=ttl,.sent_ms=(uint32_t)(r->us/1000U),
                     .session=session,.sequence=++r->sequence};
    switch (type) {
    case PROTOCOL_RC: f.length=8; Wire_WriteU16(f.payload+6,(uint16_t)argument); break;
    case PROTOCOL_MODE: f.length=1; f.payload[0]=(uint8_t)argument; break;
    case PROTOCOL_CALIBRATE: f.length=1; break;
    case PROTOCOL_PARAM_SET:
        f.length=6; Wire_WriteU16(f.payload,PARAM_RC_TIMEOUT_MS); Wire_WriteU32(f.payload+2,argument); break;
    default: break;
    }
    uint8_t buf[PROTOCOL_FRAME_MAX]; size_t length;
    assert(Protocol_Encode(&f,buf,sizeof(buf),&length)==PROTOCOL_OK);
    return FlightApp_Receive(&r->app,buf,length,r->us,other);
}

static AppResult Rig_Step(Rig *r, SafetyRequest local)
{
    r->us+=1000;
    r->inputs.battery_us=r->inputs.imu.sample_us=r->us;
    return FlightApp_Step(&r->app,&r->inputs,r->us,local);
}

static void Rig_Init(Rig *r, BoardRevision board)
{
    *r=(Rig){.inputs={.imu={.specific_force_m_s2.z=9.80665f,.valid=true},.battery_v=3.9f,
                      .battery_valid=true,.motor_ok=true}};
    FlightApp_Init(&r->app,board);
    MotorPwmPort port={r,Rig_GateOff,Rig_Trip,Rig_Configure,Rig_Write,Rig_Enable};
    MotorPwmConfig pwm_cfg={170000000,25000,{1,1,1,1}};
    assert(MotorPwm_Init(&r->pwm,&port,&pwm_cfg)==MOTOR_PWM_OK);
    assert(FlightApp_AttachSimulatedPwm(&r->app,&r->pwm)==(board==BOARD_SIL ? APP_OK : APP_DENIED));
    assert(FlightApp_Bind(&r->app,session,0)==APP_OK);
    for (unsigned n=0;n<270;++n) {
        if (n%10==0) assert(Rig_Send(r,PROTOCOL_RC,0,100,NULL)==APP_OK);
        assert(Rig_Step(r,(SafetyRequest){0})==APP_OK);
    }
    assert(r->app.safety.state==SAFETY_DISARMED);
}

static void Rig_CheckOff(const Rig *r)
{
    float duty[4]; FlightApp_GetDuties(&r->app,duty);
    for (unsigned m=0;m<4;++m) assert(duty[m]==0 && (!r->gate || !r->compare[m]));
}

static void Rig_Fly(Rig *r)
{
    assert(Rig_Send(r,PROTOCOL_RC,0,100,NULL)==APP_OK);
    assert(Rig_Send(r,PROTOCOL_ARM,0,100,NULL)==APP_OK);
    assert(Rig_Step(r,(SafetyRequest){0})==APP_OK && r->app.safety.state==SAFETY_ARMED);
    Rig_CheckOff(r);
    assert(Rig_Send(r,PROTOCOL_RC,400,100,NULL)==APP_OK);
    assert(Rig_Step(r,(SafetyRequest){0})==APP_OK && r->app.safety.state==SAFETY_FLYING);
    float duty[4]; FlightApp_GetDuties(&r->app,duty);
    for (unsigned m=0;m<4;++m) assert(duty[m]>0.0f && duty[m]<1.0f && r->gate && r->compare[m]);
}

static void Rig_CheckVersionRequest(void *context, const ProtocolFrame *frame)
{
    assert(frame->type==PROTOCOL_VERSION_QUERY);
    ++*(unsigned *)context;
}

static void Test_SpeedSchedule(Rig *r)
{
    MotorProfile p; MotorProfile_Load(&p,BOARD_SIL);
    assert(FlightApp_ConfigureDrives(&r->app,&p,MOTOR_SPEED_PI)==APP_OK);
    MotorMeasurements measurements={0};
    r->inputs.motors=&measurements;
    for (unsigned i=0;i<4;++i)
        measurements.speed[i]=(MotorSpeed){r->us,800,0.9f,SPEED_BEMF,true};
    Rig_Fly(r);
    assert(Rig_Step(r,(SafetyRequest){0})==APP_OK);
    assert(r->app.drive[0].active==MOTOR_SPEED_PI);
    uint64_t updated=r->app.drive[0].last_us;
    for (unsigned step=0;step<3;++step) {
        for (unsigned m=0;m<4;++m) measurements.speed[m].sample_us=r->us;
        assert(Rig_Step(r,(SafetyRequest){0})==APP_OK && r->app.drive[0].last_us==updated);
    }
    assert(Rig_Step(r,(SafetyRequest){0})==APP_OK && r->app.drive[0].last_us==updated+4000);
    measurements.speed[0].valid=false;
    assert(Rig_Step(r,(SafetyRequest){0})==APP_OK && r->app.drive[0].fallback &&
           r->app.drive[0].active==MOTOR_DIRECT_PWM);
    r->inputs.motors=NULL;
    assert(Rig_Send(r,PROTOCOL_DISARM,0,100,NULL)==APP_OK);
    assert(Rig_Step(r,(SafetyRequest){0})==APP_OK);
    assert(FlightApp_ConfigureDrives(&r->app,NULL,MOTOR_DIRECT_PWM)==APP_OK);
}

int main(void)
{
    Rig r;
    IcmSample fifo={.valid=true};
    assert(!FlightApp_ConvertImu(&fifo).valid);
    fifo.has_host_sample_time=true;
    assert(FlightApp_ConvertImu(&fifo).valid);
    Rig_Init(&r,BOARD_UNASSIGNED);
    assert(Rig_Send(&r,PROTOCOL_ARM,0,100,NULL)==APP_OK);
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_DENIED); Rig_CheckOff(&r);
    Rig_Init(&r,BOARD_SIL);
    Test_SpeedSchedule(&r);
    ProtocolFrame version={.type=PROTOCOL_VERSION_QUERY,.ttl_ms=50,.sequence=++r.sequence,
                           .session=session,.sent_ms=(uint32_t)(r.us/1000)};
    uint8_t bytes[PROTOCOL_FRAME_MAX]; size_t length;
    assert(Protocol_Encode(&version,bytes,sizeof(bytes),&length)==PROTOCOL_OK);
    ProtocolStream stream={0}; unsigned received=0;
    FlightApp_FeedStream(&r.app,&stream,bytes,3,r.us,Rig_CheckVersionRequest,&received);
    FlightApp_FeedStream(&r.app,&stream,bytes+3,length-3,r.us,Rig_CheckVersionRequest,&received);
    assert(received==1);
    ProtocolFrame service;
    assert(Rig_Send(&r,PROTOCOL_PARAM_SET,35,100,&service)==APP_OTHER_SERVICE);
    ParamStore params; Param_InitDefaults(&params);
    uint32_t value;
    assert(Param_HandleFrame(&params,NULL,&service,true,&value)==PARAM_OK);
    assert(FlightApp_ApplyParameters(&r.app,&params)==APP_OK && r.app.control.max_command_age_us==35000);
    assert(Rig_Send(&r,PROTOCOL_MODE,MODE_AUTO,100,NULL)==APP_DENIED);
    assert(Rig_Send(&r,PROTOCOL_MODE,MODE_ANGLE,100,NULL)==APP_OK);
    assert(Rig_Send(&r,PROTOCOL_RC,800,100,NULL)==APP_OK);
    assert(Rig_Send(&r,PROTOCOL_ARM,0,100,NULL)==APP_OK);
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_DENIED); Rig_CheckOff(&r);
    Rig_Fly(&r); assert(r.app.safety.mode==MODE_ANGLE);
    assert(FlightApp_ApplyParameters(&r.app,&params)==APP_DENIED);
    assert(Rig_Send(&r,PROTOCOL_MODE,MODE_ACRO,100,NULL)==APP_OK);
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_OK && r.app.safety.mode==MODE_ACRO);
    for (unsigned n=0;n<36;++n) (void)Rig_Step(&r,(SafetyRequest){0});
    assert(r.app.safety.fault==FAULT_LINK && r.app.safety.state==SAFETY_FAILSAFE); Rig_CheckOff(&r);
    assert(Rig_Send(&r,PROTOCOL_RC,0,100,NULL)==APP_OK);
    assert(Rig_Step(&r,(SafetyRequest){.action=SAFETY_ACK_FAULT})==APP_OK);
    assert(Rig_Send(&r,PROTOCOL_CALIBRATE,0,100,NULL)==APP_OK);
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_OK && r.app.safety.state==SAFETY_CALIBRATING);
    assert(Rig_Send(&r,PROTOCOL_DISARM,0,100,NULL)==APP_OK);
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_OK);
    MotorProfile p; MotorProfile_Load(&p,BOARD_SIL);
    assert(FlightApp_ConfigureDrives(&r.app,&p,MOTOR_CURRENT_PI)==APP_OK);
    SafetyRequest bench={.action=SAFETY_TEST_MOTOR,.motor_index=2,.test_duty=0.1f};
    assert(Rig_Step(&r,bench)==APP_DENIED); Rig_CheckOff(&r);
    bench.bench_confirmed=true;
    assert(Rig_Step(&r,bench)==APP_OK);
    float duty[4]; FlightApp_GetDuties(&r.app,duty);
    assert(duty[0]==0 && duty[1]==0 && duty[2]==0.1f && duty[3]==0);
    MotorMeasurements m={.current_valid={[2]=true},.current_us={[2]=r.us}};
    r.inputs.motors=&m;
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_OK && r.app.drive[2].active==MOTOR_CURRENT_PI);
    assert(Rig_Send(&r,PROTOCOL_ESTOP,0,100,NULL)==APP_OK); Rig_CheckOff(&r);
    assert(Rig_Step(&r,(SafetyRequest){.action=SAFETY_ACK_FAULT})==APP_FAULTED);
    assert(r.app.safety.fault==FAULT_ESTOP && r.tripped);
    Rig_Init(&r,BOARD_SIL); Rig_Fly(&r);
    FlightApp_CheckHeartbeat(&r.app,r.us+5000); Rig_CheckOff(&r);
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_FAULTED && r.app.safety.fault==FAULT_CONTROL_TIME);
    Rig_Init(&r,BOARD_SIL); Rig_Fly(&r); r.inputs.imu.gyro_rad_s.x=NAN;
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_FAULTED && r.app.safety.fault==FAULT_IMU);
    Rig_CheckOff(&r);
    Rig_Init(&r,BOARD_SIL); Rig_Fly(&r); r.inputs.battery_v=2.9f;
    assert(Rig_Step(&r,(SafetyRequest){0})==APP_FAULTED && r.app.safety.fault==FAULT_BATTERY);
    Rig_CheckOff(&r);
    return 0;
}
