#include "motor_sampling.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <time.h>

static void Test_Estimator(const MotorChannelProfile *profile)
{
    MotorEstimator e = {0};
    const MotorEstimateConfig *c = &profile->estimate;
    MotorOffSample v = {1000,32,40,0.5f,4,2,0.002f,true};
    assert(Motor_UpdateBemf(&e,c,&v) == MOTOR_OK && fabsf(e.bemf.omega_rad_s-2000) < 0.1f);
    v.duty=0.95f;
    assert(Motor_UpdateBemf(&e,c,&v) == MOTOR_UNAVAILABLE);
    v.duty=0.5f; v.current_a=0.12f;
    assert(Motor_UpdateBemf(&e,c,&v) == MOTOR_UNAVAILABLE);
    v.current_a=0; v.phase_us=39.9f;
    assert(Motor_UpdateBemf(&e,c,&v) == MOTOR_UNAVAILABLE);
    MotorSpeed r = {1000,2040,0.6f,SPEED_RIPPLE,true};
    MotorSpeed fused=Motor_EstimateSpeed(&e,c,MOTOR_FUSION,r,2000,0.2f,true);
    assert(fused.source == SPEED_FUSION && fused.omega_rad_s > 2000 && fused.omega_rad_s < 2040);
    r.omega_rad_s=1000;
    assert(!Motor_EstimateSpeed(&e,c,MOTOR_FUSION,r,2000,0.2f,true).valid);
    assert(Motor_EstimateSpeed(&e,c,MOTOR_RIPPLE,r,2000,0,true).source == SPEED_RIPPLE);
    assert(Motor_EstimateSpeed(&e,c,MOTOR_BEMF,r,2000,0,true).source == SPEED_BEMF);
    MotorSpeed prediction=Motor_EstimateSpeed(&e,c,MOTOR_FUSION,r,10000,0.3f,true);
    assert(prediction.source == SPEED_MODEL && prediction.confidence < fused.confidence);
    assert(!Motor_EstimateSpeed(&e,c,MOTOR_MODEL,r,22000,0.3f,true).valid);
    MotorIdentification fit={0};
    assert(Motor_AddIdentificationSample(&fit,1.2f,0.2f,1000)==MOTOR_OK);
    assert(Motor_AddIdentificationSample(&fit,1.8f,0.3f,1500)==MOTOR_OK);
    float resistance=0, ke=0;
    assert(Motor_FitElectricalModel(&fit,&resistance,&ke)==MOTOR_UNAVAILABLE);
    assert(Motor_AddIdentificationSample(&fit,2.5f,0.5f,2000)==MOTOR_OK);
    assert(Motor_FitElectricalModel(&fit,&resistance,&ke)==MOTOR_OK);
    assert(fabsf(resistance-1)<0.001f && fabsf(ke-0.001f)<0.00001f);
}

static void Test_Drive(const MotorDriveConfig *c)
{
    MotorDrive d = {0};
    MotorDriveInput v = {.enabled=true,.mode=MOTOR_SPEED_PI,.baseline_duty=0.4f,
        .target_rad_s=2000,.mean_current_a=0.2f,.current_valid=true,.battery_v=4,
        .speed={.omega_rad_s=500,.confidence=0.8f,.source=SPEED_BEMF,.valid=true}};
    for (unsigned n=0;n<160;++n) {
        v.now_us=v.current_us=v.speed.sample_us=n*1000;
        assert(Motor_UpdateDrive(&d,c,&v)==MOTOR_OK);
    }
    assert(d.active==MOTOR_SPEED_PI && d.duty > v.baseline_duty+0.05f);
    v.speed.source=SPEED_MODEL;
    float previous=d.duty;
    for (unsigned n=0;n<180;++n) {
        v.now_us+=1000;
        assert(Motor_UpdateDrive(&d,c,&v)==MOTOR_OK);
        assert(d.active==MOTOR_DIRECT_PWM && fabsf(d.duty-previous)<=0.00401f);
        previous=d.duty;
    }
    assert(d.duty==v.baseline_duty);
    v.mode=MOTOR_CURRENT_PI; v.target_a=0.6f;
    v.current_us=v.now_us+=1000;
    assert(Motor_UpdateDrive(&d,c,&v)==MOTOR_OK && d.active==MOTOR_CURRENT_PI);
    v.mode=MOTOR_DIRECT_PWM; v.speed.source=SPEED_RIPPLE; v.speed.omega_rad_s=0;
    v.mean_current_a=1.2f;
    for (unsigned i=0;i<51;++i) {
        v.current_us=v.speed.sample_us=v.now_us+=1000;
        assert(Motor_UpdateDrive(&d,c,&v)==MOTOR_OK);
    }
    assert(d.stalled && d.overloaded);
    v.enabled=false;
    assert(Motor_UpdateDrive(&d,c,&v)==MOTOR_STOPPED && d.duty==0);
}

static void Test_Block(MotorProfile *p)
{
    MotorSampler s;
    MotorMeasurements out;
    assert(MotorSampler_Init(&s,p)==MOTOR_OK);
    MotorCaptureSample frames[100]={0};
    MotorDmaBlock b={.frames=frames,.count=100,.duty={0.25f,0.25f,0.25f,0.25f}};
    for (size_t i=0;i<b.count;++i) {
        frames[i].valid_mask=0x3ff; frames[i].bemf_window_mask=0xf;
        frames[i].counts[8]=3200;
        frames[i].counts[9]=750;
        for (unsigned m=0;m<4;++m) {
            frames[i].counts[m]=(uint16_t)(1600+80*m);
            frames[i].counts[4+m]=(i%4>=2) ? 10 : 900;
        }
    }
    const unsigned blocks=1000;
    clock_t start=clock();
    for (unsigned block=0;block<blocks;++block) {
        b.first_us=block*1000U; b.first_pwm_cycle=block*25U;
        for (unsigned i=0;i<100;++i) frames[i].trigger_index=block*100+i;
        assert(MotorSampler_ProcessBlock(&s,&b,&out)==MOTOR_OK);
        assert(out.battery_valid && out.total_current_valid && out.battery_us==out.publish_us);
        assert(fabsf(out.battery_v-4.0f)<0.0001f && fabsf(out.total_current_a-1.5f)<0.0001f);
    }
    double seconds=(double)(clock()-start)/CLOCKS_PER_SEC;
    printf("four-channel ADC: %u x 100 scans, total host CPU %.3f s, mean %.1f us/block\n",
           blocks,seconds,seconds*1000000.0/blocks);
    for (unsigned m=0;m<4;++m) {
        assert(out.current_valid[m] && out.speed[m].valid && out.speed[m].source==SPEED_BEMF);
        assert(fabsf(out.speed[m].omega_rad_s-(2000.0f-100.0f*m))<0.1f);
    }
    frames[2].trigger_index+=1;
    assert(MotorSampler_ProcessBlock(&s,&b,&out)==MOTOR_INVALID && !out.speed[0].valid);
}

int main(void)
{
    MotorProfile p;
    MotorProfile_Load(&p,BOARD_UNASSIGNED);
    MotorSampler s;
    assert(MotorSampler_Init(&s,&p)==MOTOR_UNAVAILABLE);
    MotorProfile_Load(&p,BOARD_SIL);
    Test_Estimator(&p.channel[0]); Test_Drive(&p.channel[0].drive); Test_Block(&p);
    return 0;
}
