#include "motor_pwm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "%s:%d failed %s\n", \
    __FILE__, __LINE__, #condition); exit(1); } } while (0)

typedef enum { NO_RACE, DURING_PRELOAD, BEFORE_GATE, AFTER_GATE } Race;
typedef struct
{
    MotorPwm *owner;
    bool gate, latch, pending, fail_write, configured;
    Race race;
    uint8_t mask;
    unsigned enables, trips;
    uint16_t psc, arr, active[4], shadow[4];
} TimerModel;

static void Mock_Off(void *ctx)
{
    ((TimerModel *)ctx)->gate = false;
}

static void Mock_Trip(void *ctx)
{
    TimerModel *timer = ctx;
    timer->latch = true;
    timer->gate = false;
    ++timer->trips;
}

static MotorPwmResult Mock_Setup(void *ctx, uint16_t psc, uint16_t arr, uint8_t *mask)
{
    TimerModel *timer = ctx;
    CHECK(!timer->gate);
    timer->psc = psc;
    timer->arr = arr;
    timer->configured = true;
    *mask = timer->mask;
    return MOTOR_PWM_OK;
}

static void Mock_UpdateEvent(TimerModel *timer)
{
    if (!timer->pending) return;
    memcpy(timer->active, timer->shadow, sizeof(timer->active));
    timer->pending = false;
}

static MotorPwmResult Mock_Preload(void *ctx, const uint16_t compare[4])
{
    TimerModel *timer = ctx;
    CHECK(timer->configured);
    for (unsigned i = 0; i < 4; ++i)
    {
        timer->shadow[i] = compare[i];
        if (i == 1 && timer->race == DURING_PRELOAD) MotorPwm_Trip(timer->owner);
        if (i == 2 && timer->fail_write) return MOTOR_PWM_IO;
    }
    timer->pending = true;
    if (!timer->gate) Mock_UpdateEvent(timer);
    return MOTOR_PWM_OK;
}

static MotorPwmResult Mock_Enable(void *ctx)
{
    TimerModel *timer = ctx;
    if (timer->race == BEFORE_GATE) MotorPwm_Trip(timer->owner);
    if (timer->latch) return MOTOR_PWM_TRIPPED;
    CHECK(!timer->active[0] && !timer->active[1] && !timer->active[2] && !timer->active[3]);
    timer->gate = true;
    ++timer->enables;
    if (timer->race == AFTER_GATE) MotorPwm_Trip(timer->owner);
    return MOTOR_PWM_OK;
}

static MotorPwmResult Mock_Init(MotorPwm *pwm, TimerModel *timer)
{
    MotorPwmPort port = {timer, Mock_Off, Mock_Trip, Mock_Setup, Mock_Preload, Mock_Enable};
    MotorPwmConfig config = {170000000, 25000, {1.0f, 0.5f, 0.333f, 1.0f}};
    timer->owner = pwm;
    return MotorPwm_Init(pwm, &port, &config);
}

int main(void)
{
    MotorPwm pwm = {0};
    TimerModel timer = {.gate = true, .mask = 15};
    const float demand[] = {1.0f, 0.7f, 0.9f, 0.0f};
    CHECK(MotorPwm_Init(&pwm, NULL, NULL) == MOTOR_PWM_UNBOUND);
    CHECK(Mock_Init(&pwm, &timer) == MOTOR_PWM_OK && !timer.gate && !timer.enables);
    CHECK(timer.psc == 0 && timer.arr == 6799 && pwm.period_ticks == 6800);
    CHECK(MotorPwm_Apply(&pwm, demand) == MOTOR_PWM_DENIED);
    CHECK(MotorPwm_ArmManual(&pwm, MOTOR_PWM_NO_PERMIT) == MOTOR_PWM_DENIED && !timer.gate);
    CHECK(MotorPwm_ArmManual(&pwm, MOTOR_PWM_MANUAL_PERMIT) == MOTOR_PWM_OK && timer.gate);
    CHECK(MotorPwm_Apply(&pwm, demand) == MOTOR_PWM_OK && !timer.active[0]);
    Mock_UpdateEvent(&timer);
    CHECK(timer.active[0] == 6800 && timer.active[1] == 3400 && timer.active[2] == 2264 && !timer.active[3]);
    MotorPwm_Disarm(&pwm);
    CHECK(!timer.gate && MotorPwm_Apply(&pwm, demand) == MOTOR_PWM_DENIED);
    CHECK(MotorPwm_ArmManual(&pwm, MOTOR_PWM_MANUAL_PERMIT) == MOTOR_PWM_OK && !timer.active[0]);
    timer.fail_write = true;
    CHECK(MotorPwm_Apply(&pwm, demand) == MOTOR_PWM_IO && timer.latch && !timer.gate);
    CHECK(Mock_Init(&pwm, &timer) == MOTOR_PWM_TRIPPED);

    for (Race race = DURING_PRELOAD; race <= AFTER_GATE; ++race)
    {
        MotorPwm candidate = {0};
        TimerModel hardware = {.mask = 15};
        CHECK(Mock_Init(&candidate, &hardware) == MOTOR_PWM_OK);
        if (race == DURING_PRELOAD)
        {
            CHECK(MotorPwm_ArmManual(&candidate, MOTOR_PWM_MANUAL_PERMIT) == MOTOR_PWM_OK);
            hardware.race = race;
            CHECK(MotorPwm_Apply(&candidate, demand) == MOTOR_PWM_TRIPPED);
        }
        else
        {
            hardware.race = race;
            CHECK(MotorPwm_ArmManual(&candidate, MOTOR_PWM_MANUAL_PERMIT) == MOTOR_PWM_TRIPPED);
            if (race == BEFORE_GATE) CHECK(!hardware.enables);
        }
        Mock_UpdateEvent(&hardware);
        CHECK(hardware.latch && !hardware.gate);
        CHECK(MotorPwm_ArmManual(&candidate, MOTOR_PWM_MANUAL_PERMIT) == MOTOR_PWM_TRIPPED);
    }
    MotorPwm missing = {0};
    TimerModel partial = {.mask = 7};
    CHECK(Mock_Init(&missing, &partial) == MOTOR_PWM_CHANNEL_MISSING && !partial.gate && partial.latch);
    MotorPwm numeric = {0};
    TimerModel other = {.mask = 15};
    CHECK(Mock_Init(&numeric, &other) == MOTOR_PWM_OK);
    CHECK(MotorPwm_ArmManual(&numeric, MOTOR_PWM_MANUAL_PERMIT) == MOTOR_PWM_OK);
    const float invalid[] = {0.0f, 0.1f, NAN, 0.2f};
    CHECK(MotorPwm_Apply(&numeric, invalid) == MOTOR_PWM_ARGUMENT && !other.gate && other.latch);
    puts("PWM synchronized preload, bounds, manual permit, fault and emergency interlocks passed");
    return 0;
}
