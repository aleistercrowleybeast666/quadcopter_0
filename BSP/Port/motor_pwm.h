#ifndef __MOTOR_PWM_H
#define __MOTOR_PWM_H

#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>

#define MOTOR_PWM_CHANNELS 4U
#define MOTOR_PWM_ALL_CHANNELS 0x0fU

typedef enum
{
    MOTOR_PWM_OK, MOTOR_PWM_ARGUMENT, MOTOR_PWM_UNBOUND, MOTOR_PWM_CHANNEL_MISSING,
    MOTOR_PWM_DENIED, MOTOR_PWM_TRIPPED, MOTOR_PWM_IO
} MotorPwmResult;
typedef enum { MOTOR_PWM_NO_PERMIT, MOTOR_PWM_MANUAL_PERMIT } MotorPwmPermit;

typedef struct
{
    void *context;
    /* Gate control must have priority over timer updates and never wait on a task. */
    void (*off)(void *context);
    /* Trip remains set in the output port across configure/enable operations. ISR-safe. */
    void (*trip)(void *context);
    /* PWM mode 1, active high, edge-aligned, no automatic output enable.
     * Apply PSC/ARR with gates closed. Report actual routed compare-channel mask. */
    MotorPwmResult (*configure)(void *context, uint16_t prescaler, uint16_t reload,
                               uint8_t *channel_mask);
    /* Atomic four-channel preload transfer at a common update boundary. Never enable outputs.
     * When gates are closed, flush all compares before returning (including zero before arm). */
    MotorPwmResult (*set_group)(void *context, const uint16_t compare[MOTOR_PWM_CHANNELS]);
    /* Atomic gate-open conditional on the independent trip/break latch being clear.
     * This operation must never clear that latch or enable from a pending hardware break. */
    MotorPwmResult (*enable_if_clear)(void *context);
} MotorPwmPort;

typedef struct
{
    uint32_t timer_clock_hz, frequency_hz;
    float max_duty[MOTOR_PWM_CHANNELS];
} MotorPwmConfig;

typedef struct
{
    MotorPwmPort port;
    uint16_t period_ticks, max_compare[MOTOR_PWM_CHANNELS];
    bool configured, armed;
    atomic_bool tripped;
} MotorPwm;

/* Caller zero-initializes the object once at cold start. Single control owner except Trip ISR. */
MotorPwmResult MotorPwm_Init(MotorPwm *pwm, const MotorPwmPort *port, const MotorPwmConfig *config);
MotorPwmResult MotorPwm_ArmManual(MotorPwm *pwm, MotorPwmPermit permit);
MotorPwmResult MotorPwm_Apply(MotorPwm *pwm, const float duty[MOTOR_PWM_CHANNELS]);
void MotorPwm_Disarm(MotorPwm *pwm);
void MotorPwm_Trip(MotorPwm *pwm);

#endif
