#include "motor_pwm.h"
#include <math.h>
#include <stddef.h>

_Static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "motor trip must be lock-free");

void MotorPwm_Trip(MotorPwm *pwm)
{
    if (!pwm) return;
    /* The port latch dominates every later compare transfer and gate-open attempt. */
    atomic_store_explicit(&pwm->tripped, true, memory_order_release);
    if (pwm->port.trip) pwm->port.trip(pwm->port.context);
}

void MotorPwm_Disarm(MotorPwm *pwm)
{
    if (!pwm) return;
    if (pwm->port.off) pwm->port.off(pwm->port.context);
    pwm->armed = false;
}

static MotorPwmResult MotorPwm_LatchFailure(MotorPwm *pwm, MotorPwmResult cause)
{
    MotorPwm_Trip(pwm);
    pwm->armed = false;
    return cause;
}

static MotorPwmResult MotorPwm_SetZero(MotorPwm *pwm)
{
    const uint16_t zero[MOTOR_PWM_CHANNELS] = {0};
    MotorPwmResult result = pwm->port.set_group(pwm->port.context, zero);
    if (result != MOTOR_PWM_OK) return MotorPwm_LatchFailure(pwm, result);
    return atomic_load_explicit(&pwm->tripped, memory_order_acquire) ? MOTOR_PWM_TRIPPED : MOTOR_PWM_OK;
}

MotorPwmResult MotorPwm_Init(MotorPwm *pwm, const MotorPwmPort *port, const MotorPwmConfig *config)
{
    if (!pwm) return MOTOR_PWM_ARGUMENT;
    if (atomic_load_explicit(&pwm->tripped, memory_order_acquire)) return MOTOR_PWM_TRIPPED;
    if (pwm->configured) return MOTOR_PWM_DENIED;
    if (!port || !port->off) return MOTOR_PWM_UNBOUND;
    port->off(port->context);
    if (!port->trip || !port->configure || !port->set_group || !port->enable_if_clear)
        return MOTOR_PWM_UNBOUND;
    if (!config || !config->timer_clock_hz || !config->frequency_hz ||
        config->frequency_hz > config->timer_clock_hz / 2U) return MOTOR_PWM_ARGUMENT;
    for (unsigned i = 0; i < MOTOR_PWM_CHANNELS; ++i)
        if (!isfinite(config->max_duty[i]) || config->max_duty[i] <= 0.0f || config->max_duty[i] > 1.0f)
            return MOTOR_PWM_ARGUMENT;
    /* Reserve representable CCR=period_ticks for exact 100%, including on 16-bit timers. */
    uint64_t clocks_per_divider = (uint64_t)config->frequency_hz * UINT16_MAX;
    uint64_t divider = ((uint64_t)config->timer_clock_hz + clocks_per_divider - 1U) / clocks_per_divider;
    if (divider > UINT16_MAX + 1U) return MOTOR_PWM_ARGUMENT;
    uint64_t denominator = divider * config->frequency_hz;
    uint16_t ticks = (uint16_t)(((uint64_t)config->timer_clock_hz + denominator / 2U) / denominator);
    pwm->port = *port;
    pwm->period_ticks = ticks;
    for (unsigned i = 0; i < MOTOR_PWM_CHANNELS; ++i)
        pwm->max_compare[i] = (uint16_t)(config->max_duty[i] * ticks);
    uint8_t mask = 0;
    MotorPwmResult result = port->configure(port->context, (uint16_t)(divider - 1U),
                                           (uint16_t)(ticks - 1U), &mask);
    if (result != MOTOR_PWM_OK) return MotorPwm_LatchFailure(pwm, result);
    if (mask != MOTOR_PWM_ALL_CHANNELS) return MotorPwm_LatchFailure(pwm, MOTOR_PWM_CHANNEL_MISSING);
    result = MotorPwm_SetZero(pwm);
    if (result == MOTOR_PWM_OK) pwm->configured = true;
    return result;
}

MotorPwmResult MotorPwm_ArmManual(MotorPwm *pwm, MotorPwmPermit permit)
{
    if (!pwm) return MOTOR_PWM_ARGUMENT;
    if (atomic_load_explicit(&pwm->tripped, memory_order_acquire)) return MOTOR_PWM_TRIPPED;
    if (!pwm->configured || pwm->armed || permit != MOTOR_PWM_MANUAL_PERMIT) return MOTOR_PWM_DENIED;
    MotorPwmResult result = MotorPwm_SetZero(pwm);
    if (result != MOTOR_PWM_OK) return result;
    result = pwm->port.enable_if_clear(pwm->port.context);
    if (result != MOTOR_PWM_OK) return MotorPwm_LatchFailure(pwm, result);
    if (atomic_load_explicit(&pwm->tripped, memory_order_acquire)) return MOTOR_PWM_TRIPPED;
    pwm->armed = true;
    return MOTOR_PWM_OK;
}

MotorPwmResult MotorPwm_Apply(MotorPwm *pwm, const float duty[MOTOR_PWM_CHANNELS])
{
    if (!pwm) return MOTOR_PWM_ARGUMENT;
    if (atomic_load_explicit(&pwm->tripped, memory_order_acquire)) return MOTOR_PWM_TRIPPED;
    if (!pwm->configured || !pwm->armed) return MOTOR_PWM_DENIED;
    if (!duty) return MotorPwm_LatchFailure(pwm, MOTOR_PWM_ARGUMENT);
    uint16_t compare[MOTOR_PWM_CHANNELS];
    for (unsigned i = 0; i < MOTOR_PWM_CHANNELS; ++i)
    {
        if (!isfinite(duty[i]) || duty[i] < 0.0f || duty[i] > 1.0f)
            return MotorPwm_LatchFailure(pwm, MOTOR_PWM_ARGUMENT);
        uint32_t ticks = (uint32_t)(duty[i] * pwm->period_ticks + 0.5f);
        compare[i] = ticks < pwm->max_compare[i] ? (uint16_t)ticks : pwm->max_compare[i];
    }
    MotorPwmResult result = pwm->port.set_group(pwm->port.context, compare);
    if (result != MOTOR_PWM_OK) return MotorPwm_LatchFailure(pwm, result);
    return atomic_load_explicit(&pwm->tripped, memory_order_acquire) ? MOTOR_PWM_TRIPPED : MOTOR_PWM_OK;
}
