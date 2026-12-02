#ifndef __SCHEDULER_CONFIG_H
#define __SCHEDULER_CONFIG_H

/* Temporary profile. The board layer will decimate the 2 kHz IMU to coherent
 * control frames at the rate selected below. The unbound target has no producer. */
#define PLATFORM_RESOURCE_PERIOD_US       1000000U
#define PLATFORM_CONTROL_PRIORITY        4U
#define PLATFORM_HEALTH_PRIORITY         3U
#define PLATFORM_MOTOR_PRIORITY          2U
#define PLATFORM_LOG_PRIORITY            1U
#define PLATFORM_CONTROL_STACK_WORDS     768U
#define PLATFORM_HEALTH_STACK_WORDS      384U
#define PLATFORM_MOTOR_STACK_WORDS       640U
#define PLATFORM_LOG_STACK_WORDS         384U
#define PLATFORM_LOG_WRITE_BUDGET        4U
#define PLATFORM_LOG_IDLE_MS             4U
#define PLATFORM_LOG_RETRY_MS            50U

#endif
