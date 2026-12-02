#ifndef __FREERTOSCONFIG_H
#define __FREERTOSCONFIG_H

#include <stdint.h>

/* The demonstration image keeps the reset HSI16 clock. No PLL or crystal assumed. */
#define PLATFORM_CORE_HZ                         16000000UL
#define configCPU_CLOCK_HZ                       PLATFORM_CORE_HZ
#define configTICK_RATE_HZ                       1000U
#define configTICK_TYPE_WIDTH_IN_BITS             TICK_TYPE_WIDTH_32_BITS
#define configMAX_PRIORITIES                     5U
#define configMINIMAL_STACK_SIZE                 128U
#define configSUPPORT_STATIC_ALLOCATION           1
#define configSUPPORT_DYNAMIC_ALLOCATION          0
#define configKERNEL_PROVIDED_STATIC_MEMORY       1
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   0
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configGENERATE_RUN_TIME_STATS             1
#define configRUN_TIME_COUNTER_TYPE               uint64_t
#define configMAX_SYSCALL_INTERRUPT_PRIORITY     (5U << 4)
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskGetIdleTaskHandle           1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() ((void)0)
#define portGET_RUN_TIME_COUNTER_VALUE()         Platform_GetCycles()
#define vPortSVCHandler                          SVC_Handler
#define xPortPendSVHandler                       PendSV_Handler
#define xPortSysTickHandler                      SysTick_Handler
#define configASSERT(condition) do { if (!(condition)) Platform_Halt(); } while (0)

uint64_t Platform_GetCycles(void);
void Platform_Halt(void) __attribute__((noreturn));

#endif
