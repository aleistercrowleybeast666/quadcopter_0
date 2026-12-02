#ifndef __PLATFORM_H
#define __PLATFORM_H

#include "Modules/Diagnostics/diagnostics.h"
#include "motor_worker.h"
#include "log_worker.h"

typedef struct
{
    uint32_t fault_kind;
    uint32_t active_vector;
    uint32_t configurable_faults;
    uint32_t hard_faults;
    uint32_t memory_address;
    uint32_t bus_address;
    uint32_t main_sp;
    uint32_t process_sp;
} PlatformFault;

typedef struct
{
    DiagnosticTiming control_timing;
    MotorWorkerStats motor_worker;
    LogWorkerStats log_worker;
    PlatformFault last_fault;
    uint64_t timestamp_us;
    uint64_t control_cycles;
    uint64_t health_cycles;
    uint32_t reset_flags;
    uint32_t control_stack_free_words;
    uint32_t health_stack_free_words;
    uint32_t idle_stack_free_words;
    uint32_t overwritten_samples;
    uint16_t cpu_busy_permille;
    bool cpu_load_valid;
    bool control_stale;
} PlatformHealth;

typedef enum
{
    PLATFORM_INIT_OK,
    PLATFORM_INIT_CLOCK_ERROR,
    PLATFORM_INIT_WATCHDOG_ERROR
} PlatformInitResult;

PlatformInitResult Platform_Init(void);
void Platform_ReadBootInfo(PlatformHealth *snapshot);
uint64_t Platform_GetCycles(void);
uint64_t Platform_GetTimeUs(void);
void Platform_RefreshWatchdog(void);
void Platform_Halt(void) __attribute__((noreturn));
void Platform_StartScheduler(const BoardConfig *board, const MotorProfile *motor_calibration,
                             const LogWorkerBackend *log_backend)
    __attribute__((noreturn));
/* Board ISR with FreeRTOS-safe priority, after checking and clearing its IRQ source.
 * Pass the time of the coherent control sample, e.g. the timestamp captured at DRDY. */
void Platform_NotifyControlFromIsr(uint64_t sample_us);
void Platform_ReadHealth(PlatformHealth *snapshot);

#endif
