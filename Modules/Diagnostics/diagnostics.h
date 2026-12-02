#ifndef __DIAGNOSTICS_H
#define __DIAGNOSTICS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint64_t total_cycles;
    uint32_t last_raw;
} DiagnosticClock;

typedef struct
{
    uint64_t sample_us;
    uint64_t finish_us;
    uint64_t max_runtime_us;
    uint64_t max_delay_us;
    uint64_t max_jitter_us;
    uint32_t samples;
    uint32_t deadline_misses;
    bool has_sample;
} DiagnosticTiming;

typedef enum
{
    DIAGNOSTIC_TIMING_OK,
    DIAGNOSTIC_TIMING_INVALID,
    DIAGNOSTIC_TIMING_DEADLINE
} DiagnosticTimingResult;

/* Zero-initialize at counter start. Serialize readers and sample at least once per wrap. */
uint64_t Diagnostics_ExtendCycles(DiagnosticClock *clock, uint32_t raw);
DiagnosticTimingResult Diagnostics_RecordCycle(DiagnosticTiming *stats, uint32_t period_us,
                                                uint64_t sample_us, uint64_t start_us,
                                                uint64_t finish_us);
bool Diagnostics_IsFresh(uint64_t timestamp_us, uint64_t now_us, uint32_t timeout_us);

#endif
