#include "diagnostics.h"
#include <stddef.h>

uint64_t Diagnostics_ExtendCycles(DiagnosticClock *clock, uint32_t raw)
{
    clock->total_cycles += (uint32_t)(raw - clock->last_raw);
    clock->last_raw = raw;
    return clock->total_cycles;
}

bool Diagnostics_IsFresh(uint64_t timestamp_us, uint64_t now_us, uint32_t timeout_us)
{
    return now_us >= timestamp_us && now_us - timestamp_us <= timeout_us;
}

static void Diagnostics_UpdateMaximum(uint64_t *maximum, uint64_t value)
{
    if (value > *maximum)
    {
        *maximum = value;
    }
}

DiagnosticTimingResult Diagnostics_RecordCycle(DiagnosticTiming *stats, uint32_t period_us,
                                                uint64_t sample_us, uint64_t start_us,
                                                uint64_t finish_us)
{
    if (stats == NULL || period_us == 0U || start_us < sample_us || finish_us < start_us ||
        (stats->has_sample && (sample_us <= stats->sample_us || start_us < stats->finish_us)))
    {
        return DIAGNOSTIC_TIMING_INVALID;
    }
    if (stats->has_sample)
    {
        uint64_t interval = sample_us - stats->sample_us;
        uint64_t jitter = interval > period_us ? interval - period_us : period_us - interval;
        Diagnostics_UpdateMaximum(&stats->max_jitter_us, jitter);
    }
    Diagnostics_UpdateMaximum(&stats->max_delay_us, start_us - sample_us);
    Diagnostics_UpdateMaximum(&stats->max_runtime_us, finish_us - start_us);
    stats->sample_us = sample_us;
    stats->finish_us = finish_us;
    stats->has_sample = true;
    if (stats->samples < UINT32_MAX)
    {
        ++stats->samples;
    }
    if (finish_us - sample_us > period_us)
    {
        if (stats->deadline_misses < UINT32_MAX)
        {
            ++stats->deadline_misses;
        }
        return DIAGNOSTIC_TIMING_DEADLINE;
    }
    return DIAGNOSTIC_TIMING_OK;
}
