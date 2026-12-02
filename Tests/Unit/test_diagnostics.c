#include "Modules/Diagnostics/diagnostics.h"
#include <stdio.h>

#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "line %d: %s\n", __LINE__, #condition); return 1; } } while (0)

int main(void)
{
    DiagnosticClock clock = {0};
    CHECK(Diagnostics_ExtendCycles(&clock, UINT32_MAX - 3U) == UINT32_MAX - 3U);
    CHECK(Diagnostics_ExtendCycles(&clock, 2U) == (UINT64_C(1) << 32) + 2U);
    CHECK(Diagnostics_ExtendCycles(&clock, 2U) == (UINT64_C(1) << 32) + 2U);
    CHECK(Diagnostics_IsFresh(13, 23, 10));
    CHECK(!Diagnostics_IsFresh(13, 24, 10));
    CHECK(!Diagnostics_IsFresh(13, 12, 10));
    DiagnosticTiming stats = {0};
    CHECK(Diagnostics_RecordCycle(&stats, 1000, 0, 10, 110) == DIAGNOSTIC_TIMING_OK);
    CHECK(Diagnostics_RecordCycle(&stats, 1000, 1030, 1600, 2080) == DIAGNOSTIC_TIMING_DEADLINE);
    CHECK(stats.max_jitter_us == 30 && stats.max_runtime_us == 480 && stats.max_delay_us == 570);
    CHECK(stats.samples == 2 && stats.deadline_misses == 1);
    CHECK(Diagnostics_RecordCycle(&stats, 1000, 1030, 2080, 2081) == DIAGNOSTIC_TIMING_INVALID);
    CHECK(Diagnostics_RecordCycle(&stats, 1000, 2000, 2001, 2081) == DIAGNOSTIC_TIMING_INVALID);
    CHECK(Diagnostics_RecordCycle(&stats, 0, 2100, 2100, 2100) == DIAGNOSTIC_TIMING_INVALID);
    CHECK(Diagnostics_RecordCycle(&stats, 1000, 2100, 2099, 2100) == DIAGNOSTIC_TIMING_INVALID);
    CHECK(Diagnostics_RecordCycle(&stats, 1000, 2100, 2100, 2099) == DIAGNOSTIC_TIMING_INVALID);
    CHECK(stats.samples == 2 && stats.finish_us == 2080);
    return 0;
}
