#ifndef __LOG_WORKER_H
#define __LOG_WORKER_H

#include "flight_log.h"

typedef struct
{
    FlightLogWrite write;
    void *context; /* An already-open session, owned by this worker for its lifetime. */
} LogWorkerBackend;

typedef struct
{
    uint32_t completed_writes, io_failures, producer_drops;
    uint32_t stack_free_words;
    uint64_t task_cycles;
    FlightLogResult last_result;
    bool enabled, stopped;
} LogWorkerStats;

FlightLogResult LogWorker_Init(const LogWorkerBackend *backend);
void LogWorker_ReadStatistics(LogWorkerStats *out);

#endif
