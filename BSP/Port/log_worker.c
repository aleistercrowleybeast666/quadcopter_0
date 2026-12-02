#include "log_worker.h"
#include "Application/app.h"
#include "scheduler_config.h"
#include "FreeRTOS.h"
#include "task.h"

static LogWorkerBackend sink;
static LogWorkerStats latest;
static StaticTask_t task_storage;
static StackType_t task_stack[PLATFORM_LOG_STACK_WORDS];
static TaskHandle_t worker;

static void LogWorker_Run(void *argument)
{
    (void)argument;
    LogWorkerStats stats = {.enabled=true};
    for (;;)
    {
        TickType_t delay = 1U;
        for (unsigned i = 0; i < PLATFORM_LOG_WRITE_BUDGET; ++i)
        {
            /* No critical section or shared peripheral lock around backend I/O. */
            stats.last_result = App_DrainLog(sink.write, sink.context);
            if (stats.last_result == FLIGHT_LOG_OK)
            {
                if (stats.completed_writes < UINT32_MAX) ++stats.completed_writes;
                continue;
            }
            if (stats.last_result == FLIGHT_LOG_EMPTY)
                delay = pdMS_TO_TICKS(PLATFORM_LOG_IDLE_MS);
            else if (stats.last_result == FLIGHT_LOG_IO)
            {
                if (stats.io_failures < UINT32_MAX) ++stats.io_failures;
                delay = pdMS_TO_TICKS(PLATFORM_LOG_RETRY_MS);
            }
            else
                stats.stopped = true; /* Full extent or invalid session. Preserve the pending record. */
            break;
        }
        taskENTER_CRITICAL();
        latest = stats;
        taskEXIT_CRITICAL();
        if (stats.stopped)
        {
            /* A fresh session is opened on a later initialization. */
            for (;;) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
        vTaskDelay(delay);
    }
}

FlightLogResult LogWorker_Init(const LogWorkerBackend *backend)
{
    if (worker) return FLIGHT_LOG_ARGUMENT;
    if (!backend || !backend->write) return FLIGHT_LOG_SKIPPED;
    sink = *backend;
    worker = xTaskCreateStatic(LogWorker_Run, "log", PLATFORM_LOG_STACK_WORDS,
                               NULL, PLATFORM_LOG_PRIORITY, task_stack, &task_storage);
    configASSERT(worker != NULL);
    latest.enabled = true;
    return FLIGHT_LOG_OK;
}

void LogWorker_ReadStatistics(LogWorkerStats *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = latest;
    taskEXIT_CRITICAL();
    out->producer_drops = App_GetLogDrops();
    if (worker)
    {
        out->stack_free_words = uxTaskGetStackHighWaterMark(worker);
        out->task_cycles = ulTaskGetRunTimeCounter(worker);
    }
}
