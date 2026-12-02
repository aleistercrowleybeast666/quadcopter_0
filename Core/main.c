#include "Application/app.h"
#include "BSP/Port/platform.h"
#include "BSP/Port/scheduler_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

typedef struct
{
    uint64_t sample_us;
    uint32_t sequence;
} PlatformSample;

static StaticTask_t control_task_storage;
static StaticTask_t health_task_storage;
static StackType_t control_stack[PLATFORM_CONTROL_STACK_WORDS];
static StackType_t health_stack[PLATFORM_HEALTH_STACK_WORDS];
static TaskHandle_t control_task;
static TaskHandle_t health_task;
static QueueHandle_t sample_queue;
static StaticQueue_t queue_storage;
static uint8_t sample_slot[sizeof(PlatformSample)];
static uint32_t sample_sequence;
static volatile bool received_interrupt;
static volatile uint64_t first_event_us;
static DiagnosticTiming control_timing;
static uint32_t overwritten_samples;
static bool timing_fault;
static volatile PlatformHealth latest_health;

void Platform_NotifyControlFromIsr(uint64_t sample_us)
{
    if (control_task == NULL)
    {
        return;
    }
    BaseType_t wake = pdFALSE;
    if (!received_interrupt)
    {
        first_event_us = Platform_GetTimeUs();
        received_interrupt = true;
    }
    PlatformSample event = {.sample_us = sample_us, .sequence = ++sample_sequence};
    xQueueOverwriteFromISR(sample_queue, &event, &wake);
    vTaskNotifyGiveFromISR(control_task, &wake);
    portYIELD_FROM_ISR(wake);
}

static void Platform_RunControl(void *argument)
{
    const BoardConfig *board = argument;
    uint32_t period_us = 1000000U / board->hz.rate;
    uint32_t last_sequence = 0;
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        PlatformSample event;
        if (xQueueReceive(sample_queue, &event, 0) == pdPASS)
        {
            uint32_t skipped = event.sequence - last_sequence - 1U;
            last_sequence = event.sequence;
            if (skipped > UINT32_MAX - overwritten_samples)
            {
                overwritten_samples = UINT32_MAX;
            }
            else
            {
                overwritten_samples += skipped;
            }
            uint64_t start_us = Platform_GetTimeUs();
            MotorMeasurements motors;
            bool have_motors = MotorWorker_ReadMeasurements(&motors);
            App_ProcessControl(event.sample_us, start_us, have_motors ? &motors : NULL);
            if (Diagnostics_RecordCycle(&control_timing, period_us,
                                        event.sample_us, start_us, Platform_GetTimeUs()) ==
                DIAGNOSTIC_TIMING_INVALID)
            {
                timing_fault = true;
            }
        }
    }
}

static void Platform_UpdateResources(PlatformHealth *snapshot)
{
    static uint64_t last_total_cycles;
    static uint64_t last_idle_cycles;
    snapshot->control_stack_free_words = uxTaskGetStackHighWaterMark(control_task);
    snapshot->health_stack_free_words = uxTaskGetStackHighWaterMark(health_task);
    snapshot->idle_stack_free_words = uxTaskGetStackHighWaterMark(xTaskGetIdleTaskHandle());
    snapshot->control_cycles = ulTaskGetRunTimeCounter(control_task);
    snapshot->health_cycles = ulTaskGetRunTimeCounter(health_task);
    MotorWorker_ReadStatistics(&snapshot->motor_worker);
    LogWorker_ReadStatistics(&snapshot->log_worker);
    uint64_t idle = ulTaskGetIdleRunTimeCounter();
    uint64_t total = Platform_GetCycles();
    uint64_t interval = total - last_total_cycles;
    uint64_t idle_interval = idle - last_idle_cycles;
    snapshot->cpu_load_valid = interval > 0U && idle_interval <= interval;
    if (snapshot->cpu_load_valid)
    {
        snapshot->cpu_busy_permille = (uint16_t)(((interval - idle_interval) * 1000U) / interval);
    }
    last_total_cycles = total;
    last_idle_cycles = idle;
}

static void Platform_RunHealth(void *argument)
{
    const BoardConfig *board = argument;
    TickType_t health_period = configTICK_RATE_HZ / board->hz.health;
    PlatformHealth snapshot = {0};
    Platform_ReadBootInfo(&snapshot);
    TickType_t last_wake = xTaskGetTickCount();
    uint64_t last_resource_us = 0;
    bool watchdog_inhibited = false;
    for (;;)
    {
        /* The control task is the sole timing writer. Take one coherent snapshot
         * including the ISR's first-event time before testing the heartbeat. */
        taskENTER_CRITICAL();
        uint64_t now_us = Platform_GetTimeUs();
        snapshot.control_timing = control_timing;
        snapshot.overwritten_samples = overwritten_samples;
        uint64_t heartbeat_us = control_timing.has_sample ? control_timing.sample_us : first_event_us;
        snapshot.control_stale = timing_fault || (received_interrupt &&
            !Diagnostics_IsFresh(heartbeat_us, now_us, board->limits.control_timeout_us));
        taskEXIT_CRITICAL();
        App_ProcessHealth(now_us);
        watchdog_inhibited |= snapshot.control_stale;
        if (!watchdog_inhibited)
        {
            Platform_RefreshWatchdog();
        }
        if (now_us - last_resource_us >= PLATFORM_RESOURCE_PERIOD_US)
        {
            Platform_UpdateResources(&snapshot);
            last_resource_us = now_us;
        }
        snapshot.timestamp_us = now_us;
        taskENTER_CRITICAL();
        latest_health = snapshot;
        taskEXIT_CRITICAL();
        xTaskDelayUntil(&last_wake, health_period);
    }
}

void Platform_ReadHealth(PlatformHealth *snapshot)
{
    if (snapshot != NULL)
    {
        taskENTER_CRITICAL();
        *snapshot = latest_health;
        taskEXIT_CRITICAL();
    }
}

void Platform_StartScheduler(const BoardConfig *board, const MotorProfile *motor_calibration,
                             const LogWorkerBackend *log_backend)
{
    configASSERT(board != NULL && board->hz.rate && board->hz.health &&
                 configTICK_RATE_HZ % board->hz.health == 0U && board->limits.control_timeout_us);
    /* Unassigned ADC inputs keep the optional worker disabled. Freshness checks
     * and the basic control path remain available without motor measurements. */
    (void)MotorWorker_Init(board, motor_calibration);
    (void)LogWorker_Init(log_backend);
    sample_queue = xQueueCreateStatic(1U, sizeof(PlatformSample), sample_slot, &queue_storage);
    control_task = xTaskCreateStatic(Platform_RunControl, "control", PLATFORM_CONTROL_STACK_WORDS,
                                    (void *)board, PLATFORM_CONTROL_PRIORITY, control_stack, &control_task_storage);
    health_task = xTaskCreateStatic(Platform_RunHealth, "health", PLATFORM_HEALTH_STACK_WORDS,
                                   (void *)board, PLATFORM_HEALTH_PRIORITY, health_stack, &health_task_storage);
    configASSERT(sample_queue != NULL && control_task != NULL && health_task != NULL);
    vTaskStartScheduler();
    Platform_Halt();
}

int main(void)
{
    if (Platform_Init() != PLATFORM_INIT_OK)
    {
        Platform_Halt();
    }
    App_InitLocked();
    Platform_StartScheduler(Board_GetConfig(BOARD_UNASSIGNED), NULL, NULL);
}

/* The ST reset handler calls newlib's __libc_init_array. Bare-metal C has
 * no platform constructors to run in its legacy _init hook. */
void _init(void)
{
}
