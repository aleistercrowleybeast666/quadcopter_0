#include "motor_worker.h"
#include "platform.h"
#include "scheduler_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "stm32g474xx.h"

static MotorPool pool;
static MotorProfile profile;
static MotorSampler sampler;
static MotorMeasurements latest;
static bool has_latest;
static MotorWorkerStats stats;
static StaticTask_t task_storage;
static StackType_t worker_stack[PLATFORM_MOTOR_STACK_WORDS];
static TaskHandle_t worker;
static StaticQueue_t queue_storage;
static uint8_t queue_items[MOTOR_POOL_SLOTS];
static QueueHandle_t ready_queue;
static uint64_t enqueued_us[MOTOR_POOL_SLOTS];

static void MotorWorker_Count(uint32_t *counter)
{
    if (*counter < UINT32_MAX) ++*counter;
}

static void MotorWorker_Run(void *arg)
{
    (void)arg;
    for (;;)
    {
        uint8_t index;
        if (xQueueReceive(ready_queue, &index, portMAX_DELAY) != pdPASS) continue;
        taskENTER_CRITICAL();
        MotorDmaBlock *block = MotorPool_BeginRead(&pool, index);
        uint64_t queued_us = enqueued_us[index];
        taskEXIT_CRITICAL();
        configASSERT(block != NULL);
        uint64_t start_cycles = Platform_GetCycles();
        uint64_t start_us = start_cycles / (PLATFORM_CORE_HZ / 1000000U);
        MotorMeasurements measurements;
        MotorResult result = MotorSampler_ProcessBlock(&sampler, block, &measurements);
        uint64_t end_cycles = Platform_GetCycles();
        uint64_t processing_cycles = end_cycles - start_cycles;
        uint64_t period_us = (uint64_t)block->count * sampler.step_us;
        uint64_t queue_delay_us = start_us - queued_us;
        uint64_t end_us = end_cycles / (PLATFORM_CORE_HZ / 1000000U);

        taskENTER_CRITICAL();
        if (processing_cycles > stats.max_processing_cycles) stats.max_processing_cycles = processing_cycles;
        if (queue_delay_us > stats.max_queue_delay_us) stats.max_queue_delay_us = queue_delay_us;
        if (end_us - queued_us > period_us) MotorWorker_Count(&stats.late_blocks);
        if (result != MOTOR_OK) MotorWorker_Count(&stats.invalid_blocks);
        stats.sequence_gaps = sampler.lost_blocks;
        has_latest = result == MOTOR_OK;
        if (has_latest) latest = measurements;
        MotorPool_EndRead(&pool, index);
        taskEXIT_CRITICAL();
    }
}

MotorResult MotorWorker_Init(const BoardConfig *board, const MotorProfile *calibration)
{
    if (worker || !board) return MOTOR_INVALID;
    if (!board->adc_calibrated || !calibration) return MOTOR_UNAVAILABLE;
    profile = *calibration;
    if (MotorSampler_Init(&sampler, &profile) != MOTOR_OK ||
        profile.current_rate_hz / profile.publish_hz > MOTOR_POOL_FRAMES) return MOTOR_UNAVAILABLE;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i)
        if (sampler.current_a_per_count[i] <= 0) return MOTOR_UNAVAILABLE;
    ready_queue = xQueueCreateStatic(MOTOR_POOL_SLOTS, sizeof(uint8_t), queue_items, &queue_storage);
    configASSERT(ready_queue != NULL);
    worker = xTaskCreateStatic(MotorWorker_Run, "adc", PLATFORM_MOTOR_STACK_WORDS, NULL,
                              PLATFORM_MOTOR_PRIORITY, worker_stack, &task_storage);
    configASSERT(worker != NULL);
    stats.enabled = true;
    return MOTOR_OK;
}

MotorPoolResult MotorWorker_Acquire(MotorLease *lease)
{
    if (!lease) return MOTOR_POOL_INVALID;
    if (!worker)
    {
        *lease = (MotorLease){0};
        return MOTOR_POOL_DISABLED;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    MotorPoolResult result = MotorPool_Acquire(&pool, lease);
    if (result == MOTOR_POOL_BUSY) MotorWorker_Count(&stats.pool_full);
    __set_PRIMASK(primask);
    return result;
}

MotorPoolResult MotorWorker_SubmitFromIsr(const MotorLease *lease, const MotorDmaBlock *block)
{
    if (!worker) return MOTOR_POOL_DISABLED;
    MotorPoolResult result = MotorPool_Seal(&pool, lease, block);
    if (result != MOTOR_POOL_OK)
    {
        MotorWorker_Count(&stats.invalid_blocks);
        return result;
    }
    /* The just-sealed slot cannot already be in the queue; queue capacity equals the pool. */
    enqueued_us[lease->slot] = Platform_GetTimeUs();
    BaseType_t wake = pdFALSE;
    BaseType_t posted = xQueueSendFromISR(ready_queue, &lease->slot, &wake);
    configASSERT(posted == pdPASS);
    portYIELD_FROM_ISR(wake);
    return MOTOR_POOL_OK;
}

MotorPoolResult MotorWorker_AbortFromIsr(const MotorLease *lease)
{
    if (!worker) return MOTOR_POOL_DISABLED;
    MotorWorker_Count(&stats.dma_errors);
    return MotorPool_Cancel(&pool, lease);
}

bool MotorWorker_ReadMeasurements(MotorMeasurements *out)
{
    if (!out || !worker) return false;
    taskENTER_CRITICAL();
    bool valid = has_latest;
    if (valid) *out = latest;
    taskEXIT_CRITICAL();
    return valid;
}

void MotorWorker_ReadStatistics(MotorWorkerStats *out)
{
    if (!out) return;
    taskENTER_CRITICAL();
    *out = stats;
    taskEXIT_CRITICAL();
    if (worker)
    {
        out->stack_free_words = uxTaskGetStackHighWaterMark(worker);
        out->task_cycles = ulTaskGetRunTimeCounter(worker);
    }
}
