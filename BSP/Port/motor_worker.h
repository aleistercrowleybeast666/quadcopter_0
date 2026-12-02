#ifndef __MOTOR_WORKER_H
#define __MOTOR_WORKER_H

#include "motor_pool.h"

typedef struct
{
    uint32_t pool_full, dma_errors, invalid_blocks, sequence_gaps, late_blocks;
    uint32_t stack_free_words;
    uint64_t max_processing_cycles, max_queue_delay_us, task_cycles;
    bool enabled;
} MotorWorkerStats;

/* Initialization only, before IRQs/scheduler. Copies the board's validated
 * commissioning profile into private storage; a NULL calibration disables ADC. */
MotorResult MotorWorker_Init(const BoardConfig *board, const MotorProfile *calibration);
/* A single board producer may acquire from a task or RTOS-safe ISR. Only call
 * submit/cancel after DMA writes to the lease have ceased. Submit consumes the
 * lease, even on bad metadata. When full, drop/count the new block. */
MotorPoolResult MotorWorker_Acquire(MotorLease *lease);
MotorPoolResult MotorWorker_SubmitFromIsr(const MotorLease *lease, const MotorDmaBlock *block);
MotorPoolResult MotorWorker_AbortFromIsr(const MotorLease *lease);
bool MotorWorker_ReadMeasurements(MotorMeasurements *out);
void MotorWorker_ReadStatistics(MotorWorkerStats *stats);

#endif
