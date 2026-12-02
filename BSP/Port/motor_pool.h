#ifndef __MOTOR_POOL_H
#define __MOTOR_POOL_H

#include "motor_sampling.h"

#define MOTOR_POOL_SLOTS 3U
#define MOTOR_POOL_FRAMES 100U

typedef struct
{
    MotorCaptureSample *frames;
    uint32_t generation;
    uint8_t slot;
} MotorLease;

typedef enum
{
    MOTOR_SLOT_FREE, MOTOR_SLOT_FILLING, MOTOR_SLOT_QUEUED, MOTOR_SLOT_PROCESSING
} MotorSlotState;

typedef struct
{
    MotorCaptureSample frames[MOTOR_POOL_FRAMES];
    MotorDmaBlock block;
    uint32_t generation;
    MotorSlotState state;
} MotorSlot;

typedef struct
{
    MotorSlot slots[MOTOR_POOL_SLOTS];
} MotorPool;

typedef enum
{
    MOTOR_POOL_OK, MOTOR_POOL_BUSY, MOTOR_POOL_INVALID, MOTOR_POOL_DISABLED
} MotorPoolResult;

/* Caller serializes the short state transitions. Only FILLING frames are writable. */
MotorPoolResult MotorPool_Acquire(MotorPool *pool, MotorLease *lease);
MotorPoolResult MotorPool_Seal(MotorPool *pool, const MotorLease *lease, const MotorDmaBlock *block);
MotorPoolResult MotorPool_Cancel(MotorPool *pool, const MotorLease *lease);
MotorDmaBlock *MotorPool_BeginRead(MotorPool *pool, unsigned slot);
void MotorPool_EndRead(MotorPool *pool, unsigned slot);

#endif
