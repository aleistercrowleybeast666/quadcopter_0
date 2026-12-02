#include "motor_pool.h"

static MotorSlot *MotorPool_GetWriter(MotorPool *pool, const MotorLease *lease)
{
    if (!pool || !lease || lease->slot >= MOTOR_POOL_SLOTS) return NULL;
    MotorSlot *slot = &pool->slots[lease->slot];
    return slot->state == MOTOR_SLOT_FILLING && slot->generation == lease->generation &&
           slot->frames == lease->frames ? slot : NULL;
}

MotorPoolResult MotorPool_Acquire(MotorPool *pool, MotorLease *lease)
{
    if (!pool || !lease) return MOTOR_POOL_INVALID;
    *lease = (MotorLease){0};
    for (unsigned i = 0; i < MOTOR_POOL_SLOTS; ++i)
    {
        MotorSlot *slot = &pool->slots[i];
        if (slot->state != MOTOR_SLOT_FREE) continue;
        slot->state = MOTOR_SLOT_FILLING;
        ++slot->generation;
        *lease = (MotorLease){.frames=slot->frames, .generation=slot->generation, .slot=(uint8_t)i};
        return MOTOR_POOL_OK;
    }
    return MOTOR_POOL_BUSY;
}

MotorPoolResult MotorPool_Seal(MotorPool *pool, const MotorLease *lease, const MotorDmaBlock *block)
{
    MotorSlot *slot = MotorPool_GetWriter(pool, lease);
    if (!slot) return MOTOR_POOL_INVALID;
    if (!block || block->frames != lease->frames || !block->count || block->count > MOTOR_POOL_FRAMES)
    {
        slot->state = MOTOR_SLOT_FREE;
        return MOTOR_POOL_INVALID;
    }
    slot->block = *block;
    slot->state = MOTOR_SLOT_QUEUED;
    return MOTOR_POOL_OK;
}

MotorPoolResult MotorPool_Cancel(MotorPool *pool, const MotorLease *lease)
{
    MotorSlot *slot = MotorPool_GetWriter(pool, lease);
    if (!slot) return MOTOR_POOL_INVALID;
    slot->state = MOTOR_SLOT_FREE;
    return MOTOR_POOL_OK;
}

MotorDmaBlock *MotorPool_BeginRead(MotorPool *pool, unsigned index)
{
    if (!pool || index >= MOTOR_POOL_SLOTS || pool->slots[index].state != MOTOR_SLOT_QUEUED) return NULL;
    pool->slots[index].state = MOTOR_SLOT_PROCESSING;
    return &pool->slots[index].block;
}

void MotorPool_EndRead(MotorPool *pool, unsigned index)
{
    if (pool && index < MOTOR_POOL_SLOTS && pool->slots[index].state == MOTOR_SLOT_PROCESSING)
        pool->slots[index].state = MOTOR_SLOT_FREE;
}
