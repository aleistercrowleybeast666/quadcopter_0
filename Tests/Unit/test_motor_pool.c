#include "BSP/Port/motor_pool.h"
#include <assert.h>

int main(void)
{
    static MotorPool pool;
    MotorLease a, b, c, d;
    assert(MotorPool_Acquire(&pool, &a) == MOTOR_POOL_OK);
    assert(MotorPool_Acquire(&pool, &b) == MOTOR_POOL_OK);
    assert(MotorPool_Acquire(&pool, &c) == MOTOR_POOL_OK);
    assert(MotorPool_Acquire(&pool, &d) == MOTOR_POOL_BUSY);
    MotorDmaBlock block = {.frames=a.frames, .count=MOTOR_POOL_FRAMES};
    assert(MotorPool_Seal(&pool, &a, &block) == MOTOR_POOL_OK);
    assert(MotorPool_Seal(&pool, &a, &block) == MOTOR_POOL_INVALID);
    assert(MotorPool_Cancel(&pool, &a) == MOTOR_POOL_INVALID);
    MotorPool_EndRead(&pool, a.slot);
    assert(MotorPool_BeginRead(&pool, a.slot)->frames == a.frames);
    assert(!MotorPool_BeginRead(&pool, a.slot));
    assert(MotorPool_Acquire(&pool, &d) == MOTOR_POOL_BUSY);
    MotorPool_EndRead(&pool, a.slot);
    assert(MotorPool_Acquire(&pool, &d) == MOTOR_POOL_OK);
    assert(d.frames == a.frames && d.generation != a.generation);
    assert(MotorPool_Cancel(&pool, &a) == MOTOR_POOL_INVALID);
    block.count = MOTOR_POOL_FRAMES + 1;
    assert(MotorPool_Seal(&pool, &d, &block) == MOTOR_POOL_INVALID);
    assert(MotorPool_Acquire(&pool, &d) == MOTOR_POOL_OK);
    assert(MotorPool_Cancel(&pool, &d) == MOTOR_POOL_OK);
    assert(MotorPool_Cancel(&pool, &b) == MOTOR_POOL_OK);
    assert(MotorPool_Cancel(&pool, &c) == MOTOR_POOL_OK);
    return 0;
}
