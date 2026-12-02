#include "platform.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32g474xx.h"

#define PLATFORM_FAULT_MAGIC           0x4E564654UL
#define PLATFORM_IWDG_START            0xCCCCU
#define PLATFORM_IWDG_UNLOCK           0x5555U
#define PLATFORM_IWDG_RELOAD           0xAAAAU
#define PLATFORM_IWDG_DIV32            3U
#define PLATFORM_IWDG_RELOAD_COUNT     499U
#define PLATFORM_IWDG_SETUP_TIMEOUT_US 20000U
#define PLATFORM_US_PER_SECOND         1000000U

_Static_assert(PLATFORM_CORE_HZ % PLATFORM_US_PER_SECOND == 0, "clock conversion must be exact");

static DiagnosticClock cycle_clock;
static uint32_t reset_flags;
static struct
{
    uint32_t magic;
    uint32_t inverse;
    PlatformFault fault;
} volatile retained_fault __attribute__((section(".noinit")));

uint64_t Platform_GetCycles(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint64_t cycles = Diagnostics_ExtendCycles(&cycle_clock, DWT->CYCCNT);
    __set_PRIMASK(primask);
    return cycles;
}

uint64_t Platform_GetTimeUs(void)
{
    return Platform_GetCycles() / (PLATFORM_CORE_HZ / PLATFORM_US_PER_SECOND);
}

void Platform_RefreshWatchdog(void)
{
    IWDG->KR = PLATFORM_IWDG_RELOAD;
}

PlatformInitResult Platform_Init(void)
{
    reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    if ((reset_flags & RCC_CSR_BORRSTF) != 0U)
    {
        retained_fault.magic = 0U;
    }
    SystemCoreClockUpdate();
    if (SystemCoreClock != PLATFORM_CORE_HZ)
    {
        return PLATFORM_INIT_CLOCK_ERROR;
    }
    NVIC_SetPriorityGrouping(0U);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    uint32_t initial = DWT->CYCCNT;
    for (unsigned i = 0; i < 8U; ++i)
    {
        __NOP();
    }
    if (initial == DWT->CYCCNT)
    {
        return PLATFORM_INIT_CLOCK_ERROR;
    }
    IWDG->KR = PLATFORM_IWDG_START;
    IWDG->KR = PLATFORM_IWDG_UNLOCK;
    IWDG->PR = PLATFORM_IWDG_DIV32;
    IWDG->RLR = PLATFORM_IWDG_RELOAD_COUNT;
    uint64_t start_us = Platform_GetTimeUs();
    while ((IWDG->SR & (IWDG_SR_RVU | IWDG_SR_PVU)) != 0U)
    {
        if (Platform_GetTimeUs() - start_us > PLATFORM_IWDG_SETUP_TIMEOUT_US)
        {
            return PLATFORM_INIT_WATCHDOG_ERROR;
        }
    }
    Platform_RefreshWatchdog();
    return PLATFORM_INIT_OK;
}

/* Called only at startup, before scheduling. The health task publishes the snapshot. */
void Platform_ReadBootInfo(PlatformHealth *info)
{
    info->reset_flags = reset_flags;
    if (retained_fault.magic == PLATFORM_FAULT_MAGIC && retained_fault.inverse == ~PLATFORM_FAULT_MAGIC)
    {
        info->last_fault = retained_fault.fault;
    }
}

static void Platform_RecordFaultAndReset(uint32_t kind) __attribute__((noreturn));
static void Platform_RecordFaultAndReset(uint32_t kind)
{
    __disable_irq();
    retained_fault.magic = 0U;
    retained_fault.fault.fault_kind = kind;
    retained_fault.fault.active_vector = __get_IPSR();
    retained_fault.fault.configurable_faults = SCB->CFSR;
    retained_fault.fault.hard_faults = SCB->HFSR;
    retained_fault.fault.memory_address = SCB->MMFAR;
    retained_fault.fault.bus_address = SCB->BFAR;
    retained_fault.fault.main_sp = __get_MSP();
    retained_fault.fault.process_sp = __get_PSP();
    retained_fault.inverse = ~PLATFORM_FAULT_MAGIC;
    __DMB();
    retained_fault.magic = PLATFORM_FAULT_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

void HardFault_Handler(void)
{
    Platform_RecordFaultAndReset(1U);
}

void Platform_Halt(void)
{
    Platform_RecordFaultAndReset(2U);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    Platform_RecordFaultAndReset(3U);
}
