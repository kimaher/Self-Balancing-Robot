// Replaces the kit's BSP/Delay/delay.c. The kit's version stops and restarts SysTick for
// every delay, but SysTick is FreeRTOS's clock now. This one only reads the CPU's cycle
// counter, so any number of tasks and interrupts can use it at the same time.
//
// These keep the CPU busy while waiting. In a task, use vTaskDelay() for anything longer
// than a few microseconds, so that other tasks can run.
#include "delay.h"  // the kit's

#define CYCLES_PER_US 72

// The kit's CMSIS version is too old to have names for these.
#define DWT_CTRL   (*(volatile uint32_t*)0xE0001000)
#define DWT_CYCCNT (*(volatile uint32_t*)0xE0001004)  // goes up by 1 every clock cycle

void delay_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1;
}

void delay_us(uint32_t us)
{
    const uint32_t start = DWT_CYCCNT;
    // Also right when the counter starts again at 0 in between.
    while (DWT_CYCCNT - start < us * CYCLES_PER_US)
    {
    }
}

void delay_ms(uint16_t ms)
{
    while (ms > 0)
    {
        delay_us(1000);
        ms--;
    }
}
