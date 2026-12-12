#include "sys_tick.h"
#include "stm32f1xx.h"

/* 默认使用芯片复位后的 8 MHz HSI；若配置 72 MHz PLL，同步修改此处即可。 */
const uint32_t SystemCoreClock = 8000000u;

static volatile uint32_t g_tick_ms;

bool SysTick_Init(void)
{
    g_tick_ms = 0u;
    return SysTick_Config(SystemCoreClock / 1000u) == 0u;
}

void SysTick_Increment(void)
{
    ++g_tick_ms;
}

uint32_t SysTick_Millis(void)
{
    return g_tick_ms;
}
