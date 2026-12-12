#ifndef CAR_SYS_TICK_H
#define CAR_SYS_TICK_H

#include <stdbool.h>
#include <stdint.h>

/* 初始化 1 ms 系统滴答定时器（SysTick）。 */
bool SysTick_Init(void);

/* 在 stm32f1xx_it.c 的 SysTick_Handler() 中每 1 ms 调用一次。 */
void SysTick_Increment(void);

/* 获取自启动以来单调递增的毫秒数（等价于 HAL_GetTick()）。 */
uint32_t SysTick_Millis(void);

#endif
