#include "stm32f1xx_it.h"
#include "r08_avoidance.h"
#include "sys_tick.h"

/* 1 ms 系统滴答中断：推进全局毫秒时基。 */
void SysTick_Handler(void)
{
    SysTick_Increment();
}

/* 右侧超声波 Echo（PB1 / EXTI1）双边沿回波计时中断。 */
void EXTI1_IRQHandler(void)
{
    r08_avoidance_echo_irq(1u << 1);
}

/* 左侧（PB13 / EXTI13）与正前（PB15 / EXTI15）超声波双边沿回波计时中断。 */
void EXTI15_10_IRQHandler(void)
{
    r08_avoidance_echo_irq((1u << 13) | (1u << 15));
}
