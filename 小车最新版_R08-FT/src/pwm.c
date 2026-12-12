#include "pwm.h"

enum { PWM_HZ = 10000 };

uint32_t Pwm_Period(unsigned apb_shift)
{
    const unsigned ppre = (RCC->CFGR >> apb_shift) & 7u;
    const uint32_t hz = ppre < 4u ? SystemCoreClock : SystemCoreClock >> (ppre - 4u);
    return hz / PWM_HZ;
}

uint32_t Pwm_Compare(uint32_t period, uint32_t duty, bool inverted)
{
    const uint32_t ticks = (period * duty + 500u) / 1000u;
    return inverted ? period - ticks : ticks;
}

void Pwm_Setup(TIM_TypeDef *timer, uint32_t period, uint32_t channels)
{
    timer->CR1 = 0;
    timer->CR2 = 0;
    timer->SMCR = 0;
    timer->DIER = 0;
    timer->CCER = 0;
    timer->PSC = 0;
    timer->ARR = period - 1u;
    timer->CCR1 = 0;
    timer->CCR2 = 0;
    timer->CCR3 = 0;
    timer->CCR4 = 0;
    /* PWM mode 1. A channel is connected to its GPIO only while it modulates. */
    timer->CCMR1 = 0x6060u;
    timer->CCMR2 = 0x6060u;
    timer->EGR = TIM_EGR_UG;
    timer->SR = 0;
    timer->CCER = channels;
    timer->CR1 = TIM_CR1_CEN;
}
