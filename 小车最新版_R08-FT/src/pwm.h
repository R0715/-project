#ifndef CAR_PWM_H
#define CAR_PWM_H

#include "stm32f1xx.h"

#include <stdbool.h>
uint32_t Pwm_Period(unsigned apb_shift);
void Pwm_Setup(TIM_TypeDef *timer, uint32_t period, uint32_t channels);
uint32_t Pwm_Compare(uint32_t period, uint32_t duty, bool inverted);

#endif
