#include <assert.h>
#include "../src/pwm.h"

const uint32_t SystemCoreClock = 8000000u;

int main(void)
{
    TIM_TypeDef timer = {0};
    Pwm_Setup(&timer, 800, TIM_CCER_CC1E);
    assert(timer.ARR == 799 && timer.CCER == TIM_CCER_CC1E);
    assert(timer.CCR1 == 0 && timer.CR1 == TIM_CR1_CEN);
    for (unsigned duty = 0; duty <= 1000; ++duty) {
        unsigned ticks = (800 * duty + 500) / 1000;
        assert(Pwm_Compare(800, duty, false) == ticks);
        assert(Pwm_Compare(800, duty, true) == 800 - ticks);
    }
}
