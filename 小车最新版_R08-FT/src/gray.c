#include "gray.h"
#include "line_follow.h"
#include "motor.h"
#include "stm32f1xx.h"

void Gray_Init(void)
{
    /* Motor_Init enables both ports and frees PA15 from JTAG, retaining SWD. */
    volatile uint32_t *const registers[] = {
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
        &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRL,
        &GPIOA->CRL, &GPIOA->CRL, &GPIOA->CRH, &GPIOA->CRH
#else
        &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH,
        &GPIOB->CRL, &GPIOA->CRL, &GPIOA->CRH, &GPIOA->CRH
#endif
    };
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    const unsigned pins[] = {10, 11, 8, 1, 4, 5, 12, 15};
#else
    const unsigned pins[] = {10, 11, 8, 9, 5, 5, 12, 15};
#endif
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; ++i) {
        const unsigned shift = 4u * (pins[i] % 8u);
        *registers[i] = (*registers[i] & ~(0xFu << shift)) | (0x4u << shift);
    }
}

uint8_t Gray_Read(void)
{
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    return line_follow_pack_r08_ft((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
#else
    return line_follow_pack_r03((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
#endif
}
