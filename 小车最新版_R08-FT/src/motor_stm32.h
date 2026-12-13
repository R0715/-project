#ifndef MOTOR_STM32_H
#define MOTOR_STM32_H

#include <stdbool.h>
#include "motor.h"

/* 实测 MG310 + D157B(AT8236) 需用慢衰减可靠起转，默认启用慢衰减。 */
#ifndef MOTOR_SLOW_DECAY
#define MOTOR_SLOW_DECAY 1
#endif

#ifndef MOTOR_PWM_LIMIT
#define MOTOR_PWM_LIMIT 340
#endif

#ifndef MOTOR_BRAKE_ON_STOP
#define MOTOR_BRAKE_ON_STOP 1
#endif

typedef struct {
    bool swap_ab;
    bool swap_encoder_ab;
    int8_t left_drive_sign;
    int8_t right_drive_sign;
    int8_t left_encoder_sign;
    int8_t right_encoder_sign;
} MotorWiring;

typedef struct {
    uint16_t count_a;
    uint16_t count_b;
    uint8_t level_a;
    uint8_t level_b;
} MotorFeedback;

/* 在 Motor_Init() 之前配置左右轮通道映射与正负号极性。 */
bool Motor_Configure(const MotorWiring *wiring);
bool Motor_Arm(void);
void Motor_Disarm(void);
MotorFeedback Motor_ReadFeedback(void);

#endif
