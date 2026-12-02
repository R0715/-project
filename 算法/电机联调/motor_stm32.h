#ifndef MOTOR_STM32_H
#define MOTOR_STM32_H

#include <stdbool.h>
#include "../motor.h"

#ifndef MOTOR_SLOW_DECAY
#define MOTOR_SLOW_DECAY 0
#endif

#ifndef MOTOR_PWM_LIMIT
#define MOTOR_PWM_LIMIT 1000
#endif

#ifndef MOTOR_BRAKE_ON_STOP
#define MOTOR_BRAKE_ON_STOP 1
#endif

typedef struct {
    bool swap_ab;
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

/* Configure wheel mapping and signs before Motor_Init(). Call from one context. */
bool Motor_Configure(const MotorWiring *wiring);
bool Motor_Arm(void);
void Motor_Disarm(void);
MotorFeedback Motor_ReadFeedback(void);

#endif
