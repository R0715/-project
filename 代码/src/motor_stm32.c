#include "motor_stm32.h"
#include "stm32f1xx.h"

#if MOTOR_PWM_LIMIT < 1 || MOTOR_PWM_LIMIT > 1000
#error "MOTOR_PWM_LIMIT must be in the range 1 to 1000"
#endif
#if MOTOR_PINOUT == MOTOR_PINOUT_WHEELTEC && MOTOR_PWM_LIMIT > 400
#error "Wheeltec bare-board PWM is limited to 400 per mille"
#endif
#if MOTOR_SLOW_DECAY != 0 && MOTOR_SLOW_DECAY != 1
#error "MOTOR_SLOW_DECAY must be 0 or 1"
#endif
#if MOTOR_BRAKE_ON_STOP != 0 && MOTOR_BRAKE_ON_STOP != 1
#error "MOTOR_BRAKE_ON_STOP must be 0 or 1"
#endif
#ifndef WHEELTEC_AIN1_PA8
#define WHEELTEC_AIN1_PA8 0
#endif
#if WHEELTEC_AIN1_PA8 && MOTOR_PINOUT != MOTOR_PINOUT_WHEELTEC
#error "WHEELTEC_AIN1_PA8 requires the WheelTec bench map"
#endif

enum { PWM_HZ = 10000, GPIO_FLOATING = 0x4, GPIO_OUTPUT = 0x2, GPIO_PWM = 0xA };

typedef struct {
    GPIO_TypeDef *port;
    volatile uint32_t *ccr;
    const TIM_TypeDef *timer;
    uint8_t pin;
} PwmPin;

typedef struct { PwmPin in1, in2; } Bridge;
typedef struct { TIM_TypeDef *timer; GPIO_TypeDef *port; uint8_t pha, phb; } Encoder;

#if MOTOR_PINOUT == MOTOR_PINOUT_R08
static const Bridge bridge_a = {{GPIOA, &TIM1->CCR1, TIM1, 8}, {GPIOA, &TIM2->CCR1, TIM2, 0}};
static const Bridge bridge_b = {{GPIOA, &TIM2->CCR2, TIM2, 1}, {GPIOA, &TIM1->CCR4, TIM1, 11}};
static const Encoder enc_a = {TIM3, GPIOA, 6, 7};
static const Encoder enc_b = {TIM4, GPIOB, 6, 7};
#elif MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
/* R08 J5 方案 B (整排调头): J5-1(PA8)=BIN2, J5-2(PA0)=BIN1, J5-3(PA1)=AIN2, J5-4(PA11)=AIN1 */
static const Bridge bridge_a = {{GPIOA, &TIM1->CCR4, TIM1, 11}, {GPIOA, &TIM2->CCR2, TIM2, 1}};
static const Bridge bridge_b = {{GPIOA, &TIM2->CCR1, TIM2, 0}, {GPIOA, &TIM1->CCR1, TIM1, 8}};
static const Encoder enc_a = {TIM3, GPIOA, 6, 7};
static const Encoder enc_b = {TIM4, GPIOB, 6, 7};
#elif MOTOR_PINOUT == MOTOR_PINOUT_WHEELTEC
#if WHEELTEC_AIN1_PA8
static const Bridge bridge_a = {{GPIOA, &TIM1->CCR1, TIM1, 8}, {GPIOA, &TIM3->CCR2, TIM3, 7}};
#else
static const Bridge bridge_a = {{GPIOA, &TIM3->CCR1, TIM3, 6}, {GPIOA, &TIM3->CCR2, TIM3, 7}};
#endif
static const Bridge bridge_b = {{GPIOB, &TIM3->CCR3, TIM3, 0}, {GPIOB, &TIM3->CCR4, TIM3, 1}};
static const Encoder enc_a = {TIM2, GPIOA, 0, 1};
/* TIM4 captures PB6/PB7 in CH1/CH2 order. The harness marks PB7 as E2A. */
static const Encoder enc_b = {TIM4, GPIOB, 7, 6};
#else
#error "Unknown motor pinout"
#endif

static MotorWiring wiring;
static bool wiring_configured;
static bool initialized;
static volatile bool armed;
static int8_t direction_a, direction_b;
static uint16_t prev_a, prev_b;
static uint32_t total_a, total_b;

static void gpio_mode(GPIO_TypeDef *port, unsigned pin, uint32_t mode)
{
    volatile uint32_t *const config = pin < 8u ? &port->CRL : &port->CRH;
    const unsigned shift = (pin % 8u) * 4u;
    *config = (*config & ~(0xFu << shift)) | (mode << shift);
}

static void pin_output_level(const PwmPin *pin, bool high)
{
    const uint32_t mask = 1u << pin->pin;
    pin->port->BSRR = high ? mask : (mask << 16u);
    gpio_mode(pin->port, pin->pin, GPIO_OUTPUT);
}

static void bridge_idle(const Bridge *bridge, bool brake)
{
    pin_output_level(&bridge->in1, brake);
    pin_output_level(&bridge->in2, brake);
}

static uint32_t timer_hz(unsigned apb_shift)
{
    const unsigned ppre = (RCC->CFGR >> apb_shift) & 7u;
    return ppre < 4u ? SystemCoreClock : SystemCoreClock >> (ppre - 4u);
}

static void pwm_setup(TIM_TypeDef *timer, uint32_t period, uint32_t channels)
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

static void encoder_setup(const Encoder *encoder)
{
    TIM_TypeDef *const timer = encoder->timer;
    gpio_mode(encoder->port, encoder->pha, GPIO_FLOATING);
    gpio_mode(encoder->port, encoder->phb, GPIO_FLOATING);
    timer->CR1 = 0;
    timer->CR2 = 0;
    timer->CCER = 0;
    timer->DIER = 0;
    timer->PSC = 0;
    timer->ARR = UINT16_MAX;
    /* Both direct timer inputs. ICxF=0x8 needs six samples at fDTS/8. */
    timer->CCMR1 = 0x8181u;
    timer->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    timer->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1; /* Quadrature x4. */
    timer->EGR = TIM_EGR_UG;
    timer->CNT = 0;
    timer->SR = 0;
    timer->CR1 = TIM_CR1_CEN;
}

static bool valid_sign(int8_t sign)
{
    return sign == 1 || sign == -1;
}

bool Motor_Configure(const MotorWiring *config)
{
    if (initialized || !config || !valid_sign(config->left_drive_sign) ||
        !valid_sign(config->right_drive_sign) || !valid_sign(config->left_encoder_sign) ||
        !valid_sign(config->right_encoder_sign)) {
        return false;
    }
    wiring = *config;
    wiring_configured = true;
    return true;
}

void Motor_Init(void)
{
    initialized = false;
    armed = false;
    if (!wiring_configured) {
        wiring = (MotorWiring){
            MOTOR_PINOUT == MOTOR_PINOUT_WHEELTEC,
            MOTOR_PINOUT == MOTOR_PINOUT_WHEELTEC,
            1, 1, 1, 1
        };
        wiring_configured = true;
    }
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    (void)RCC->APB2ENR;
    bridge_idle(&bridge_a, false);
    bridge_idle(&bridge_b, false);
    direction_a = 0;
    direction_b = 0;

    const uint32_t apb1_period = timer_hz(8) / PWM_HZ;
    if (apb1_period < 2u || apb1_period > UINT16_MAX) {
        return;
    }
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    const uint32_t old_mapr = AFIO->MAPR;
    const uint32_t remap = 0u;
    AFIO->MAPR = (old_mapr & ~(AFIO_MAPR_TIM1_REMAP | AFIO_MAPR_TIM2_REMAP |
                              AFIO_MAPR_TIM3_REMAP | AFIO_MAPR_TIM4_REMAP |
                              AFIO_MAPR_SWJ_CFG_Msk)) | remap | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
#if MOTOR_PINOUT == MOTOR_PINOUT_R08 || MOTOR_PINOUT == MOTOR_PINOUT_R08_FT || WHEELTEC_AIN1_PA8
    const uint32_t apb2_period = timer_hz(11) / PWM_HZ;
    if (apb2_period < 2u || apb2_period > UINT16_MAX) {
        return;
    }
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    TIM1->BDTR = 0;
    TIM1->RCR = 0;
    const uint32_t tim1_channels = WHEELTEC_AIN1_PA8 ? TIM_CCER_CC1E :
                                                     TIM_CCER_CC1E | TIM_CCER_CC4E;
    pwm_setup(TIM1, apb2_period, tim1_channels);
    TIM1->BDTR = TIM_BDTR_MOE;
#endif
#if MOTOR_PINOUT == MOTOR_PINOUT_R08 || MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    pwm_setup(TIM2, apb1_period, TIM_CCER_CC1E | TIM_CCER_CC2E);
#else
    const uint32_t tim3_channels = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E |
                                   (WHEELTEC_AIN1_PA8 ? 0u : TIM_CCER_CC1E);
    pwm_setup(TIM3, apb1_period, tim3_channels);
#endif
    encoder_setup(&enc_a);
    encoder_setup(&enc_b);
    prev_a = (uint16_t)enc_a.timer->CNT;
    prev_b = (uint16_t)enc_b.timer->CNT;
    total_a = 0;
    total_b = 0;
    initialized = true;
}

bool Motor_Arm(void)
{
    if (!initialized) {
        return false;
    }
    armed = true;
    Motor_Stop();
    return true;
}

void Motor_Disarm(void)
{
    armed = false;
    if (initialized) {
        Motor_Stop();
    }
}

static void set_bridge(const Bridge *bridge, int8_t *previous, int32_t command)
{
    if (command == 0) {
        bridge_idle(bridge, armed && MOTOR_BRAKE_ON_STOP != 0);
        *previous = 0;
        return;
    }

    const int8_t direction = command > 0 ? 1 : -1;
    const PwmPin pin = (direction > 0) != (MOTOR_SLOW_DECAY != 0) ? bridge->in1 :
                                                                    bridge->in2;
    const uint32_t requested = (uint32_t)(direction * command);
    const uint32_t duty = requested > MOTOR_PWM_LIMIT ? MOTOR_PWM_LIMIT : requested;
    const uint32_t period = pin.timer->ARR + 1u;
    const uint32_t drive_ticks = (period * duty + 500u) / 1000u;
    const uint32_t compare = MOTOR_SLOW_DECAY ? period - drive_ticks : drive_ticks;
    if (*previous != direction) {
        bridge_idle(bridge, MOTOR_SLOW_DECAY != 0);
        *pin.ccr = compare;
        gpio_mode(pin.port, pin.pin, GPIO_PWM);
        *previous = direction;
        return;
    }
    *pin.ccr = compare;
}

void Motor_SetPWM(int16_t left, int16_t right)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (armed) {
        const int32_t l = (int32_t)left * wiring.left_drive_sign;
        const int32_t r = (int32_t)right * wiring.right_drive_sign;
        set_bridge(&bridge_a, &direction_a, wiring.swap_ab ? r : l);
        set_bridge(&bridge_b, &direction_b, wiring.swap_ab ? l : r);
    }
    __set_PRIMASK(mask);
}

void Motor_Stop(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (initialized) {
        set_bridge(&bridge_a, &direction_a, 0);
        set_bridge(&bridge_b, &direction_b, 0);
    }
    __set_PRIMASK(mask);
}

static uint8_t encoder_levels(const Encoder *encoder)
{
    const uint32_t pins = encoder->port->IDR;
    return (uint8_t)(((pins >> encoder->pha) & 1u) | (((pins >> encoder->phb) & 1u) << 1u));
}

MotorFeedback Motor_ReadFeedback(void)
{
    if (!initialized) {
        return (MotorFeedback){0};
    }
    return (MotorFeedback){
        (uint16_t)enc_a.timer->CNT, (uint16_t)enc_b.timer->CNT,
        encoder_levels(&enc_a), encoder_levels(&enc_b)
    };
}

static int32_t counter_delta(uint16_t count, uint16_t previous)
{
    const uint16_t difference = (uint16_t)(count - previous);
    return difference <= INT16_MAX ? (int32_t)difference : (int32_t)difference - 65536;
}

void Encoder_GetCounts(int32_t *left, int32_t *right)
{
    const MotorFeedback feedback = Motor_ReadFeedback();
    total_a += (uint32_t)counter_delta(feedback.count_a, prev_a);
    total_b += (uint32_t)counter_delta(feedback.count_b, prev_b);
    prev_a = feedback.count_a;
    prev_b = feedback.count_b;
    const uint32_t l = wiring.swap_encoder_ab ? total_b : total_a;
    const uint32_t r = wiring.swap_encoder_ab ? total_a : total_b;
    *left = (int32_t)(wiring.left_encoder_sign > 0 ? l : 0u - l);
    *right = (int32_t)(wiring.right_encoder_sign > 0 ? r : 0u - r);
}
