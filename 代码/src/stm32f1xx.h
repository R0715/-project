#ifndef CAR_STM32F1XX_H
#define CAR_STM32F1XX_H

#include <stdint.h>

/*
 * STM32F103xB (Cortex-M3) minimal CMSIS register map for standalone builds.
 * In Keil MDK or STM32CubeIDE projects that already provide official CMSIS
 * stm32f1xx.h, place the IDE's CMSIS include path ahead of Start/ or define
 * USE_EXTERNAL_CMSIS.
 */
#ifdef USE_EXTERNAL_CMSIS
#include_next "stm32f1xx.h"
#else

typedef struct {
    volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR;
} GPIO_TypeDef;

typedef struct {
    volatile uint32_t EVCR, MAPR, EXTICR[4], RESERVED0, MAPR2;
} AFIO_TypeDef;

typedef struct {
    volatile uint32_t IMR, EMR, RTSR, FTSR, SWIER, PR;
} EXTI_TypeDef;

typedef struct {
    volatile uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR;
} RCC_TypeDef;

typedef struct {
    volatile uint32_t ACR, KEYR, OPTKEYR, SR, CR, AR;
} FLASH_TypeDef;

typedef struct {
    volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR;
} USART_TypeDef;

typedef struct {
    volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER;
    volatile uint32_t CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR;
} TIM_TypeDef;

typedef struct {
    volatile uint32_t DHCSR, DCRSR, DCRDR, DEMCR;
} CoreDebug_Type;

typedef struct {
    volatile uint32_t CTRL, CYCCNT;
} DWT_Type;

typedef struct {
    volatile uint32_t CTRL, LOAD, VAL, CALIB;
} SysTick_Type;

#define TIM2      ((TIM_TypeDef *)0x40000000u)
#define TIM3      ((TIM_TypeDef *)0x40000400u)
#define TIM4      ((TIM_TypeDef *)0x40000800u)
#define USART2    ((USART_TypeDef *)0x40004400u)
#define AFIO      ((AFIO_TypeDef *)0x40010000u)
#define EXTI      ((EXTI_TypeDef *)0x40010400u)
#define GPIOA     ((GPIO_TypeDef *)0x40010800u)
#define GPIOB     ((GPIO_TypeDef *)0x40010C00u)
#define TIM1      ((TIM_TypeDef *)0x40012C00u)
#define USART1    ((USART_TypeDef *)0x40013800u)
#define RCC       ((RCC_TypeDef *)0x40021000u)
#define FLASH     ((FLASH_TypeDef *)0x40022000u)
#define DWT       ((DWT_Type *)0xE0001000u)
#define SysTick   ((SysTick_Type *)0xE000E010u)
#define CoreDebug ((CoreDebug_Type *)0xE000EDF0u)

#define AFIO_MAPR_TIM1_REMAP          (3u << 6)
#define AFIO_MAPR_TIM2_REMAP          (3u << 8)
#define AFIO_MAPR_TIM3_REMAP          (3u << 10)
#define AFIO_MAPR_TIM3_REMAP_PARTIAL  (2u << 10)
#define AFIO_MAPR_TIM4_REMAP          (1u << 12)
#define AFIO_MAPR_SWJ_CFG_Msk         (7u << 24)
#define AFIO_MAPR_SWJ_CFG_JTAGDISABLE (2u << 24)

#define RCC_APB2ENR_AFIOEN            (1u << 0)
#define RCC_APB2ENR_IOPAEN            (1u << 2)
#define RCC_APB2ENR_IOPBEN            (1u << 3)
#define RCC_APB2ENR_TIM1EN            (1u << 11)
#define RCC_APB2ENR_USART1EN          (1u << 14)

#define RCC_APB1ENR_TIM2EN            (1u << 0)
#define RCC_APB1ENR_TIM3EN            (1u << 1)
#define RCC_APB1ENR_TIM4EN            (1u << 2)
#define RCC_APB1ENR_USART2EN          (1u << 17)

#define TIM_CR1_CEN                   (1u << 0)
#define TIM_EGR_UG                    (1u << 0)
#define TIM_SMCR_SMS_0                (1u << 0)
#define TIM_SMCR_SMS_1                (1u << 1)
#define TIM_CCER_CC1E                 (1u << 0)
#define TIM_CCER_CC2E                 (1u << 4)
#define TIM_CCER_CC3E                 (1u << 8)
#define TIM_CCER_CC4E                 (1u << 12)
#define TIM_BDTR_MOE                  (1u << 15)

#define USART_SR_PE                   (1u << 0)
#define USART_SR_FE                   (1u << 1)
#define USART_SR_NE                   (1u << 2)
#define USART_SR_ORE                  (1u << 3)
#define USART_SR_RXNE                 (1u << 5)
#define USART_SR_TXE                  (1u << 7)
#define USART_CR1_RE                  (1u << 2)
#define USART_CR1_TE                  (1u << 3)
#define USART_CR1_RXNEIE              (1u << 5)
#define USART_CR1_UE                  (1u << 13)

#define FLASH_SR_BSY                  (1u << 0)
#define FLASH_SR_PGERR                (1u << 2)
#define FLASH_SR_WRPRTERR             (1u << 4)
#define FLASH_SR_EOP                  (1u << 5)
#define FLASH_CR_PG                   (1u << 0)
#define FLASH_CR_PER                  (1u << 1)
#define FLASH_CR_STRT                 (1u << 6)
#define FLASH_CR_LOCK                 (1u << 7)
#define FLASH_KEY1                    0x45670123u
#define FLASH_KEY2                    0xCDEF89ABu

#define DWT_CTRL_CYCCNTENA_Msk        (1u << 0)
#define CoreDebug_DEMCR_TRCENA_Msk    (1u << 24)
#define SysTick_CTRL_ENABLE_Msk       (1u << 0)
#define SysTick_CTRL_TICKINT_Msk      (1u << 1)
#define SysTick_CTRL_CLKSOURCE_Msk    (1u << 2)

enum { EXTI1_IRQn = 7, EXTI9_5_IRQn = 23, USART2_IRQn = 38, EXTI15_10_IRQn = 40 };
extern const uint32_t SystemCoreClock;

static inline void NVIC_EnableIRQ(unsigned irq)
{
    volatile uint32_t *const iser = (volatile uint32_t *)0xE000E100u;
    iser[irq / 32u] = 1u << (irq % 32u);
}

static inline uint32_t SysTick_Config(uint32_t ticks)
{
    if (ticks == 0u || ticks - 1u > 0x00FFFFFFu) {
        return 1u;
    }
    SysTick->LOAD = ticks - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
    return 0u;
}

static inline void __NOP(void)
{
    __asm__ volatile ("nop");
}

static inline uint32_t __get_PRIMASK(void)
{
    uint32_t mask;
    __asm__ volatile ("mrs %0, primask" : "=r"(mask));
    return mask;
}

static inline void __disable_irq(void)
{
    __asm__ volatile ("cpsid i" ::: "memory");
}

static inline void __set_PRIMASK(uint32_t mask)
{
    __asm__ volatile ("msr primask, %0" :: "r"(mask) : "memory");
}

#endif /* USE_EXTERNAL_CMSIS */
#endif /* CAR_STM32F1XX_H */
