/* R08-FT passive straight-roll calibration. Replaces app.c completely.
 * No motor driver, PWM, gray start logic or command dispatcher is linked. */
#include "app.h"
#include "debug_uart.h"
#include "stm32f1xx.h"
#include "sys_tick.h"
#include "vision_uart.h"

static uint16_t prev_l, prev_r;
static uint32_t left, right, last_report;
static bool first;

static void encoder(TIM_TypeDef *t)
{
    t->CR1=0; t->CR2=0; t->CCER=0; t->DIER=0;
    t->PSC=0; t->ARR=UINT16_MAX;
    t->CCMR1=0x8181u; /* Match the race firmware's two input filters. */
    t->CCER=TIM_CCER_CC1E | TIM_CCER_CC2E;
    t->SMCR=TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    t->EGR=TIM_EGR_UG;
    t->CNT=0; t->SR=0;
    t->CR1=TIM_CR1_CEN;
}

void SysTick_Handler(void) { SysTick_Increment(); }

void App_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    (void)RCC->APB2ENR;
    /* Preload low before changing PA0/1/8/11 to GPIO outputs, never AF. */
    GPIOA->BSRR=((1u<<0)|(1u<<1)|(1u<<8)|(1u<<11))<<16;
    GPIOA->CRL=(GPIOA->CRL & ~0xffu) | 0x22u;
    GPIOA->CRH=(GPIOA->CRH & ~0xf00fu) | 0x2002u;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    AFIO->MAPR=(AFIO->MAPR & ~(AFIO_MAPR_TIM3_REMAP|AFIO_MAPR_TIM4_REMAP|
                 AFIO_MAPR_SWJ_CFG_Msk)) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
    GPIOA->CRL=(GPIOA->CRL & 0x00ffffffu) | 0x44000000u;
    GPIOB->CRL=(GPIOB->CRL & 0x00ffffffu) | 0x44000000u;
    encoder(TIM3); encoder(TIM4);
    prev_l=prev_r=0;
    left=right=last_report=0; first=true;
    DebugUart_Init(115200);
    VisionUart_Init(115200);
    /* The RDK connection only transmits logs in this image. */
    USART2->CR1=USART_CR1_UE | USART_CR1_TE;
    DebugUart_SetMirror(VisionUart_PutChar,VisionUart_PollTx,VisionUart_TxBusy);
    if(!SysTick_Init()) {
        DebugUart_Write("CAL2 STRAIGHT ERROR=SYSTICK\r\n");
        for(;;) DebugUart_Poll();
    }
    DebugUart_Write("CAL2 STRAIGHT BOOT DRIVE=OFF\r\n");
}

static int32_t delta(uint16_t a,uint16_t b)
{
    uint16_t d=(uint16_t)(a-b);
    return d<=INT16_MAX ? (int32_t)d : (int32_t)d-65536;
}

void App_Poll(void)
{
    DebugUart_Poll();
    uint16_t l=(uint16_t)TIM4->CNT, r=(uint16_t)TIM3->CNT;
    left+=(uint32_t)delta(l,prev_l);
    right-=(uint32_t)delta(r,prev_r);
    prev_l=l; prev_r=r;
    uint32_t now=SysTick_Millis();
    if(!first && now-last_report<100u) return;
    /* Legacy RDK resets its stale fault state only on a WAIT prefix. */
    if(first || now/1000u!=last_report/1000u)
        DebugUart_Write("WAIT CENTERED LINE CAL2 STRAIGHT DRIVE=OFF\r\n");
    first=false; last_report=now;
    DebugUart_Write("AVOID=OFF CAL2 STRAIGHT DRIVE=OFF MS=");
    DebugUart_Number((int32_t)now);
    DebugUart_Write(" ENC="); DebugUart_Number((int32_t)left);
    DebugUart_PutChar(','); DebugUart_Number((int32_t)right);
    DebugUart_Write("\r\n");
}
