#include "stm32f1xx.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#undef TIM3
#undef TIM4
#undef RCC
#undef GPIOA
#undef GPIOB
#undef AFIO
#undef USART2
static TIM_TypeDef t3,t4;
static RCC_TypeDef clocks;
static GPIO_TypeDef a,b;
static AFIO_TypeDef af;
static USART_TypeDef serial;
#define TIM3 (&t3)
#define TIM4 (&t4)
#define RCC (&clocks)
#define GPIOA (&a)
#define GPIOB (&b)
#define AFIO (&af)
#define USART2 (&serial)
#include "modes/STRAIGHT.c"

static uint32_t ms;
static char logbuf[16384];
bool SysTick_Init(void) {ms=0; return true;}
void SysTick_Increment(void) {ms++;}
uint32_t SysTick_Millis(void) {return ms;}
void DebugUart_Init(uint32_t baud) {assert(baud==115200);}
void VisionUart_Init(uint32_t baud) {assert(baud==115200); serial.CR1=USART_CR1_RE|USART_CR1_RXNEIE;}
void VisionUart_PutChar(char ch) {(void)ch;}
void VisionUart_PollTx(void) {}
bool VisionUart_TxBusy(void) {return false;}
void DebugUart_SetMirror(void (*p)(char),void (*q)(void),bool (*busy)(void)) {
    assert(p==VisionUart_PutChar && q==VisionUart_PollTx && busy==VisionUart_TxBusy);
}
void DebugUart_Poll(void) {}
void DebugUart_Write(const char *s) {
    assert(strlen(logbuf)+strlen(s)<sizeof logbuf);
    strcat(logbuf,s);
}
void DebugUart_PutChar(char ch) {DebugUart_Write((char[]){ch,0});}
void DebugUart_Number(int32_t n) {char str[20];snprintf(str,sizeof str,"%d",(int)n);DebugUart_Write(str);}
static void verify_idle(void) {
    assert((a.CRL&0xffu)==0x22u && (a.CRH&0xf00fu)==0x2002u);
    assert(a.BSRR==0x09030000u);
    assert(!(clocks.APB2ENR&RCC_APB2ENR_TIM1EN) && !(clocks.APB1ENR&RCC_APB1ENR_TIM2EN));
    assert(serial.CR1==(USART_CR1_UE|USART_CR1_TE));
}
int main(void) {
    a.CRL=a.CRH=0xffffffffu;
    App_Init(); App_Poll(); verify_idle();
    assert(strstr(logbuf,"MS=0 ENC=0,0"));
    /* Black active-low sensors, continuous incoming bytes. */
    a.IDR=b.IDR=0;
    for(int i=0;i<6000;i++) {
        serial.DR=(uint32_t)i&255u;
        SysTick_Handler(); App_Poll(); verify_idle();
    }
    assert(strstr(logbuf,"MS=6000 ENC=0,0"));
    for(unsigned i=1;i<=70000;i++) {
        t4.CNT=(uint16_t)i; t3.CNT=(uint16_t)(0u-i);
        if(i%100==0) SysTick_Handler();
        App_Poll();
    }
    assert(strstr(logbuf,"MS=6700 ENC=70000,70000"));
    App_Init(); App_Poll(); verify_idle();
    t4.CNT=65530; t3.CNT=7; ms=100; App_Poll();
    assert(strstr(logbuf,"MS=100 ENC=-6,-7"));
    puts("PASS STRAIGHT: idle pins, 6s all black, RX disabled, reset, signed wrap, telemetry");
}
