/* Host simulation of the actual polling loop, without MCU registers. */
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>
#define CAR_STM32F1XX_H
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t key) { assert(key==0); }
#include "app.c"
static uint32_t ms;
static bool armed, fault, remote, local;
static int16_t pl,pr;
static int32_t enc_l,enc_r;
static uint8_t black;
bool SysTick_Init(void) {return true;}
uint32_t SysTick_Millis(void) {return ms;}
void SysTick_Increment(void) {ms++;}
void Gray_Init(void) {}
uint8_t Gray_Read(void) {return (uint8_t)~black;}
bool Motor_Configure(const MotorWiring *w) {return w->swap_encoder_ab && w->right_encoder_sign==-1;}
void Motor_Init(void) {}
bool Motor_Arm(void) {armed=true;return true;}
void Motor_Stop(void) {pl=pr=0;}
void Motor_Disarm(void) {Motor_Stop();armed=false;}
void Motor_SetPWM(int16_t a,int16_t b) {assert(armed);pl=a;pr=b;}
void Encoder_GetCounts(int32_t *a,int32_t *b) {*a=enc_l;*b=enc_r;}
void DebugUart_Init(uint32_t baud) {assert(baud==115200);}
void DebugUart_Write(const char *s) {(void)s;}
void DebugUart_Poll(void) {}
void DebugUart_PutChar(char ch) {(void)ch;}
void DebugUart_Number(int32_t x) {(void)x;}
bool DebugUart_ReadByte(uint8_t *ch) {*ch='0';return local;}
void DebugUart_SetMirror(void (*p)(char),void (*q)(void),bool (*b)(void)) {(void)p;(void)q;(void)b;}
void VisionUart_Init(uint32_t baud) {assert(baud==115200);}
void VisionUart_PutChar(char ch) {(void)ch;}
void VisionUart_PollTx(void) {}
bool VisionUart_TxBusy(void) {return false;}
void VisionUart_GetSnapshot(VisionSnapshot *s) {s->has_received=remote;s->latest.flags=VISION_ESTOP;}
bool pa6_sonar_init(void) {return true;}
bool pa6_sonar_poll(uint32_t now,Pa6SonarReading *r) {
    if(now%40) return false;
    *r=(Pa6SonarReading){(Pa6SonarSensor)((now/40)%3),fault?PA6_SONAR_FAULT:PA6_SONAR_CLEAR,4000,now};
    return true;
}
static void advance(unsigned duration,uint8_t mask) {
    black=mask;
    while(duration--) {
        SysTick_Handler();
        if(ms%5==0) {enc_l+=pl/20;enc_r+=pr/20;}
        App_Poll();
    }
}
int main(void) {
    const char *result[]={"TARGET","ESTOP","ESTOP","RANGE","DEADLINE"};
    for(unsigned i=0;i<5;i++) {
        cal=(Cal){0}; ms=last_log=heartbeat=0; enc_l=enc_r=0;
        memset(seen,0,sizeof seen);
        driving=expired=cancel=fault=remote=local=false;
        App_Init();
        advance(1500,0); assert(cal.phase==CONFIRM && cal.mode==fixed_mode);
        advance(700,255); advance(5700,0);
        assert(!armed && cal.phase==COUNTDOWN);
        advance(150,0); const int a[]={0,-210,210,200,300},b[]={0,210,-210,300,200};
        assert(armed && pl==a[fixed_mode] && pr==b[fixed_mode]);
        if(i==1) remote=true;
        if(i==2) local=true;
        if(i==3) fault=true;
        if(i==4) {
            for(int j=0;j<61;j++) SysTick_Handler();
            assert(!armed && !pl && !pr);
        }
        advance(3500,0);
        assert(!armed && !pl && !pr && cal.phase==LOCKED);
        assert(!strcmp(cal.reason,result[i]));
    }
    puts("PASS polling, polarity, both stop inputs, sonar fault, interrupt watchdog");
}
