#include "app.h"
#include "cal.h"
#include "debug_uart.h"
#include "gray.h"
#include "motor_stm32.h"
#include "pa6_sonar.h"
#include "sys_tick.h"
#include "vision_uart.h"
#include "stm32f1xx.h"

static Cal cal;
static Pa6SonarReading ranges[3];
static bool seen[3],cancel;
static volatile bool driving,expired;
static volatile uint32_t heartbeat;
static uint32_t last_log;

void SysTick_Handler(void)
{
    SysTick_Increment();
    if(driving && SysTick_Millis()-heartbeat>=60) {
        expired=true;
        Motor_Disarm();
        driving=false;
    }
}

static bool clear_at(uint32_t now)
{
    for(unsigned i=0;i<3;i++) {
        const Pa6SonarReading *r=&ranges[i];
        if(!seen[i] || now-r->sample_ms>260 || r->status==PA6_SONAR_FAULT ||
           (r->status==PA6_SONAR_ECHO && r->mm<350)) return false;
    }
    return true;
}
static void report(bool clear)
{
    static const char *const modes[]={"NONE","PIVOT_L","PIVOT_R","ARC_L","ARC_R"};
    static const char *const phases[]={"WHITE","CONFIRM","RELEASE","COUNTDOWN","RUN","SETTLE","LOCKED"};
    DebugUart_Write("CAL2 ");
    DebugUart_Write(modes[cal.mode]); DebugUart_PutChar(' ');
    DebugUart_Write(phases[cal.phase]);
    DebugUart_Write(" WHY="); DebugUart_Write(cal.reason?cal.reason:"-");
    DebugUart_Write(" MASK="); DebugUart_Number(cal.pattern);
    DebugUart_Write(" CLEAR="); DebugUart_Number(clear?1:0);
    DebugUart_Write(" ENC="); DebugUart_Number(cal.l);
    DebugUart_PutChar(','); DebugUart_Number(cal.r);
    DebugUart_Write("\r\n");
}
static _Noreturn void fail(const char *msg)
{
    Motor_Disarm();
    DebugUart_Write(msg);
    for(;;) DebugUart_Poll();
}
void App_Init(void)
{
    cal.mode=fixed_mode;
    const MotorWiring wiring={.swap_ab=false,.swap_encoder_ab=true,
        .left_drive_sign=-1,.right_drive_sign=1,.left_encoder_sign=1,.right_encoder_sign=-1};
    DebugUart_Init(115200);
    VisionUart_Init(115200);
    DebugUart_SetMirror(VisionUart_PutChar,VisionUart_PollTx,VisionUart_TxBusy);
    if(!Motor_Configure(&wiring)) fail("CAL2 MOTOR_ERROR\r\n");
    Motor_Init(); Motor_Disarm(); Gray_Init();
    if(!SysTick_Init() || !pa6_sonar_init()) fail("CAL2 INIT_ERROR\r\n");
    DebugUart_Write("CAL2 TURN ONLY R08-FT\r\n");
}
void App_Poll(void)
{
    DebugUart_Poll();
    uint32_t now=SysTick_Millis();
    Pa6SonarReading r;
    if(pa6_sonar_poll(now,&r)) { ranges[r.sensor]=r; seen[r.sensor]=true; }
    uint8_t ch;
    if(DebugUart_ReadByte(&ch) && ch=='0') cancel=true;
    VisionSnapshot s;
    VisionUart_GetSnapshot(&s);
    if(s.has_received && s.latest.flags==VISION_ESTOP) cancel=true;
    if(now-cal.last<5 && !cancel) return;
    int32_t l,rgt;
    Encoder_GetCounts(&l,&rgt);
    Phase prev=cal.phase;
    bool clear=clear_at(now);
    step(&cal,now,(uint8_t)~Gray_Read(),clear,cancel||expired,l,rgt);
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(expired && cal.phase!=LOCKED) {
        if(cal.phase!=SETTLE) { cal.phase=SETTLE; cal.since=now; }
        cal.reason="DEADLINE";
    }
    if(cal.phase==RUN) {
        if(prev!=RUN && !Motor_Arm()) {
            cal.phase=SETTLE; cal.since=now; cal.reason="ARM";
            Motor_Disarm();
        } else {
            heartbeat=now; driving=true;
            Motor_SetPWM(cal.left,cal.right);
        }
    } else {
        if(prev==RUN) Motor_Stop();
        if(cal.phase==LOCKED && prev!=LOCKED) Motor_Disarm();
        driving=false;
    }
    __set_PRIMASK(key);
    if(prev!=cal.phase || now-last_log>=(cal.phase==RUN?100u:500u)) {
        last_log=now; report(clear);
    }
}
