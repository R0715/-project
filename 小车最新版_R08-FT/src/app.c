#include "app.h"
#include "car_config.h"
#include "gray.h"
#include "control.h"
#include "blackbox.h"
#include "telemetry.h"
#include "debug_uart.h"
#include "vision_uart.h"
#include "sys_tick.h"

static _Noreturn void init_failed(const char *message)
{
    DebugUart_Write(message);
    for (;;) {
        DebugUart_Poll();
    }
}

void App_Init(void)
{
    const MotorWiring wiring = {
        .swap_ab = false,
        .swap_encoder_ab = true,
        .left_drive_sign = -1,
        .right_drive_sign = 1,
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        .left_encoder_sign = PA6_ENCODER_LEFT_SIGN,
        .right_encoder_sign = PA6_ENCODER_RIGHT_SIGN,
#else
        .left_encoder_sign = 1,
        .right_encoder_sign = 1,
#endif
    };
    DebugUart_Init(115200);
    VisionUart_Init(115200u);
    DebugUart_SetMirror(VisionUart_PutChar, VisionUart_PollTx, VisionUart_TxBusy);
    if (!Motor_Configure(&wiring)) {
        init_failed("STOP MOTOR_CONFIG\r\n");
    }
    Motor_Init();
    Gray_Init();
    Control_Init();
    if (!SysTick_Init()) {
        init_failed("STOP SYSTICK\r\n");
    }
#if PA6_AVOIDANCE
    Control_ResetAvoidance();
    if (!pa6_sonar_init()) {
        init_failed("STOP SONAR_INIT\r\n");
    }
#endif
    Telemetry_Init();
#if PA6_AVOIDANCE && defined(FLASH)
    DebugUart_Flush();
    Blackbox_Dump();
#endif
}

void App_Poll(void)
{
    const uint32_t now = SysTick_Millis();
#if PA6_AVOIDANCE
    Control_PollSonar(now);
#if defined(FLASH)
    Blackbox_PollCommand(Control_Status().state);
#endif
#endif
    Control_Step(now);
    const ControlStatus status = Control_Status();
#if PA6_AVOIDANCE && defined(FLASH)
    Blackbox_Update(now, &status);
#endif
    Telemetry_Update(now, &status);
    DebugUart_Poll();
}
