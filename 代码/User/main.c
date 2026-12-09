#include "car_config.h"
#include "debug_uart.h"
#include "motor_stm32.h"
#include "r08_avoidance.h"
#include "sys_tick.h"
#include "vision_uart.h"

static const char *state_name(CarState state)
{
    switch (state) {
    case CAR_WAIT_READY:      return "WAIT_SONAR";
    case CAR_START_SEEK:      return "START_SEEK";
    case CAR_FOLLOW:          return "FOLLOW";
    case CAR_CHECK_OBSTACLE:  return "CHECK_OBS";
    case CAR_TURN_OUT:        return "TURN_OUT";
    case CAR_OFFSET:          return "OFFSET";
    case CAR_ALIGN_TO_TRACK:  return "ALIGN";
    case CAR_PASS:            return "PASS";
    case CAR_TURN_HOME:       return "TURN_HOME";
    case CAR_REJOIN:          return "REJOIN";
    case CAR_FINISH_CREEP:    return "FINISH_CREEP";
    case CAR_FINISHED:        return "FINISHED";
    case CAR_STOPPED:         return "STOPPED";
    }
    return "UNKNOWN";
}

static void print_range(const char *label, const CarRange *range)
{
    DebugUart_Write(label);
    switch (range->status) {
    case RANGE_ECHO:
        DebugUart_Number((int32_t)range->mm);
        DebugUart_Write("mm");
        break;
    case RANGE_CLEAR:
        DebugUart_Write(">4000mm");
        break;
    case RANGE_FAULT:
        DebugUart_Write("NO_ECHO");
        break;
    case RANGE_PENDING:
        DebugUart_Write("WAIT");
        break;
    }
}

static void print_telemetry(uint8_t black_mask)
{
    const CarDrive *status = r08_avoidance_status();
    int32_t enc_l = 0;
    int32_t enc_r = 0;
    Encoder_GetCounts(&enc_l, &enc_r);

    DebugUart_Write("STATE=");
    DebugUart_Write(state_name(status->controller.state));
    if (status->controller.state == CAR_STOPPED) {
        DebugUart_Write("(");
        DebugUart_Number((int32_t)status->controller.stop_reason);
        DebugUart_Write(")");
    }
    DebugUart_Write(" | BLACK=");
    for (unsigned i = 0u; i < 8u; ++i) {
        DebugUart_PutChar((black_mask & (1u << i)) != 0u ? '1' : '0');
    }
    print_range(" | L=", &status->controller.range[CAR_LEFT]);
    print_range(" F=", &status->controller.range[CAR_FRONT]);
    print_range(" R=", &status->controller.range[CAR_RIGHT]);
    DebugUart_Write(" | ENC=");
    DebugUart_Number(enc_l);
    DebugUart_PutChar(',');
    DebugUart_Number(enc_r);

    VisionSnapshot vis;
    VisionUart_GetSnapshot(&vis);
    const uint32_t now_ms = SysTick_Millis();
    if (VisionUart_IsFresh(&vis, now_ms, VISION_UART_DEFAULT_TIMEOUT_MS)) {
        DebugUart_Write(" | VIS=OK(spd=");
        DebugUart_Number((int32_t)vis.latest.speed_hint);
        DebugUart_Write(",obs=");
        DebugUart_Number((int32_t)vis.latest.obs_side);
        DebugUart_Write(",off=");
        DebugUart_Number((int32_t)vis.latest.line_offset);
        DebugUart_Write(",fin=");
        DebugUart_Number((vis.latest.flags & VISION_FLAG_FINISH_LINE) != 0u ? 1 : 0);
        DebugUart_Write(",rx=");
        DebugUart_Number((int32_t)vis.rx_frames);
        DebugUart_PutChar(')');
    } else {
        DebugUart_Write(" | VIS=TIMEOUT(rx=");
        DebugUart_Number((int32_t)vis.rx_frames);
        DebugUart_Write(",bad=");
        DebugUart_Number((int32_t)vis.bad_checksums);
        DebugUart_PutChar(')');
    }
    DebugUart_Write("\r\n");
}

int main(void)
{
    static const MotorWiring motor_wiring = {
        .swap_ab = CAR_MOTOR_SWAP_AB,
        .left_drive_sign = CAR_LEFT_DRIVE_SIGN,
        .right_drive_sign = CAR_RIGHT_DRIVE_SIGN,
        .left_encoder_sign = CAR_LEFT_ENCODER_SIGN,
        .right_encoder_sign = CAR_RIGHT_ENCODER_SIGN,
    };
    static const CarConfig car_config = {
        .cruise_mm_s = CAR_CRUISE_SPEED_MM_S,
        .bypass_mm_s = CAR_BYPASS_SPEED_MM_S,
        .wheel_track_mm = CAR_WHEEL_TRACK_MM,
        .diagonal_mm = CAR_DIAGONAL_MM,
        .clearance_run_mm = CAR_CLEARANCE_RUN_MM,
        .start_seek_mm = CAR_START_SEEK_MM,
        .finish_min_mm = CAR_FINISH_MIN_MM,
        .finish_roll_mm = CAR_FINISH_ROLL_MM,
        .finish_window_mm = CAR_FINISH_WINDOW_MM,
    };
    static const CarDriveConfig drive_config = {
        .left_counts_per_turn = CAR_LEFT_COUNTS_PER_TURN,
        .right_counts_per_turn = CAR_RIGHT_COUNTS_PER_TURN,
        .wheel_circumference_mm = CAR_WHEEL_CIRCUMFERENCE_MM,
        .pwm_limit = CAR_DRIVE_PWM_LIMIT,
    };

    /* 1. 初始化调试串口、视觉串口(USART2)与 1 ms 系统时基 */
    DebugUart_Init(CAR_DEBUG_BAUD_RATE);
    if (!SysTick_Init() || !Motor_Configure(&motor_wiring)) {
        DebugUart_Write("ERR: SysTick or Motor_Configure failed\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }
    VisionUart_Init(115200u);

    /* 2. 初始化电机 PWM、正交编码器、八路灰度与三路超声波状态机 */
    Motor_Init();
    r08_gray_init();
    if (!r08_avoidance_init(&car_config, &drive_config, SysTick_Millis())) {
        Motor_Disarm();
        DebugUart_Write("ERR: Ultrasonic DWT timer init failed\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }

    /* 3. 标定参数齐备时自动解锁电机；未填每圈脉冲数时保持安全锁定只输出遥测 */
    if (CAR_LEFT_COUNTS_PER_TURN != 0u && CAR_RIGHT_COUNTS_PER_TURN != 0u) {
        (void)Motor_Arm();
        DebugUart_Write("\r\nR08 Car Ready | ARMED (Auto Mode)\r\n");
    } else {
        Motor_Disarm();
        DebugUart_Write("\r\nR08 Car Ready | DISARMED (Set COUNTS_PER_TURN in car_config.h)\r\n");
    }

    /* 4. 非阻塞主循环：采样灰度 -> 推进超声波测距与 10 ms 闭环控制 -> 串口状态输出 */
    uint32_t last_telemetry_ms = 0u;
    for (;;) {
        const uint32_t now_ms = SysTick_Millis();
        const uint8_t black_mask = r08_gray_mask(CAR_GRAY_BLACK_IS_HIGH, CAR_GRAY_CH1_IS_LEFT);

        r08_avoidance_poll(now_ms, black_mask);

        uint8_t rx_cmd = 0u;
        if (DebugUart_ReadByte(&rx_cmd) && rx_cmd == '0') {
            Motor_Disarm();
            DebugUart_Write("MANUAL_STOP\r\n");
        }

        if (now_ms - last_telemetry_ms >= CAR_TELEMETRY_PERIOD_MS) {
            last_telemetry_ms = now_ms;
            print_telemetry(black_mask);
        }
        DebugUart_Poll();
    }
}
