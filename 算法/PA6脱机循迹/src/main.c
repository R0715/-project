#include "debug_uart.h"
#include "line_follow.h"
#include "motor_stm32.h"
#include "stm32f1xx.h"
#include "sys_tick.h"

#if MOTOR_PINOUT != MOTOR_PINOUT_WHEELTEC
#error "This firmware requires the PA6 motor pinout"
#endif

#if !defined(CH1_IS_LEFT) || (CH1_IS_LEFT != 0 && CH1_IS_LEFT != 1)
#error "Set CH1_IS_LEFT to match the installed sensor"
#endif

enum {
    TRACK_BASE_PERCENT = 28,
    TRACK_MAX_PERCENT = 34,
    SENSOR_STARTUP_MS = 5000,
    CENTERED_START_MS = 300,
    CENTER_TOLERANCE_MM = 12,
    SAMPLE_MS = 10,
    CONTROL_DEADLINE_MS = 60,
    ENCODER_WINDOW_MS = 20,
    ENCODER_MAX_COUNTS_PER_MS = 8,
    REPORT_MS = 500
};

_Static_assert(MOTOR_PWM_LIMIT == TRACK_MAX_PERCENT * 10, "PWM limit mismatch");

typedef enum {
    WAITING, DRIVING, LINE_LOST, LINE_AMBIGUOUS, MOTOR_ERROR, ENCODER_RATE, CONTROL_TIMEOUT
} RunState;

static volatile RunState run_state;
static volatile uint32_t last_control_ms;
static uint32_t centered_since_ms;
static uint32_t last_encoder_ms;
static int32_t previous_left, previous_right;
static LineFollowConfig config;
static LineFollowState line_state;
static LineFollowResult line;

static void stop(RunState fault)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (run_state == DRIVING) {
        Motor_SetPWM(0, 0);
        run_state = fault;
    }
    __set_PRIMASK(mask);
}

void SysTick_Handler(void)
{
    SysTick_Increment();
    if (run_state == DRIVING && SysTick_Millis() - last_control_ms >= CONTROL_DEADLINE_MS) {
        stop(CONTROL_TIMEOUT);
    }
}

static void gray_inputs_init(void)
{
    /* Motor_Init enables both ports and frees PA15 from JTAG, retaining SWD. */
    volatile uint32_t *const registers[] = {
        &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH,
        &GPIOB->CRL, &GPIOA->CRL, &GPIOA->CRH, &GPIOA->CRH
    };
    const unsigned pins[] = {10, 11, 8, 9, 5, 5, 12, 15};
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; ++i) {
        const unsigned shift = 4u * (pins[i] % 8u);
        *registers[i] = (*registers[i] & ~(0xFu << shift)) | (0x4u << shift);
    }
}

static void configure_line_follow(void)
{
    config = line_follow_default_config(false, CH1_IS_LEFT != 0);
    config.base_percent = TRACK_BASE_PERCENT;
    config.max_percent = TRACK_MAX_PERCENT;
    config.kp = 0.25f;
    config.search_timeout_ms = 0;
    line_follow_reset(&line_state);
}

static uint32_t movement_counts(int32_t count, int32_t previous)
{
    const uint32_t delta = (uint32_t)count - (uint32_t)previous;
    return delta > INT32_MAX ? 0u - delta : delta;
}

static void check_encoders(uint32_t now)
{
    const uint32_t elapsed = now - last_encoder_ms;
    if (elapsed < ENCODER_WINDOW_MS) {
        return;
    }
    int32_t left, right;
    Encoder_GetCounts(&left, &right);
    const uint32_t limit = elapsed * ENCODER_MAX_COUNTS_PER_MS;
    if (movement_counts(left, previous_left) > limit ||
        movement_counts(right, previous_right) > limit) {
        stop(ENCODER_RATE);
    }
    previous_left = left;
    previous_right = right;
    last_encoder_ms = now;
}

static void start_if_centered(uint32_t now)
{
    if (now < SENSOR_STARTUP_MS || line.status != LINE_FOLLOW_TRACKING ||
        line.error_mm < -CENTER_TOLERANCE_MM || line.error_mm > CENTER_TOLERANCE_MM) {
        centered_since_ms = 0;
        return;
    }
    if (centered_since_ms == 0u) {
        centered_since_ms = now;
        return;
    }
    if (now - centered_since_ms < CENTERED_START_MS) {
        return;
    }
    if (!Motor_Arm()) {
        run_state = MOTOR_ERROR;
        return;
    }
    Encoder_GetCounts(&previous_left, &previous_right);
    last_encoder_ms = now;
    run_state = DRIVING;
}

static void control_step(uint32_t now)
{
    if (now - last_control_ms < SAMPLE_MS) {
        return;
    }
    last_control_ms = now;
    const uint8_t raw = line_follow_pack_r03((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
    line = line_follow_step(&line_state, &config, raw, now);
    if (run_state == WAITING) {
        start_if_centered(now);
    }
    if (run_state != DRIVING) {
        return;
    }
    if (line.status != LINE_FOLLOW_TRACKING) {
        stop(line.status == LINE_FOLLOW_AMBIGUOUS ? LINE_AMBIGUOUS : LINE_LOST);
        return;
    }

    check_encoders(now);
    /* A SysTick fault must win even if it arrives just before the PWM update. */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (run_state == DRIVING) {
        Motor_SetPWM((int16_t)(line.left_percent * 10), (int16_t)(line.right_percent * 10));
    }
    __set_PRIMASK(mask);
}

static void report_status(void)
{
    const RunState state = run_state;
    switch (state) {
    case WAITING: DebugUart_Write("WAIT CENTERED LINE\r\n"); break;
    case DRIVING: DebugUart_Write("TRACK\r\n"); break;
    case LINE_LOST: DebugUart_Write("STOP LINE_LOST\r\n"); break;
    case LINE_AMBIGUOUS: DebugUart_Write("STOP LINE_AMBIGUOUS\r\n"); break;
    case MOTOR_ERROR: DebugUart_Write("STOP MOTOR_INIT\r\n"); break;
    case ENCODER_RATE: DebugUart_Write("STOP ENCODER_RATE\r\n"); break;
    case CONTROL_TIMEOUT: DebugUart_Write("STOP CONTROL_TIMEOUT\r\n"); break;
    }
}

int main(void)
{
    /* The bench test established A-left forward +, B-right forward -. */
    const MotorWiring wiring = {
        .swap_ab = false,
        .left_drive_sign = 1,
        .right_drive_sign = -1,
        .left_encoder_sign = 1,
        .right_encoder_sign = 1,
    };
    DebugUart_Init(115200);
    if (!Motor_Configure(&wiring)) {
        DebugUart_Write("STOP MOTOR_CONFIG\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }
    Motor_Init();
    gray_inputs_init();
    configure_line_follow();
    if (!SysTick_Init()) {
        DebugUart_Write("STOP SYSTICK\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }

    DebugUart_Write(CH1_IS_LEFT ? "PA6 AUTO LINE | CH1 LEFT\r\n" :
                                 "PA6 AUTO LINE | CH1 RIGHT\r\n");
    uint32_t last_report_ms = 0;
    for (;;) {
        const uint32_t now = SysTick_Millis();
        control_step(now);
        if (now - last_report_ms >= REPORT_MS) {
            last_report_ms = now;
            report_status();
        }
        DebugUart_Poll();
    }
}
