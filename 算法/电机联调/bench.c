#include "motor_stm32.h"
#include "stm32f1xx.h"

#include <stdbool.h>
#include <stdint.h>

#ifndef BENCH_SWAP_AB
#define BENCH_SWAP_AB (MOTOR_PINOUT == MOTOR_PINOUT_WHEELTEC)
#endif
#ifndef BENCH_LEFT_DRIVE_SIGN
#define BENCH_LEFT_DRIVE_SIGN 1
#endif
#ifndef BENCH_RIGHT_DRIVE_SIGN
#define BENCH_RIGHT_DRIVE_SIGN 1
#endif
#ifndef BENCH_LEFT_ENCODER_SIGN
#define BENCH_LEFT_ENCODER_SIGN 1
#endif
#ifndef BENCH_RIGHT_ENCODER_SIGN
#define BENCH_RIGHT_ENCODER_SIGN 1
#endif

enum {
    BAUD_RATE = 115200,
    PULSE_PWM = 120,
    PULSE_MS = 200,
    ARM_WINDOW_MS = 4000,
    FEEDBACK_INTERVAL_MS = 20,
    COUNT_RATE_LIMIT = 8000,
    INACTIVE_COUNT_LIMIT = 12
};

typedef enum { PULSE_LEFT, PULSE_RIGHT, PULSE_BOTH } PulseSide;
typedef enum { RESULT_NONE, RESULT_TIMEOUT, RESULT_FEEDBACK, RESULT_ABORTED } PulseResult;

typedef struct {
    MotorFeedback raw;
    int32_t left;
    int32_t right;
} Feedback;

uint32_t SystemCoreClock = 8000000u; /* The standalone target runs from reset HSI. */

static const MotorWiring wiring = {
    .swap_ab = BENCH_SWAP_AB,
    .left_drive_sign = BENCH_LEFT_DRIVE_SIGN,
    .right_drive_sign = BENCH_RIGHT_DRIVE_SIGN,
    .left_encoder_sign = BENCH_LEFT_ENCODER_SIGN,
    .right_encoder_sign = BENCH_RIGHT_ENCODER_SIGN,
};
static volatile uint32_t tick_ms;
static volatile uint32_t pulse_start_ms;
static volatile bool moving;
static volatile PulseResult pending_result;
static Feedback initial_feedback;
static Feedback last_feedback;
static uint8_t previous_phase_a, previous_phase_b;
static uint8_t phase_flips_a, phase_flips_b;
static uint32_t last_feedback_ms;
static PulseSide pulse_side;
static uint32_t armed_ms;
static bool arm_confirmed;

static void finish_pulse(PulseResult result)
{
    Motor_Disarm();
    if (moving) {
        moving = false;
        pending_result = result;
    }
}

void SysTick_Handler(void)
{
    ++tick_ms;
    if (moving && tick_ms - pulse_start_ms >= PULSE_MS) {
        finish_pulse(RESULT_TIMEOUT);
    }
}

static void uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    /* CH340 connects to USART1. PA9 is push-pull AF TX; PA10 is floating RX. */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFFu << 4)) | (0x4Au << 4);
    USART1->BRR = (SystemCoreClock + BAUD_RATE / 2u) / BAUD_RATE;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void uart_put(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0u) {
    }
    USART1->DR = (uint8_t)c;
}

static void uart_text(const char *text)
{
    while (*text != '\0') {
        uart_put(*text++);
    }
}

static void uart_number(int32_t value)
{
    char digits[10];
    unsigned count = 0;
    uint32_t magnitude = (uint32_t)value;
    if (value < 0) {
        uart_put('-');
        magnitude = 0u - magnitude;
    }
    do {
        digits[count++] = (char)('0' + magnitude % 10u);
        magnitude /= 10u;
    } while (magnitude != 0u);
    while (count != 0u) {
        uart_put(digits[--count]);
    }
}

static uint32_t count_magnitude(int32_t count)
{
    return count < 0 ? 0u - (uint32_t)count : (uint32_t)count;
}

static int32_t count_delta(int32_t count, int32_t previous)
{
    return (int32_t)((uint32_t)count - (uint32_t)previous);
}

static Feedback feedback_read(void)
{
    Feedback feedback;
    Encoder_GetCounts(&feedback.left, &feedback.right);
    feedback.raw = Motor_ReadFeedback();
    return feedback;
}

static void report_levels(uint8_t level)
{
    uart_put((level & 1u) != 0u ? '1' : '0');
    uart_put((level & 2u) != 0u ? '1' : '0');
}

static void observe_phases(MotorFeedback raw)
{
    phase_flips_a |= (uint8_t)(previous_phase_a ^ raw.level_a);
    phase_flips_b |= (uint8_t)(previous_phase_b ^ raw.level_b);
    previous_phase_a = raw.level_a;
    previous_phase_b = raw.level_b;
}

static void report_feedback(const Feedback *feedback)
{
    uart_text("raw A=");
    uart_number(feedback->raw.count_a);
    uart_text(" B=");
    uart_number(feedback->raw.count_b);
    uart_text(" levels A=");
    report_levels(feedback->raw.level_a);
    uart_text(" B=");
    report_levels(feedback->raw.level_b);
    uart_text(" | physical L=");
    uart_number(feedback->left);
    uart_text(" R=");
    uart_number(feedback->right);
    uart_text("\r\n");
}

static void report_done(PulseResult result)
{
    const Feedback final = feedback_read();
    const int32_t left = count_delta(final.left, initial_feedback.left);
    const int32_t right = count_delta(final.right, initial_feedback.right);
    if (result == RESULT_FEEDBACK) {
        uart_text("STOP SUSPECT_FEEDBACK");
    } else if (result == RESULT_ABORTED) {
        uart_text("STOP ABORTED");
    } else {
        uart_text("STOP PULSE_COMPLETE");
    }
    uart_text(" | delta L=");
    uart_number(left);
    uart_text(" R=");
    uart_number(right);
    uart_text(" raw A=");
    uart_number((int16_t)(uint16_t)(final.raw.count_a - initial_feedback.raw.count_a));
    uart_text(" B=");
    uart_number((int16_t)(uint16_t)(final.raw.count_b - initial_feedback.raw.count_b));
    if ((pulse_side != PULSE_RIGHT && left == 0) ||
        (pulse_side != PULSE_LEFT && right == 0)) {
        uart_text(" | NO_COUNTS_ON_REQUESTED_WHEEL");
    }
    uart_text("\r\n");
    report_feedback(&final);
}

static void supervise_feedback(void)
{
    const uint32_t now = tick_ms;
    const uint32_t elapsed = now - last_feedback_ms;
    if (elapsed < FEEDBACK_INTERVAL_MS) {
        return;
    }

    /* Read counters at idle too, preserving wrap-aware hand-turn diagnostics. */
    const Feedback next = feedback_read();
    const uint32_t left = count_magnitude(count_delta(next.left, last_feedback.left));
    const uint32_t right = count_magnitude(count_delta(next.right, last_feedback.right));
    last_feedback = next;
    last_feedback_ms = now;

    const uint32_t rate_limit = elapsed * COUNT_RATE_LIMIT / 1000u;
    if (moving && (left > rate_limit || right > rate_limit ||
                   (pulse_side == PULSE_RIGHT && left > INACTIVE_COUNT_LIMIT) ||
                   (pulse_side == PULSE_LEFT && right > INACTIVE_COUNT_LIMIT))) {
        const uint32_t irq_mask = __get_PRIMASK();
        __disable_irq();
        finish_pulse(RESULT_FEEDBACK);
        __set_PRIMASK(irq_mask);
    }
}

static void start_pulse(PulseSide selection)
{
    if (moving || !arm_confirmed || tick_ms - armed_ms >= ARM_WINDOW_MS) {
        uart_text("IDLE | use a then l/r/b within 4 seconds\r\n");
        return;
    }
    arm_confirmed = false;

    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const bool armed = Motor_Arm();
    if (armed) {
        initial_feedback = feedback_read();
        last_feedback = initial_feedback;
        last_feedback_ms = tick_ms;
        pulse_side = selection;
        pulse_start_ms = tick_ms;
        moving = true;
        Motor_SetPWM(selection == PULSE_RIGHT ? 0 : PULSE_PWM,
                     selection == PULSE_LEFT ? 0 : PULSE_PWM);
    }
    __set_PRIMASK(irq_mask);
    uart_text(armed ? "PULSE 120/1000, max 200 ms\r\n" : "ERROR arm rejected\r\n");
}

static void handle_command(uint8_t command)
{
    switch (command) {
    case '0': {
        const uint32_t irq_mask = __get_PRIMASK();
        __disable_irq();
        finish_pulse(RESULT_ABORTED);
        arm_confirmed = false;
        __set_PRIMASK(irq_mask);
        uart_text("STOP IDLE\r\n");
        break;
    }
    case 'a':
        if (!moving) {
            armed_ms = tick_ms;
            arm_confirmed = true;
            uart_text("ARM REQUEST accepted for one pulse, expires in 4 seconds\r\n");
        }
        break;
    case 'l':
    case 'r':
    case 'b':
        start_pulse(command == 'l' ? PULSE_LEFT : (command == 'r' ? PULSE_RIGHT : PULSE_BOTH));
        break;
    case '?':
        uart_text(moving ? "PULSE ACTIVE\r\n" : "STOP IDLE\r\n");
        uart_text("a=confirm one pulse l=left r=right b=both 0=stop e=feedback\r\n");
        break;
    case 'e': {
        const Feedback current = feedback_read();
        observe_phases(current.raw);
        report_feedback(&current);
        uart_text("phase flips since last e: A=");
        report_levels(phase_flips_a);
        uart_text(" B=");
        report_levels(phase_flips_b);
        uart_text("\r\n");
        phase_flips_a = 0;
        phase_flips_b = 0;
        break;
    }
    default:
        break;
    }
}

static void receive_command(void)
{
    const uint32_t status = USART1->SR;
    const uint32_t errors = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
    if ((status & (USART_SR_RXNE | errors)) != 0u) {
        const uint8_t command = (uint8_t)USART1->DR;
        if ((status & errors) == 0u) {
            handle_command(command);
        }
    }
}

int main(void)
{
    uart_init();
    if (!Motor_Configure(&wiring) || SysTick_Config(SystemCoreClock / 1000u) != 0u) {
        uart_text("ERROR configuration; motor remains disarmed\r\n");
        for (;;) {
        }
    }
    Motor_Init();
    Motor_Disarm();
    uart_text("\r\nD157B motor bench | STOP IDLE | ");
    uart_text(MOTOR_PINOUT == MOTOR_PINOUT_R08 ? "R08" : "WHEELTEC");
    uart_text(MOTOR_SLOW_DECAY ? " | slow decay\r\n" : " | fast decay\r\n");
    uart_text("Disconnect motor power when verifying pinout and driver-input waveforms.\r\n");

    last_feedback = feedback_read();
    previous_phase_a = last_feedback.raw.level_a;
    previous_phase_b = last_feedback.raw.level_b;
    for (;;) {
        /* Keep the all-stop path live while reporting diagnostic information. */
        const uint32_t irq_mask = __get_PRIMASK();
        __disable_irq();
        const PulseResult result = pending_result;
        pending_result = RESULT_NONE;
        __set_PRIMASK(irq_mask);
        if (result != RESULT_NONE) {
            report_done(result);
        }
        observe_phases(Motor_ReadFeedback());
        supervise_feedback();
        receive_command();
    }
}
