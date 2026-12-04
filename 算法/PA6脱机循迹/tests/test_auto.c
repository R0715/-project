#include <assert.h>
#include <stdint.h>

#define CAR_STM32F1XX_H
typedef struct { uint32_t CRL, CRH, IDR; } GPIO_TypeDef;
static GPIO_TypeDef fake_gpioa, fake_gpiob;
#define GPIOA (&fake_gpioa)
#define GPIOB (&fake_gpiob)
static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask = 1; }
static void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }

#define main firmware_main
#include "../src/main.c"
#undef main

static bool motor_armed;
static int16_t pwm_left, pwm_right;
static int32_t count_left, count_right;
static uint32_t simulated_ms;

bool Motor_Configure(const MotorWiring *wiring) { return wiring != 0; }
void Motor_Init(void) { motor_armed = false; }
bool Motor_Arm(void) { motor_armed = true; return true; }
void Motor_SetPWM(int16_t left, int16_t right)
{
    assert(motor_armed);
    pwm_left = left;
    pwm_right = right;
}
void Encoder_GetCounts(int32_t *left, int32_t *right)
{
    *left = count_left;
    *right = count_right;
}
bool SysTick_Init(void) { return true; }
void SysTick_Increment(void) { ++simulated_ms; }
uint32_t SysTick_Millis(void) { return simulated_ms; }
void DebugUart_Init(uint32_t baud) { (void)baud; }
void DebugUart_Poll(void) {}
void DebugUart_Write(const char *message) { (void)message; }

static void set_gray(uint16_t black_a, uint16_t black_b)
{
    GPIOA->IDR = (uint16_t)~black_a;
    GPIOB->IDR = (uint16_t)~black_b;
}

static void set_centered_line(void)
{
    set_gray(0, (1u << 9) | (1u << 5)); /* CH4 and CH5 */
}

static void advance(uint32_t duration_ms, bool poll_main)
{
    for (uint32_t elapsed = 0; elapsed < duration_ms; ++elapsed) {
        SysTick_Handler();
        if (poll_main) {
            control_step(SysTick_Millis());
        }
    }
}

static void reset_firmware(void)
{
    run_state = WAITING;
    last_control_ms = centered_since_ms = last_encoder_ms = simulated_ms = 0;
    count_left = count_right = 0;
    pwm_left = pwm_right = 0;
    Motor_Init();
    configure_line_follow();
}

static void assert_braking(RunState reason)
{
    assert(run_state == reason && motor_armed && pwm_left == 0 && pwm_right == 0);
    assert(irq_mask == 0);
}

int main(void)
{
    reset_firmware();
    set_centered_line();
    advance(SENSOR_STARTUP_MS - SAMPLE_MS, true);
    assert(!motor_armed && run_state == WAITING);
    set_gray(0, 0); /* White after the startup delay must not arm the bridge. */
    advance(1000, true);
    assert(!motor_armed && run_state == WAITING);
    set_centered_line();
    advance(100, true);
    set_gray(1u << 15, 0); /* An edge reading resets the centering interval. */
    advance(SAMPLE_MS, true);
    set_centered_line();
    advance(CENTERED_START_MS, true);
    assert(!motor_armed && run_state == WAITING);
    advance(SAMPLE_MS, true);
    assert(motor_armed && run_state == DRIVING && pwm_left == 280 && pwm_right == 280);

    advance(15000, true);
    assert(run_state == DRIVING); /* Continuous tracking has no run-time cutoff. */
    set_gray(1u << 5, 1u << 5); /* CH5 and CH6 */
    advance(SAMPLE_MS, true);
    if (CH1_IS_LEFT) {
        assert(pwm_left > 280 && pwm_right < 280);
    } else {
        assert(pwm_left < 280 && pwm_right > 280);
    }
    set_gray(0, 0);
    advance(SAMPLE_MS, true);
    assert_braking(LINE_LOST);
    set_centered_line();
    advance(1000, true);
    assert_braking(LINE_LOST);

    reset_firmware();
    set_centered_line();
    advance(SENSOR_STARTUP_MS + CENTERED_START_MS, true);
    set_gray(0, (1u << 9) | (1u << 5) | (1u << 8) | (1u << 11));
    advance(SAMPLE_MS, true);
    assert_braking(LINE_AMBIGUOUS);

    reset_firmware();
    set_centered_line();
    advance(SENSOR_STARTUP_MS + CENTERED_START_MS, true);
    count_right = 1 + ENCODER_MAX_COUNTS_PER_MS * ENCODER_WINDOW_MS;
    advance(ENCODER_WINDOW_MS, true);
    assert_braking(ENCODER_RATE);

    reset_firmware();
    set_centered_line();
    advance(SENSOR_STARTUP_MS + CENTERED_START_MS, true);
    advance(CONTROL_DEADLINE_MS, false);
    assert_braking(CONTROL_TIMEOUT);
    return 0;
}
