#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CAR_STM32F1XX_H
typedef struct { volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR; } GPIO_TypeDef;
typedef struct { volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR; } USART_TypeDef;
typedef struct { volatile uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR; } RCC_TypeDef;
typedef struct { volatile uint32_t EVCR, MAPR; } AFIO_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT; } TIM_TypeDef;

static GPIO_TypeDef fake_gpioa, fake_gpiob;
static USART_TypeDef fake_usart2;
static RCC_TypeDef fake_rcc;
static AFIO_TypeDef fake_afio;
static TIM_TypeDef fake_tim3, fake_tim4;
#define GPIOA (&fake_gpioa)
#define GPIOB (&fake_gpiob)
#define USART2 (&fake_usart2)
#define RCC (&fake_rcc)
#define AFIO (&fake_afio)
#define TIM3 (&fake_tim3)
#define TIM4 (&fake_tim4)

#define RCC_APB2ENR_IOPAEN   (1u << 2)
#define RCC_APB1ENR_USART2EN (1u << 17)
#define USART_SR_PE          (1u << 0)
#define USART_SR_FE          (1u << 1)
#define USART_SR_NE          (1u << 2)
#define USART_SR_ORE         (1u << 3)
#define USART_SR_RXNE        (1u << 5)
#define USART_SR_TXE         (1u << 7)
#define USART_CR1_RE         (1u << 2)
#define USART_CR1_TE         (1u << 3)
#define USART_CR1_UE         (1u << 13)

static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask = 1u; }
static void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
const uint32_t SystemCoreClock = 8000000u;

#define main firmware_main
#include "../src/gray.c"
#include "pin_check_fixture.c"
#undef main

static bool motor_armed;
static int16_t pwm_left, pwm_right;
static int32_t count_left, count_right;
static uint8_t fb_level_a, fb_level_b;
static uint32_t simulated_ms;
static bool auto_advance_ms;
static uint8_t pending_cmd;
static bool has_pending_cmd;
static Pa6SonarReading pending_sonar;
static bool has_pending_sonar;
static char uart_log[2048];

bool Motor_Configure(const MotorWiring *wiring) { return wiring != NULL; }
void Motor_Init(void) { motor_armed = false; }
bool Motor_Arm(void) { motor_armed = true; return true; }
void Motor_Disarm(void) { motor_armed = false; pwm_left = 0; pwm_right = 0; }
void Motor_SetPWM(int16_t left, int16_t right)
{
    if (motor_armed) {
        pwm_left = left;
        pwm_right = right;
    }
}
void Encoder_GetCounts(int32_t *left, int32_t *right)
{
    *left = count_left;
    *right = count_right;
}
MotorFeedback Motor_ReadFeedback(void)
{
    return (MotorFeedback){
        (uint16_t)count_left, (uint16_t)count_right, fb_level_a, fb_level_b
    };
}

bool SysTick_Init(void) { simulated_ms = 0u; return true; }
void SysTick_Increment(void) { ++simulated_ms; }
uint32_t SysTick_Millis(void)
{
    if (auto_advance_ms) {
        return simulated_ms++;
    }
    return simulated_ms;
}

void DebugUart_Init(uint32_t baud) { (void)baud; }
void DebugUart_Poll(void) {}
void DebugUart_Flush(void) {}
void DebugUart_PutChar(char c)
{
    const size_t len = strlen(uart_log);
    if (len + 1u < sizeof uart_log) {
        uart_log[len] = c;
        uart_log[len + 1u] = '\0';
    }
}
void DebugUart_Write(const char *text)
{
    while (*text != '\0') {
        DebugUart_PutChar(*text++);
    }
}
void DebugUart_Number(int32_t value)
{
    char buf[16];
    snprintf(buf, sizeof buf, "%d", (int)value);
    DebugUart_Write(buf);
}
bool DebugUart_ReadByte(uint8_t *out_byte)
{
    if (!has_pending_cmd) {
        return false;
    }
    *out_byte = pending_cmd;
    has_pending_cmd = false;
    return true;
}

bool pa6_sonar_init(void) { return true; }
bool pa6_sonar_poll(uint32_t now_ms, Pa6SonarReading *reading)
{
    (void)now_ms;
    if (!has_pending_sonar) {
        return false;
    }
    *reading = pending_sonar;
    has_pending_sonar = false;
    return true;
}

static void set_gray(uint16_t black_a, uint16_t black_b)
{
    GPIOA->IDR = (uint16_t)~black_a;
    GPIOB->IDR = (uint16_t)~black_b;
}

static void reset_state(void)
{
    memset(&fake_gpioa, 0, sizeof fake_gpioa);
    memset(&fake_gpiob, 0, sizeof fake_gpiob);
    memset(&fake_usart2, 0, sizeof fake_usart2);
    memset(&fake_rcc, 0, sizeof fake_rcc);
    memset(&fake_afio, 0, sizeof fake_afio);
    memset(&fake_tim3, 0, sizeof fake_tim3);
    memset(&fake_tim4, 0, sizeof fake_tim4);
    fake_usart2.SR = USART_SR_TXE;
    irq_mask = 0u;
    motor_armed = false;
    pwm_left = pwm_right = 0;
    count_left = count_right = 0;
    fb_level_a = fb_level_b = 0u;
    simulated_ms = 0u;
    auto_advance_ms = false;
    has_pending_cmd = false;
    has_pending_sonar = false;
    uart_log[0] = '\0';

    jog_active = false;
    jog_done_pending = false;
    jog_cmd = 0u;
    jog_start_ms = 0u;
    jog_start_e1 = jog_start_e2 = 0;
    gray_last_black = gray_seen_black = gray_seen_white = 0u;
    memset(sonar_last, 0, sizeof sonar_last);
    sonar_seen_any = sonar_seen_echo = sonar_seen_clear = sonar_seen_fault = 0u;
    enc_zero_l = enc_zero_r = 0;
    enc_seen_states[0] = enc_seen_states[1] = 0u;
    motor_tested_mask = 0u;
    j8_rx_count = 0u;
    j8_last_rx = 0u;
    j8_loopback_tested = false;
    j8_loopback_ok = false;
    telemetry_paused = false;

    Motor_Init();
    Motor_Disarm();
    Gray_Init();
    /* Only the eight gray inputs should have been configured at this point. */
    assert(GPIOA->CRL == 0x00440000u && GPIOA->CRH == 0x40040000u);
    assert(GPIOB->CRL == 0x00000040u && GPIOB->CRH == 0x00004404u);
    j8_uart2_init(UART_BAUD);
    SysTick_Init();
}

static void test_gray_and_sonar_tracking(void)
{
    reset_state();
    assert(!motor_armed);
    assert(fake_usart2.BRR == (8000000u + 57600u) / 115200u);
    assert(fake_usart2.CR1 == (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE));

    /* All white first, then CH5 on PA4 only, then all remaining channels black. */
    set_gray(0u, 0u);
    pin_check_step(simulated_ms);
    assert(gray_seen_white == 0xFFu && gray_seen_black == 0x00u);

    set_gray(1u << 4, 0u); /* CH5 = PA4 */
    pin_check_step(simulated_ms);
    assert(gray_last_black == (1u << 4));
    assert(gray_seen_black == (1u << 4));

    set_gray((1u << 5) | (1u << 12) | (1u << 15),
             (1u << 10) | (1u << 11) | (1u << 8) | (1u << 1));
    pin_check_step(simulated_ms);
    assert((gray_seen_black & gray_seen_white) == 0xFFu);

    pending_sonar = (Pa6SonarReading){ PA6_SONAR_LEFT, PA6_SONAR_ECHO, 185u, 10u };
    has_pending_sonar = true;
    pin_check_step(10u);
    assert((sonar_seen_echo & (1u << PA6_SONAR_LEFT)) != 0u);
    assert(sonar_last[PA6_SONAR_LEFT].mm == 185u);
}

static void test_encoders_and_zeroing(void)
{
    reset_state();
    count_left = 100;
    count_right = -50;
    for (uint8_t st = 0u; st < 4u; ++st) {
        fb_level_a = st;
        fb_level_b = (uint8_t)(3u - st);
        pin_check_step(simulated_ms);
    }
    assert(popcount4(enc_seen_states[0]) == 4u);
    assert(popcount4(enc_seen_states[1]) == 4u);

    pending_cmd = 'z';
    has_pending_cmd = true;
    pin_check_step(simulated_ms);
    assert(enc_zero_l == 100 && enc_zero_r == -50);
}

static void test_motor_jog_and_emergency_stop(void)
{
    reset_state();

    /* Jog 1 (L_FWD) runs for 800 ms and auto-disarms in SysTick_Handler. */
    pending_cmd = '1';
    has_pending_cmd = true;
    pin_check_step(simulated_ms);
    assert(motor_armed && jog_active && pwm_left == JOG_PWM && pwm_right == 0);

    for (unsigned ms = 0u; ms < JOG_DURATION_MS - 1u; ++ms) {
        SysTick_Handler();
        assert(motor_armed && jog_active);
    }
    count_left = 42;
    SysTick_Handler();
    assert(!motor_armed && !jog_active && jog_done_pending && pwm_left == 0 && pwm_right == 0);

    uart_log[0] = '\0';
    pin_check_step(simulated_ms);
    assert(!jog_done_pending && (motor_tested_mask & 1u) != 0u);
    assert(strstr(uart_log, "JOG DONE cmd=1 dE1=42 dE2=0") != NULL);

    /* Jog 4 (R_REV) interrupted immediately by '0'. */
    pending_cmd = '4';
    has_pending_cmd = true;
    pin_check_step(simulated_ms);
    assert(motor_armed && jog_active && pwm_left == 0 && pwm_right == -JOG_PWM);

    pending_cmd = '0';
    has_pending_cmd = true;
    pin_check_step(simulated_ms);
    assert(!motor_armed && !jog_active && pwm_left == 0 && pwm_right == 0);
}

static void test_j8_uart2_command_and_checklist(void)
{
    reset_state();
    auto_advance_ms = true;
    uart_log[0] = '\0';
    pending_cmd = 'u';
    has_pending_cmd = true;
    pin_check_step(simulated_ms);
    auto_advance_ms = false;
    assert(j8_loopback_tested && !j8_loopback_ok);
    assert(strstr(uart_log, "J8 UART2 (PA2/PA3): TX_SENT") != NULL);

    uart_log[0] = '\0';
    pending_cmd = 'c';
    has_pending_cmd = true;
    pin_check_step(simulated_ms);
    assert(strstr(uart_log, "--- R08-FT PIN CHECKLIST ---") != NULL);
}

int main(void)
{
    test_gray_and_sonar_tracking();
    test_encoders_and_zeroing();
    test_motor_jog_and_emergency_stop();
    test_j8_uart2_command_and_checklist();
    puts("R08-FT pin_check tests passed");
    return 0;
}
