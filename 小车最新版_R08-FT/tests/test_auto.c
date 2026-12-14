#include <assert.h>
#include <stdint.h>
#include <string.h>

#define CAR_STM32F1XX_H
typedef struct { uint32_t CRL, CRH, IDR; } GPIO_TypeDef;
static GPIO_TypeDef fake_gpioa, fake_gpiob;
#define GPIOA (&fake_gpioa)
#define GPIOB (&fake_gpiob)
static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask = 1; }
static void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }

#include "../src/gray.c"
#include "../src/control.c"
#include "../src/telemetry.c"
#include "../src/app.c"

static bool motor_armed;
static int16_t pwm_left, pwm_right;
static int32_t count_left, count_right;
static uint32_t simulated_ms;
static char uart_output[128];

enum {
    LOSS_CONFIRM_SAMPLE_DELAY_MS =
        ((LINE_LOSS_CONFIRM_MS + SAMPLE_MS - 1) / SAMPLE_MS) * SAMPLE_MS,
    LOSS_PROBE_SAMPLE_DELAY_MS =
        ((LINE_LOSS_CONFIRM_MS + LINE_LOSS_PROBE_MS + SAMPLE_MS - 1) / SAMPLE_MS) * SAMPLE_MS,
    LOSS_STOP_SAMPLE_DELAY_MS = LOSS_PROBE_SAMPLE_DELAY_MS + LINE_LOSS_WAIT_MS
};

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
void DebugUart_Write(const char *message)
{
    assert(strlen(uart_output) + strlen(message) < sizeof uart_output);
    strcat(uart_output, message);
}
void DebugUart_Number(int32_t number) { (void)number; }
void DebugUart_SetMirror(void (*put_char)(char c), void (*poll_tx)(void), bool (*tx_busy)(void))
{
    (void)put_char;
    (void)poll_tx;
    (void)tx_busy;
}
void VisionUart_Init(uint32_t baud_rate) { (void)baud_rate; }
void VisionUart_PutChar(char c) { (void)c; }
void VisionUart_PollTx(void) {}
bool VisionUart_TxBusy(void) { return false; }
void VisionUart_GetSnapshot(VisionSnapshot *out) { memset(out, 0, sizeof *out); }
bool VisionUart_IsFresh(const VisionSnapshot *snap, uint32_t now_ms, uint32_t timeout_ms)
{
    (void)snap;
    (void)now_ms;
    (void)timeout_ms;
    return false;
}

static void set_gray(uint16_t black_a, uint16_t black_b)
{
    GPIOA->IDR = (uint16_t)~black_a;
    GPIOB->IDR = (uint16_t)~black_b;
}

#define CH4_B (1u << 1)
#define CH5_A (1u << 4)

static void set_centered_line(void)
{
    set_gray(CH5_A, CH4_B); /* CH4 and CH5 */
}

static void set_all_black(void)
{
    set_gray(0xFFFFu, 0xFFFFu);
}

static void set_ch1_corner(void)
{
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B);
}

static void set_ch8_corner(void)
{
    set_gray((1u << 5) | (1u << 12) | (1u << 15) | CH5_A, 0u);
}

static void advance(uint32_t duration_ms, bool poll_main)
{
    for (uint32_t elapsed = 0; elapsed < duration_ms; ++elapsed) {
        SysTick_Handler();
        if (poll_main) {
            Control_Step(SysTick_Millis());
        }
    }
}

static void reset_firmware(void)
{
    run_state = WAITING;
    last_control_ms = last_encoder_ms = simulated_ms = 0;
    all_black_pending = false;
    all_black_since_ms = drive_started_ms = normal_track_ms = 0;
    left_start_bar = false;
    finish_pending = false;
    finish_since_ms = 0;
    count_left = count_right = 0;
    pwm_left = pwm_right = 0;
    uart_output[0] = '\0';
    Motor_Init();
    Control_Init();
}

static void assert_braking(RunState reason)
{
    assert(run_state == reason && motor_armed && pwm_left == 0 && pwm_right == 0);
    assert(irq_mask == 0);
}

static void start_tracking(void)
{
    reset_firmware();
    set_all_black();
    advance(START_ALL_BLACK_MS + SAMPLE_MS, true);
    assert(motor_armed && run_state == DRIVING && pwm_left == 280 && pwm_right == 280);
    assert(!left_start_bar);
    set_centered_line();
    advance(SAMPLE_MS, true);
    assert(left_start_bar && pwm_left == 280 && pwm_right == 280);
}

static void assert_corner(CornerDirection direction)
{
    assert(run_state == DRIVING && corner.direction == direction);
    assert(pwm_left == (direction == CORNER_LEFT ? 0 : 280));
    assert(pwm_right == (direction == CORNER_RIGHT ? 0 : 280));
}

static void test_wide_corner(void)
{
    const CornerDirection ch1_direction = CH1_IS_LEFT ? CORNER_LEFT : CORNER_RIGHT;
    const CornerDirection ch8_direction = CH1_IS_LEFT ? CORNER_RIGHT : CORNER_LEFT;
    reset_firmware();
    set_ch1_corner();
    advance(START_ALL_BLACK_MS + SAMPLE_MS, true);
    assert(!motor_armed && run_state == WAITING);

    start_tracking();
    set_ch1_corner();
    advance(SAMPLE_MS, true);
    assert_corner(ch1_direction);
    set_centered_line();
    advance((CORNER_CENTER_SAMPLES - 1) * SAMPLE_MS, true);
    assert_corner(ch1_direction);
    if (LINE_LOSS_CONFIRM_MS == 0) {
        set_ch1_corner();
    } else {
        set_gray(0, 0); /* A white sample breaks the streak of centered samples. */
    }
    advance(SAMPLE_MS, true);
    assert_corner(ch1_direction);
    set_centered_line();
    advance((CORNER_CENTER_SAMPLES - 1) * SAMPLE_MS, true);
    assert_corner(ch1_direction);
    advance(SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE && pwm_left == 280 && pwm_right == 280);

    set_ch8_corner();
    advance(SAMPLE_MS, true);
    assert_corner(ch8_direction);
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_STOP_SAMPLE_DELAY_MS, true);
    assert_braking(LINE_LOST);
}

static void test_edge_corner(void)
{
    const CornerDirection direction = CH1_IS_LEFT ? CORNER_LEFT : CORNER_RIGHT;
    start_tracking();
    set_gray(0, (1u << 11) | (1u << 8)); /* CH2 and CH3 (-24 mm, outer fast slew) */
    advance(SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE);
    assert(CH1_IS_LEFT ? pwm_left < pwm_right : pwm_left > pwm_right);
    assert((CH1_IS_LEFT ? pwm_right - pwm_left : pwm_left - pwm_right) == 60);
    assert(280 - (CH1_IS_LEFT ? pwm_left : pwm_right) == 50);

    set_gray(0, 1u << 10); /* CH1 only */
    advance((CORNER_EDGE_SAMPLES - 1) * SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE);
    assert(CH1_IS_LEFT ? pwm_left < pwm_right : pwm_left > pwm_right);
    assert(pwm_left + pwm_right < 560);
    if (LINE_LOSS_CONFIRM_MS == 0) {
        set_centered_line();
    } else {
        set_gray(0, 0); /* A white sample also resets edge confirmation. */
    }
    advance(SAMPLE_MS, true);
    set_gray(0, 1u << 10);
    advance((CORNER_EDGE_SAMPLES - 1) * SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE);
    advance(SAMPLE_MS, true);
    assert_corner(direction);

    set_gray(1u << 12, 0); /* The line has crossed to CH7. */
    advance(SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE);
    assert(CH1_IS_LEFT ? pwm_left > pwm_right : pwm_left < pwm_right);
}

static void test_corner_timeout(void)
{
    start_tracking();
    set_ch1_corner();
    advance(SAMPLE_MS, true);
    advance(CORNER_TIMEOUT_MS - SAMPLE_MS, true);
    assert_corner(CH1_IS_LEFT ? CORNER_LEFT : CORNER_RIGHT);
    if (LINE_LOSS_CONFIRM_MS != 0) {
        set_gray(0, 0);
    }
    advance(SAMPLE_MS, true);
    assert_braking(CORNER_TIMEOUT);
}

static void test_white_confirmation(void)
{
    const uint32_t elapsed_before_stop = SAMPLE_MS + LOSS_CONFIRM_SAMPLE_DELAY_MS - 1u;
    start_tracking();
    set_gray(0, (1u << 11) | (1u << 8)); /* CH2 and CH3 */
    advance(SAMPLE_MS, true);
    const int16_t last_left = pwm_left, last_right = pwm_right;

    set_gray(0, 0);
    advance(elapsed_before_stop, true);
    assert(run_state == DRIVING && pwm_left == last_left && pwm_right == last_right);
    set_centered_line();
    advance(1, true);
    assert(run_state == DRIVING);
    advance(60, true);
    assert(run_state == DRIVING && pwm_left == 280 && pwm_right == 280);

    set_gray(0, 0);
    advance(elapsed_before_stop, true);
    assert(run_state == DRIVING);
    advance(1, true);
    assert_braking(LINE_LOST);

    start_tracking();
    advance(ENCODER_WINDOW_MS - SAMPLE_MS, true);
    count_right = 1 + ENCODER_MAX_COUNTS_PER_MS * ENCODER_WINDOW_MS;
    set_gray(0, 0);
    advance(SAMPLE_MS, true);
    assert_braking(ENCODER_RATE);
}

static void test_slow_probe(void)
{
    start_tracking();
    set_gray(0, (1u << 11) | (1u << 8)); /* CH2 and CH3 */
    advance(SAMPLE_MS, true);
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_CONFIRM_SAMPLE_DELAY_MS - 1u, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_IDLE);
    assert(pwm_left == (CH1_IS_LEFT ? 230 : 290));
    assert(pwm_right == (CH1_IS_LEFT ? 290 : 230));

    advance(1, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    assert(pwm_left == (CH1_IS_LEFT ? 190 : 250));
    assert(pwm_right == (CH1_IS_LEFT ? 250 : 190));
    Telemetry_ReportStatus(Control_Status());
    assert(strcmp(uart_output, "PROBE\r\n") == 0);

    set_gray(0, CH4_B); /* CH4 alone is a valid black-line reading. */
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    set_gray(0, 0);
    advance(SAMPLE_MS, true);
    set_gray(0, CH4_B);
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_IDLE && !white_pending);
    assert(pwm_left == (CH1_IS_LEFT ? 277 : 283));
    assert(pwm_right == (CH1_IS_LEFT ? 283 : 277));

    if (LINE_LOSS_WAIT_MS == 0) {
        start_tracking();
        set_gray(0, 0);
        advance(LOSS_STOP_SAMPLE_DELAY_MS, true);
        assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
        assert(pwm_left == 250 && pwm_right == 250);
        set_gray(0, CH4_B);
        advance(SAMPLE_MS, true);
        assert_braking(LINE_LOST);
        set_centered_line();
        advance(SAMPLE_MS, true);
        assert_braking(LINE_LOST);
        Telemetry_ReportStatus(Control_Status());
        assert(strcmp(uart_output, "STOP LINE_LOST\r\nSTOP GRAY CH1-8=00010000\r\n") == 0);
    }

    start_tracking();
    set_ch1_corner();
    advance(SAMPLE_MS, true);
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_CONFIRM_SAMPLE_DELAY_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    assert(pwm_left == (CH1_IS_LEFT ? 0 : 250));
    assert(pwm_right == (CH1_IS_LEFT ? 250 : 0));
    count_right = 1 + ENCODER_MAX_COUNTS_PER_MS * ENCODER_WINDOW_MS;
    advance(ENCODER_WINDOW_MS, true);
    assert_braking(ENCODER_RATE);
}

static void test_braked_wait(void)
{
    start_tracking();
    set_ch1_corner();
    advance(SAMPLE_MS, true);
    assert_corner(CH1_IS_LEFT ? CORNER_LEFT : CORNER_RIGHT);
    set_gray(0, 0);
    advance(LOSS_PROBE_SAMPLE_DELAY_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    assert(pwm_left == (CH1_IS_LEFT ? 0 : 250));
    assert(pwm_right == (CH1_IS_LEFT ? 250 : 0));
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_WAIT);
    assert(motor_armed && pwm_left == 0 && pwm_right == 0);
    Telemetry_ReportStatus(Control_Status());
    assert(strcmp(uart_output, "WAIT_LINE\r\n") == 0);

    set_gray(CH5_A, (1u << 10) | CH4_B);
    advance(SAMPLE_MS, true); /* Ignore an ambiguous shape while braked. */
    assert(run_state == DRIVING && recovery_phase == RECOVERY_WAIT);
    set_gray(0, CH4_B);
    advance(SAMPLE_MS, true);
    assert(recovery_phase == RECOVERY_WAIT && pwm_left == 0 && pwm_right == 0);
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_IDLE);
    assert(pwm_left == (CH1_IS_LEFT ? 277 : 283));
    assert(pwm_right == (CH1_IS_LEFT ? 283 : 277));

    start_tracking();
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_PROBE_SAMPLE_DELAY_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_WAIT);
    advance((uint32_t)LINE_LOSS_WAIT_MS - SAMPLE_MS, true);
    assert(run_state == DRIVING && pwm_left == 0 && pwm_right == 0);
    advance(SAMPLE_MS, true);
    assert_braking(LINE_LOST);
    set_centered_line();
    advance(1000, true);
    assert_braking(LINE_LOST);
}

static void test_finish_line_all_black(void)
{
    start_tracking();
    /* Before FINISH_ARM_AFTER_MS (10 s), sustained 0xFF must not stop the car as finish. */
    set_all_black();
    advance(FINISH_CONFIRM_MS + SAMPLE_MS, true);
    assert(run_state == DRIVING);
    set_centered_line();
    advance(FINISH_ARM_AFTER_MS, true);
    assert(run_state == DRIVING && normal_track_ms >= FINISH_TRACK_HISTORY_MS);

    /* A brief 0xFF glitch (< FINISH_CONFIRM_MS) resets cleanly when the line returns. */
    set_all_black();
    advance(FINISH_CONFIRM_MS, true);
    assert(run_state == DRIVING && finish_pending);
    set_centered_line();
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && !finish_pending);

    /* Continuous 8-ch all-black for FINISH_CONFIRM_MS stops as FINISHED. */
    set_all_black();
    advance(FINISH_CONFIRM_MS, true);
    assert(run_state == DRIVING);
    advance(SAMPLE_MS, true);
    assert_braking(FINISHED);
    uart_output[0] = '\0';
    Telemetry_ReportStatus(Control_Status());
    assert(strcmp(uart_output, "STOP FINISH\r\nSTOP GRAY CH1-8=11111111\r\n") == 0);

    /* Real-track 7/8 black (e.g. G=11011111 with CH3 missed) also triggers FINISHED. */
    start_tracking();
    set_centered_line();
    advance(FINISH_ARM_AFTER_MS, true);
    set_gray(0xFFFFu, (uint16_t)~(1u << 8));
    advance(FINISH_CONFIRM_MS + SAMPLE_MS, true);
    assert_braking(FINISHED);
    uart_output[0] = '\0';
    Telemetry_ReportStatus(Control_Status());
    assert(strcmp(uart_output, "STOP FINISH\r\nSTOP GRAY CH1-8=11011111\r\n") == 0);
}

static void test_smooth_tracking(void)
{
    /* 1. Center 4-step sequence keeps both center probes on black -> strictly 280/280. */
    start_tracking();
    set_gray(CH5_A, (1u << 8) | CH4_B); /* CH3+4+5 (0x1C) */
    advance(SAMPLE_MS, true);
    assert(pwm_left == 280 && pwm_right == 280);
    set_gray((1u << 5) | CH5_A, CH4_B); /* CH4+5+6 (0x38) */
    advance(SAMPLE_MS, true);
    assert(pwm_left == 280 && pwm_right == 280);
    set_centered_line(); /* CH4+5 (0x18) */
    advance(SAMPLE_MS, true);
    assert(pwm_left == 280 && pwm_right == 280);

    /* 2. Single center probe uses 25% attenuated micro-correction. */
    start_tracking();
    set_gray(0u, CH4_B); /* CH4 only (0x08) */
    advance(SAMPLE_MS, true);
    assert(pwm_left == (CH1_IS_LEFT ? 276 : 284));
    assert(pwm_right == (CH1_IS_LEFT ? 284 : 276));
    advance(100, true);
    assert(pwm_left == (CH1_IS_LEFT ? 277 : 283));
    assert(pwm_right == (CH1_IS_LEFT ? 283 : 277));

    start_tracking();
    set_gray(CH5_A, 0u); /* CH5 only (0x10) */
    advance(SAMPLE_MS, true);
    assert(pwm_left == (CH1_IS_LEFT ? 284 : 276));
    assert(pwm_right == (CH1_IS_LEFT ? 276 : 284));
    advance(100, true);
    assert(pwm_left == (CH1_IS_LEFT ? 283 : 277));
    assert(pwm_right == (CH1_IS_LEFT ? 277 : 283));

    /* 3. Asymmetric 4-sensor bend (CH2+3+4+5, |err|=12 mm > 6 mm) still steers. */
    start_tracking();
    set_gray(CH5_A, (1u << 11) | (1u << 8) | CH4_B);
    advance(SAMPLE_MS, true);
    assert(CH1_IS_LEFT ? pwm_left < pwm_right : pwm_left > pwm_right);

    /* 4. Filtered + clamped D and slew-rate limit prevent sudden steering reversals. */
    start_tracking();
    set_gray(0u, (1u << 8) | CH4_B); /* CH3+4 (-12 mm) */
    advance(100, true);
    int16_t prev_diff = (int16_t)(pwm_left - pwm_right);
    set_gray((1u << 5) | CH5_A, 0u); /* Sudden jump to CH5+6 (+12 mm) */
    for (int i = 0; i < 5; ++i) {
        advance(SAMPLE_MS, true);
        const int16_t diff = (int16_t)(pwm_left - pwm_right);
        const int16_t step = diff > prev_diff ? (int16_t)(diff - prev_diff) : (int16_t)(prev_diff - diff);
        assert(step <= 21);
        prev_diff = diff;
    }

    /* 5. Rate-of-change slows bend entry at offset=12 mm and recovers once steady. */
    start_tracking();
    set_gray(0u, (1u << 8) | CH4_B);
    advance(SAMPLE_MS, true);
    assert(pwm_left + pwm_right < 560);
    advance(150, true);
    assert(pwm_left + pwm_right == 560);
    assert(CH1_IS_LEFT ? pwm_left < pwm_right : pwm_left > pwm_right);

    /* 6. Outer-band error (|err| >= 24 mm) relaxes steer slew step to react fast in sharp bends. */
    start_tracking();
    set_gray(0u, (1u << 10) | (1u << 11)); /* CH1+2 (-36 mm) */
    advance(SAMPLE_MS, true);
    const int16_t outer_diff = (int16_t)(pwm_right - pwm_left);
    assert((CH1_IS_LEFT ? outer_diff : -outer_diff) >= 55);
}

int main(void)
{
    reset_firmware();
    set_centered_line(); /* Non-all-black must never arm the start trigger. */
    advance(START_ALL_BLACK_MS + 1000, true);
    assert(!motor_armed && run_state == WAITING);
    set_all_black();
    advance(START_ALL_BLACK_MS - SAMPLE_MS, true);
    assert(!motor_armed && run_state == WAITING);
    set_gray(1u << 15, 0); /* Breaking all-black resets the 5 s countdown. */
    advance(SAMPLE_MS, true);
    set_all_black();
    advance(START_ALL_BLACK_MS, true);
    assert(!motor_armed && run_state == WAITING);
    advance(SAMPLE_MS, true);
    assert(motor_armed && run_state == DRIVING && pwm_left == 280 && pwm_right == 280);
    assert(!left_start_bar);

    set_centered_line();
    advance(SAMPLE_MS, true);
    assert(left_start_bar && run_state == DRIVING);
    advance(15000, true);
    assert(run_state == DRIVING); /* Continuous tracking has no run-time cutoff. */
    set_gray((1u << 5) | CH5_A, 0u); /* CH5 and CH6 */
    advance(SAMPLE_MS, true);
    if (CH1_IS_LEFT) {
        assert(pwm_left > pwm_right);
    } else {
        assert(pwm_left < pwm_right);
    }
    assert(pwm_left + pwm_right < 560);
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_STOP_SAMPLE_DELAY_MS, true);
    assert_braking(LINE_LOST);
    set_centered_line();
    advance(1000, true);
    assert_braking(LINE_LOST);

    start_tracking();
    /* Transient ambiguous noise (e.g. CH1 glitch + CH5/CH6 line) must not stop the car. */
    set_gray((1u << 5) | CH5_A, (1u << 10));
    advance(AMBIGUOUS_CONFIRM_MS, true);
    assert(run_state == DRIVING && pwm_left == 280 && pwm_right == 280);
    set_centered_line();
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && !ambiguous_pending);

    /* Persistent ambiguous input beyond AMBIGUOUS_CONFIRM_MS brakes and latches LINE_AMBIGUOUS. */
    set_gray(0u, (1u << 10) | (1u << 8) | CH4_B);
    advance(AMBIGUOUS_CONFIRM_MS, true);
    assert(run_state == DRIVING);
    advance(SAMPLE_MS, true);
    assert_braking(LINE_AMBIGUOUS);

    test_finish_line_all_black();
    test_smooth_tracking();
    test_wide_corner();
    test_edge_corner();
    test_corner_timeout();
    if (LINE_LOSS_PROBE_MS != 0) {
        test_slow_probe();
    } else if (LINE_LOSS_CONFIRM_MS != 0) {
        test_white_confirmation();
    }
    if (LINE_LOSS_WAIT_MS != 0) {
        test_braked_wait();
    }

    start_tracking();
    set_ch1_corner();
    count_right = 1 + ENCODER_MAX_COUNTS_PER_MS * ENCODER_WINDOW_MS;
    advance(ENCODER_WINDOW_MS, true);
    assert_braking(ENCODER_RATE);

    start_tracking();
    set_ch8_corner();
    advance(SAMPLE_MS, true);
    advance(CONTROL_DEADLINE_MS, false);
    assert_braking(CONTROL_TIMEOUT);
    return 0;
}
