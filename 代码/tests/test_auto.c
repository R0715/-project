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

#define main firmware_main
#include "../src/main.c"
#undef main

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
static bool fake_vis_fresh;
static VisionSnapshot fake_vis_snap;
void VisionUart_Init(uint32_t baud_rate) { (void)baud_rate; }
void VisionUart_PutChar(char c) { (void)c; }
void VisionUart_PollTx(void) {}
bool VisionUart_TxBusy(void) { return false; }
void VisionUart_GetSnapshot(VisionSnapshot *out) { *out = fake_vis_snap; }
bool VisionUart_IsFresh(const VisionSnapshot *snap, uint32_t now_ms, uint32_t timeout_ms)
{
    (void)snap;
    (void)now_ms;
    (void)timeout_ms;
    return fake_vis_fresh;
}

static void set_gray(uint16_t black_a, uint16_t black_b)
{
    GPIOA->IDR = (uint16_t)~black_a;
    GPIOB->IDR = (uint16_t)~black_b;
}

#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
#define CH4_B (1u << 1)
#define CH5_A (1u << 4)
#define CH5_B 0u
#else
#define CH4_B (1u << 9)
#define CH5_A 0u
#define CH5_B (1u << 5)
#endif

static void set_centered_line(void)
{
    set_gray(CH5_A, CH4_B | CH5_B); /* CH4 and CH5 */
}

static void set_ch1_corner(void)
{
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B | CH5_B);
}

static void set_ch8_corner(void)
{
    set_gray((1u << 5) | (1u << 12) | (1u << 15) | CH5_A, CH5_B);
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
    uart_output[0] = '\0';
    fake_vis_fresh = false;
    memset(&fake_vis_snap, 0, sizeof fake_vis_snap);
    Motor_Init();
    configure_line_follow();
}

static void assert_braking(RunState reason)
{
    assert(run_state == reason && motor_armed && pwm_left == 0 && pwm_right == 0);
    assert(irq_mask == 0);
}

static void start_tracking(void)
{
    reset_firmware();
    set_centered_line();
    advance(SENSOR_STARTUP_MS + CENTERED_START_MS, true);
    assert(motor_armed && run_state == DRIVING && pwm_left == 280 && pwm_right == 280);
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
    advance(SENSOR_STARTUP_MS + CENTERED_START_MS, true);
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
    set_gray(0, (1u << 11) | (1u << 8)); /* CH2 and CH3 */
    advance(SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE);
    assert(pwm_left == (CH1_IS_LEFT ? 160 : 340));
    assert(pwm_right == (CH1_IS_LEFT ? 340 : 160));

    set_gray(0, 1u << 10); /* CH1 only */
    advance((CORNER_EDGE_SAMPLES - 1) * SAMPLE_MS, true);
    assert(corner.direction == CORNER_NONE);
    assert(pwm_left == (CH1_IS_LEFT ? 120 : 280));
    assert(pwm_right == (CH1_IS_LEFT ? 280 : 120));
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
    assert(pwm_left == (CH1_IS_LEFT ? 160 : 340));
    assert(pwm_right == (CH1_IS_LEFT ? 340 : 160));

    advance(1, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    assert(pwm_left == (CH1_IS_LEFT ? 80 : 180));
    assert(pwm_right == (CH1_IS_LEFT ? 180 : 80));
    report_status(run_state);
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
    assert(pwm_left == (CH1_IS_LEFT ? 270 : 290));
    assert(pwm_right == (CH1_IS_LEFT ? 290 : 270));

    if (LINE_LOSS_WAIT_MS == 0) {
        start_tracking();
        set_gray(0, 0);
        advance(LOSS_STOP_SAMPLE_DELAY_MS, true);
        assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
        assert(pwm_left == 180 && pwm_right == 180);
        set_gray(0, CH4_B);
        advance(SAMPLE_MS, true);
        assert_braking(LINE_LOST);
        set_centered_line();
        advance(SAMPLE_MS, true);
        assert_braking(LINE_LOST);
        report_status(run_state);
        assert(strcmp(uart_output, "STOP LINE_LOST\r\nSTOP GRAY CH1-8=00010000\r\n") == 0);
    }

    start_tracking();
    set_ch1_corner();
    advance(SAMPLE_MS, true);
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_CONFIRM_SAMPLE_DELAY_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    assert(pwm_left == (CH1_IS_LEFT ? 0 : 180));
    assert(pwm_right == (CH1_IS_LEFT ? 180 : 0));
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
    assert(pwm_left == (CH1_IS_LEFT ? 0 : 180));
    assert(pwm_right == (CH1_IS_LEFT ? 180 : 0));
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_WAIT);
    assert(motor_armed && pwm_left == 0 && pwm_right == 0);
    report_status(run_state);
    assert(strcmp(uart_output, "WAIT_LINE\r\n") == 0);

    set_gray(CH5_A, (1u << 10) | CH4_B | CH5_B);
    advance(SAMPLE_MS, true); /* Ignore an ambiguous shape while braked. */
    assert(run_state == DRIVING && recovery_phase == RECOVERY_WAIT);
    set_gray(0, CH4_B);
    advance(SAMPLE_MS, true);
    assert(recovery_phase == RECOVERY_WAIT && pwm_left == 0 && pwm_right == 0);
    advance(SAMPLE_MS, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_IDLE);
    assert(pwm_left == (CH1_IS_LEFT ? 270 : 290));
    assert(pwm_right == (CH1_IS_LEFT ? 290 : 270));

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

static void test_vision_rescue_only_before_line_lost(void)
{
    start_tracking();
    fake_vis_fresh = true;
    fake_vis_snap.latest.flags = VISION_FLAG_LINE_VALID;
    fake_vis_snap.latest.line_offset = 80;

    set_gray(0, 0);
    bool saw_probe = false;
    bool saw_wait = false;
    for (unsigned step_ms = 0; step_ms < 8000u && recovery_phase != RECOVERY_VISION_RESCUE; step_ms += SAMPLE_MS) {
        advance(SAMPLE_MS, true);
        assert(run_state == DRIVING);
        if (recovery_phase == RECOVERY_PROBE) {
            saw_probe = true;
            /* Normal PROBE must ignore vision and keep pure grayscale straight inertia. */
            assert(pwm_left == 180 && pwm_right == 180);
        } else if (recovery_phase == RECOVERY_WAIT) {
            saw_wait = true;
            assert(pwm_left == 0 && pwm_right == 0);
        }
    }
    if (LINE_LOSS_PROBE_MS != 0) {
        assert(saw_probe);
    }
    if (LINE_LOSS_WAIT_MS != 0) {
        assert(saw_wait);
    }
    assert(run_state == DRIVING && recovery_phase == RECOVERY_VISION_RESCUE);
    assert(pwm_left == 260 && pwm_right == 40);
    report_status(run_state);
    assert(strcmp(uart_output, "VISION_RESCUE\r\n") == 0);

    set_gray(0, CH4_B);
    advance(SAMPLE_MS * REACQUIRE_SAMPLES, true);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_IDLE && !white_pending);

    /* Second line loss when vision still never hits black tape must time out cleanly to LINE_LOST. */
    set_gray(0, 0);
    for (unsigned step_ms = 0; step_ms < 8000u && recovery_phase != RECOVERY_VISION_RESCUE; step_ms += SAMPLE_MS) {
        advance(SAMPLE_MS, true);
    }
    assert(run_state == DRIVING && recovery_phase == RECOVERY_VISION_RESCUE);
    advance(VISION_RESCUE_MS, true);
    assert_braking(LINE_LOST);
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
    set_gray((1u << 5) | CH5_A, CH5_B); /* CH5 and CH6 */
    advance(SAMPLE_MS, true);
    if (CH1_IS_LEFT) {
        assert(pwm_left > 280 && pwm_right < 280);
    } else {
        assert(pwm_left < 280 && pwm_right > 280);
    }
    set_gray(0, 0);
    advance(SAMPLE_MS + LOSS_STOP_SAMPLE_DELAY_MS, true);
    assert_braking(LINE_LOST);
    set_centered_line();
    advance(1000, true);
    assert_braking(LINE_LOST);

    reset_firmware();
    set_centered_line();
    advance(SENSOR_STARTUP_MS + CENTERED_START_MS, true);
    /* Transient ambiguous noise (e.g. CH1 glitch + CH5/CH6 line) must not stop the car. */
    set_gray((1u << 5) | CH5_A, (1u << 10) | CH5_B);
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
    test_vision_rescue_only_before_line_lost();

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
