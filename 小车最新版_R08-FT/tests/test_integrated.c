#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CAR_STM32F1XX_H
typedef struct { uint32_t CRL, CRH, IDR; } GPIO_TypeDef;
static GPIO_TypeDef fake_gpioa, fake_gpiob;
#define GPIOA (&fake_gpioa)
#define GPIOB (&fake_gpiob)
static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static void __disable_irq(void) { irq_mask = 1u; }
static void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }

#include "../src/gray.c"
#include "../src/control.c"
#include "../src/telemetry.c"
#include "../src/app.c"

static bool motor_armed, simulate_motion;
static int16_t pwm_left, pwm_right;
static int32_t count_left, count_right;
static uint32_t simulated_ms;
static Pa6SonarReading ranges[3];

bool Motor_Configure(const MotorWiring *wiring) { return wiring != NULL; }
void Motor_Init(void) { motor_armed = false; }
bool Motor_Arm(void) { motor_armed = true; return true; }
void Motor_Disarm(void) { motor_armed = false; pwm_left = pwm_right = 0; }
void Motor_SetPWM(int16_t left, int16_t right)
{
    assert(motor_armed && irq_mask != 0u);
    assert(left >= -MOTOR_PWM_LIMIT && left <= MOTOR_PWM_LIMIT);
    assert(right >= -MOTOR_PWM_LIMIT && right <= MOTOR_PWM_LIMIT);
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
void DebugUart_Number(int32_t number) { (void)number; }
void DebugUart_PutChar(char c) { (void)c; }
bool DebugUart_ReadByte(uint8_t *byte) { (void)byte; return false; }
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
static void advance(uint32_t duration_ms);
static VisionSnapshot camera;
void VisionUart_GetSnapshot(VisionSnapshot *out) { *out = camera; }
bool VisionUart_IsFresh(const VisionSnapshot *snap, uint32_t now_ms, uint32_t timeout_ms)
{
    return snap->has_received && now_ms - snap->last_rx_ms <= timeout_ms;
}
static void publish(uint8_t seq, int8_t offset, uint8_t flags)
{
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){ .speed_hint=45, .line_offset=offset, .flags=flags, .seq=seq };
    ++camera.rx_frames;
    advance(SAMPLE_MS);
}
bool pa6_sonar_init(void) { return true; }
bool pa6_sonar_poll(uint32_t now_ms, Pa6SonarReading *reading)
{
    (void)now_ms;
    (void)reading;
    return false;
}

static void set_range(Pa6SonarSensor sensor, Pa6SonarStatus status, uint16_t mm)
{
    ranges[sensor] = (Pa6SonarReading){ .sensor = sensor, .status = status, .mm = mm };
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

static void center_line(void)
{
    set_gray(CH5_A, CH4_B | CH5_B); /* CH4 and CH5. */
}

static void all_black_line(void)
{
    set_gray(0xFFFFu, 0xFFFFu);
}

static void advance(uint32_t duration_ms)
{
    static const Pa6SonarSensor order[] = {
        PA6_SONAR_FRONT, PA6_SONAR_LEFT, PA6_SONAR_FRONT, PA6_SONAR_RIGHT
    };

    while (duration_ms-- != 0u) {
        SysTick_Handler();
        if (simulated_ms % 45u == 0u) {
            const Pa6SonarSensor sensor = order[(simulated_ms / 45u - 1u) % 4u];
            ranges[sensor].sample_ms = simulated_ms;
            obstacle_avoidance_record(&avoidance, &ranges[sensor]);
        }
        if (simulate_motion && simulated_ms % SAMPLE_MS == 0u) {
            /* Idealized signed encoder travel in response to the preceding PWM. */
            count_left += pwm_left / 40;
            count_right += pwm_right / 40;
        }
        App_Poll();
        assert(irq_mask == 0u);
    }
}

static void start_tracking(void)
{
    run_state = WAITING;
    last_control_ms = last_encoder_ms = simulated_ms = 0u;
    all_black_pending = false;
    all_black_since_ms = drive_started_ms = normal_track_ms = last_avoid_end_ms = 0u;
    left_start_bar = false;
    finish_pending = false;
    finish_since_ms = 0u;
    irq_mask = 0u;
    count_left = count_right = pwm_left = pwm_right = 0;
    simulate_motion = false;
    avoidance_had_control = false;
    camera = (VisionSnapshot){0};
    App_Init();
    memset(&avoidance_motion, 0, sizeof avoidance_motion);
    set_range(PA6_SONAR_LEFT, PA6_SONAR_CLEAR, 4000u);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    set_range(PA6_SONAR_RIGHT, PA6_SONAR_CLEAR, 4000u);
    all_black_line();
    advance(START_ALL_BLACK_MS);
    assert(run_state == WAITING && !motor_armed);
    advance(SAMPLE_MS);
    assert(run_state == DRIVING && motor_armed && pwm_left == 280 && pwm_right == 280);
    center_line();
    advance(SAMPLE_MS);
    assert(left_start_bar && pwm_left == 280 && pwm_right == 280);
}

static void next_reading(Pa6SonarSensor sensor)
{
    const uint32_t before = ranges[sensor].sample_ms;
    for (unsigned i = 0; i < 180u && ranges[sensor].sample_ms == before; ++i) {
        advance(1u);
    }
    assert(ranges[sensor].sample_ms != before);
}

static void test_track_and_corner(void)
{
    start_tracking();
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B | CH5_B);
    advance(SAMPLE_MS); /* CH1 to CH5: a wide left corner on the verified build. */
    assert(corner.direction == CORNER_LEFT && pwm_left == 0 && pwm_right == 280);
    center_line();
    advance(CORNER_CENTER_SAMPLES * SAMPLE_MS);
    assert(corner.direction == CORNER_NONE && pwm_left == 280 && pwm_right == 280);
}

static void detect_front_obstacle(void)
{
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 220u);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_FOLLOW && pwm_left == 220 && pwm_right == 220);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_CHECK && pwm_left == 0 && pwm_right == 0);
}

static void test_disappearing_obstacle(void)
{
    start_tracking();
    detect_front_obstacle();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    next_reading(PA6_SONAR_FRONT);
    advance(45u); /* Both side probes now have a post-brake reading. */
    assert(avoidance.phase == AVOID_CHECK && pwm_left == 0 && pwm_right == 0);
    next_reading(PA6_SONAR_FRONT);
    advance(SAMPLE_MS);
    assert(avoidance.phase == AVOID_FOLLOW && pwm_left == 280 && pwm_right == 280);
}

static void test_sonar_fault_preempts_line_motion(void)
{
    start_tracking();
    set_gray(0u, 0u);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE && pwm_left == 250 && pwm_right == 250);
    set_range(PA6_SONAR_RIGHT, PA6_SONAR_FAULT, 0u);
    next_reading(PA6_SONAR_RIGHT);
    assert(run_state == DRIVING && pwm_left == 0 && pwm_right == 0);
    advance(1600u);
    assert(run_state == AVOIDANCE_ERROR && avoidance.fault == AVOID_SONAR_FAULT);
    set_range(PA6_SONAR_RIGHT, PA6_SONAR_CLEAR, 4000u);
    center_line();
    advance(200u);
    assert(run_state == AVOIDANCE_ERROR && pwm_left == 0 && pwm_right == 0);
}

static void test_bypass_rejoins_tracking(void)
{
    start_tracking();
    detect_front_obstacle();
    simulate_motion = true;
    advance(180u);
    assert(avoidance.phase == AVOID_SCAN);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    set_gray(0u, 0u);
    for (unsigned steps = 0; steps < 3000u && avoidance.phase != AVOID_REJOIN; ++steps) {
        assert(run_state == DRIVING && avoidance.phase != AVOID_FOLLOW);
        advance(SAMPLE_MS);
    }
    assert(avoidance.phase == AVOID_REJOIN && avoidance.left_line);
    center_line();
    for (unsigned steps = 0; steps < 300u && avoidance.phase != AVOID_FOLLOW; ++steps) {
        advance(SAMPLE_MS);
    }
    assert(run_state == DRIVING && avoidance.phase == AVOID_FOLLOW);
    assert(corner.direction == CORNER_NONE);
    advance(SAMPLE_MS);
    assert(run_state == DRIVING && avoidance.post_bypass && pwm_left == 220 && pwm_right == 220);
    for (unsigned steps = 0; steps < 400u && avoidance.post_bypass; ++steps) {
        advance(SAMPLE_MS);
    }
    assert(run_state == DRIVING && !avoidance.post_bypass);
    assert(pwm_left == 280 && pwm_right == 280);
}

static void test_avoidance_stall_protection(void)
{
    start_tracking();
    detect_front_obstacle();
    simulate_motion = false;
    advance(180u);
    assert(avoidance.phase == AVOID_SCAN);
    advance(MOTION_CHECK_MS);
    assert(run_state == AVOIDANCE_STALL && pwm_left == 0 && pwm_right == 0);
}

static void start_camera_probe(void)
{
    start_tracking();
    publish(254, -70, VISION_FLAG_LINE_VALID);
    assert(pwm_left == 280 && pwm_right == 280);
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(vision.mode == VIS_PASSIVE && !vision.pending);
    publish(255, -50, VISION_FLAG_LINE_VALID);
    advance(20);
    assert(vision.mode == VIS_PASSIVE);
    publish(0, -50, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_STEER && pwm_left == 180 && pwm_right == 250);
}

static void test_camera_recovery(void)
{
    start_camera_probe();
    publish(1, 50, VISION_FLAG_LINE_VALID);
    assert(pwm_left == 250 && pwm_right == 180);
    publish(2, 127, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 250 && pwm_right == 250);
    publish(3, 0, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE);
    publish(4, 0, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_STEER && pwm_left == 250 && pwm_right == 250);
    /* False VISION_FLAG_FINISH_LINE must NEVER freeze the car in VIS_HOLD! */
    publish(5, -50, VISION_FLAG_LINE_VALID | VISION_FLAG_FINISH_LINE);
    assert(vision.mode == VIS_STEER && pwm_left == 180 && pwm_right == 250);
    center_line();
    advance(SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE);
    advance(SAMPLE_MS);
    assert(recovery_phase == RECOVERY_IDLE && pwm_left == 280 && pwm_right == 280);

    start_camera_probe();
    advance(250);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 250 && pwm_right == 250);
    start_camera_probe();
    for (unsigned i = 0; i < 55; ++i) publish(0, -50, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 250 && pwm_right == 250);

    /* Sharp left corner probe + false fin=1 keeps turning into the corner rather than freezing (0,0). */
    start_tracking();
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B | CH5_B);
    advance(SAMPLE_MS);
    assert(corner.direction == CORNER_LEFT && pwm_left == 0 && pwm_right == 280);
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE && pwm_left == 0 && pwm_right == 250);
    publish(10, 0, VISION_FLAG_FINISH_LINE);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 0 && pwm_right == 250);

    start_camera_probe();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 130);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_CHECK && !pwm_left && !pwm_right);
    start_camera_probe();
    for (unsigned i = 1; i < 165; ++i) {
        publish((uint8_t)i, 40, VISION_FLAG_LINE_VALID);
        advance(15);
    }
    assert(recovery_phase == RECOVERY_WAIT && !pwm_left && !pwm_right);
    advance(LINE_LOSS_WAIT_MS);
    assert(run_state == LINE_LOST && !pwm_left && !pwm_right);
}

static void test_finish_line_with_avoidance_guard(void)
{
    start_tracking();
    detect_front_obstacle();
    simulate_motion = true;
    advance(180u);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    set_gray(0u, 0u);
    for (unsigned steps = 0; steps < 3000u && avoidance.phase != AVOID_REJOIN; ++steps) {
        advance(SAMPLE_MS);
    }
    center_line();
    for (unsigned steps = 0; steps < 300u && avoidance.phase != AVOID_FOLLOW; ++steps) {
        advance(SAMPLE_MS);
    }
    assert(avoidance.phase == AVOID_FOLLOW);
    /* Right after avoidance resume (< FINISH_POST_AVOID_MS), 0xFF must not prematurely stop. */
    all_black_line();
    advance(FINISH_CONFIRM_MS + SAMPLE_MS);
    assert(run_state == DRIVING);
    center_line();
    advance(FINISH_ARM_AFTER_MS + FINISH_POST_AVOID_MS);
    assert(run_state == DRIVING && normal_track_ms >= FINISH_TRACK_HISTORY_MS);
    all_black_line();
    advance(FINISH_CONFIRM_MS);
    assert(run_state == DRIVING);
    advance(SAMPLE_MS);
    assert(run_state == FINISHED && pwm_left == 0 && pwm_right == 0);
}

int main(void)
{
    test_camera_recovery();
    puts("PASS camera directions, invalid/timeout/replay, gray handover, sonar priority and timeout");
    test_track_and_corner();
    test_disappearing_obstacle();
    test_sonar_fault_preempts_line_motion();
    test_bypass_rejoins_tracking();
    test_avoidance_stall_protection();
    test_finish_line_with_avoidance_guard();
    puts("PA6 200 Hz integrated tracking, clearance, sonar fault, stall and lane rejoin passed");
    return 0;
}
