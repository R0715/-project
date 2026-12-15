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
static bool print_trace;
void DebugUart_Write(const char *message) { if (print_trace) fputs(message, stdout); }
void DebugUart_Number(int32_t number) { if (print_trace) printf("%d", (int)number); }
void DebugUart_PutChar(char c) { if (print_trace) putchar(c); }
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
    camera.latest = (VisionDecision){ .speed_hint=19, .line_offset=offset, .flags=flags, .seq=seq };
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

#define CH4_B (1u << 1)
#define CH5_A (1u << 4)

static void center_line(void)
{
    set_gray(CH5_A, CH4_B); /* CH4 and CH5. */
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
        const ControlStatus snap = Control_Status();
        assert(snap.pwm_left == pwm_left && snap.pwm_right == pwm_right);
        if (snap.guide_active) {
            assert(snap.state == DRIVING && snap.guide_allowed &&
                   (!snap.black_mask || avoidance.phase == AVOID_RESCUE ||
                    ((avoidance.realigning || avoidance.cross.active) && vision.pivot)));
            assert(snap.guide_left * 10 == pwm_left && snap.guide_right * 10 == pwm_right);
            assert((pwm_left || pwm_right) && (snap.guide_sources & snap.guide_active) != 0u);
        }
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
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B);
    advance(SAMPLE_MS); /* CH1 to CH5: a wide left corner on the verified build. */
    assert(corner.direction == CORNER_LEFT && pwm_left == 0 && pwm_right == 320);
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

static void enter_rejoin(void)
{
    start_tracking();
    detect_front_obstacle();
    simulate_motion = true;
    advance(180u);
    assert(avoidance.phase == AVOID_SCAN);
    set_gray(0u, 0u);
    for (unsigned steps = 0; steps < 3000u && avoidance.phase != AVOID_REJOIN; ++steps) {
        if (avoidance.phase != AVOID_SCAN) {
            set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
        }
        assert(run_state == DRIVING && avoidance.phase != AVOID_FOLLOW);
        publish((uint8_t)steps, 81, VISION_FLAG_LINE_VALID);
        assert(vision.mode == VIS_PASSIVE && !vision.pending);
    }
    assert(avoidance.phase == AVOID_REJOIN && avoidance.left_line);
}

static void test_bypass_rejoins_tracking(void)
{
    enter_rejoin();
    center_line();
    for (unsigned steps = 0; steps < 300u && avoidance.phase != AVOID_FOLLOW; ++steps) {
        publish((uint8_t)steps, -81, VISION_FLAG_LINE_VALID);
        assert(vision.mode == VIS_PASSIVE && !vision.pending);
    }
    assert(run_state == DRIVING && avoidance.phase == AVOID_FOLLOW);
    assert(corner.direction == CORNER_NONE);
    advance(SAMPLE_MS);
    assert(run_state == DRIVING && avoidance.post_bypass && pwm_left == 220 && pwm_right == 220);
    for (unsigned steps = 0; steps < 400u && avoidance.post_bypass; ++steps) {
        advance(SAMPLE_MS);
    }
    assert(run_state == DRIVING && !avoidance.post_bypass);
    /* Rearming sonar after 120 mm must not release the 250 mm slow handoff. */
    assert(pwm_left == 220 && pwm_right == 220);
    advance(1000);
    assert(pwm_left == 280 && pwm_right == 280);
}

static void reach_rescue(void)
{
    enter_rejoin();
    for (unsigned i = 0; i < 2000 && avoidance.phase == AVOID_REJOIN; ++i) {
        publish((uint8_t)i, -81, VISION_FLAG_LINE_VALID);
        assert(vision.mode == VIS_PASSIVE && !vision.pending);
    }
    assert(run_state == DRIVING && avoidance.phase == AVOID_RESCUE && !avoidance.check.grace);
    assert(!pwm_left && !pwm_right);
    publish(99, -81, VISION_FLAG_LINE_VALID); /* Brake tick, not eligible. */
    assert(!vision.pending && !pwm_left && !pwm_right);
}

static void start_bypass_rescue(void)
{
    reach_rescue();
    /* Frame 1 drives immediately without 2-frame confirmation delay. */
    publish(100, -31, VISION_MAP_DRIVE);
    assert(vision.mode == VIS_STEER && pwm_left < pwm_right && pwm_right == 190);
}

static void test_bypass_rescue(void)
{
    start_bypass_rescue();
    assert(Control_Status().guide_active && !Control_Status().guide_handoffs);
    publish(102, 31, VISION_MAP_DRIVE);
    assert(pwm_left == 190 && pwm_right < pwm_left);
    center_line();
    advance(SAMPLE_MS);
    assert(!pwm_left && !pwm_right && !vision.pending);
    for (unsigned i = 0; i < 4; ++i) publish((uint8_t)i, -90, VISION_MAP_DRIVE);
    assert(avoidance.phase == AVOID_VERIFY && !completed_bypasses);
    for (unsigned i = 0; i < 110 && !completed_bypasses; ++i) {
        publish((uint8_t)i, -90, VISION_MAP_DRIVE);
        assert(vision.mode == VIS_PASSIVE && !vision.pending);
    }
    assert(avoidance.phase == AVOID_FOLLOW && completed_bypasses == 1 && run_state == DRIVING);
    assert(Control_Status().guide_sources == GUIDE_MAP && Control_Status().guide_handoffs == 1);

    /* Stale packet (> 350 ms) pauses motors, while split mask still allows rescue drive. */
    start_bypass_rescue();
    publish(102, 127, 0);
    assert(!vision.pending && !pwm_left && !pwm_right);
    publish(103, 31, VISION_MAP_DRIVE);
    assert(vision.mode == VIS_STEER && pwm_left == 190);
    advance(400);
    assert(vision.mode == VIS_PASSIVE && !pwm_left && !pwm_right);
    set_gray(CH5_A, (1u << 10) | CH4_B);
    publish(105, 31, VISION_MAP_DRIVE);
    assert(vision.mode == VIS_STEER && pwm_left == 190);

    /* Sonar echoes (145 mm / 80 mm) no longer block or abort rescue. */
    start_bypass_rescue();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 145);
    next_reading(PA6_SONAR_FRONT);
    publish(103, 0, VISION_MAP_DRIVE);
    assert(run_state == DRIVING && pwm_left == 190 && pwm_right == 190);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 80);
    next_reading(PA6_SONAR_FRONT);
    publish(104, 0, VISION_MAP_DRIVE);
    assert(run_state == DRIVING && motor_armed && pwm_left == 190 && pwm_right == 190);

    /* Time and distance limits no longer abort rescue. */
    reach_rescue();
    advance(5000);
    assert(run_state == DRIVING && motor_armed && avoidance.phase == AVOID_RESCUE);

    start_bypass_rescue();
    for (unsigned i = 0; i < 6000 && run_state == DRIVING; ++i)
        publish((uint8_t)(102 + i), 0, VISION_MAP_DRIVE);
    assert(run_state == DRIVING && motor_armed && avoidance.phase == AVOID_RESCUE);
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

static void start_camera_rescue(void)
{
    start_tracking();
    publish(254, -70, VISION_FLAG_LINE_VALID);
    assert(pwm_left == 280 && pwm_right == 280);
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(vision.mode == VIS_PASSIVE && !vision.pending);
    /* Keep publishing fresh steering commands for the entire original probe. */
    const uint32_t start = simulated_ms;
    for (uint32_t i = 1; i < LINE_LOSS_PROBE_MS / SAMPLE_MS; ++i) {
        publish((uint8_t)i, i % 2 ? 81 : -70, VISION_FLAG_LINE_VALID);
        assert(recovery_phase == RECOVERY_PROBE && !vision.pending && vision.mode == VIS_PASSIVE);
        assert(pwm_left == 250 && pwm_right == 250);
    }
    advance(SAMPLE_MS);
    assert(simulated_ms - start == LINE_LOSS_PROBE_MS);
    assert(recovery_phase == RECOVERY_WAIT && !vision.pending && !pwm_left && !pwm_right);
    /* A snapshot stamped in the braking tick must not count as frame one. */
    publish(254, 81, VISION_FLAG_LINE_VALID);
    advance(15);
    assert(!vision.pending && !pwm_left && !pwm_right);
    publish(255, -50, VISION_FLAG_LINE_VALID);
    advance(20);
    assert(vision.mode == VIS_PASSIVE && !pwm_left && !pwm_right);
    publish(0, -50, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && !pwm_left && !pwm_right);
}

static void test_camera_recovery(void)
{
    start_camera_rescue();
    /* Legacy camera, MEM and search frames can never actuate this board. */
    publish(1, 50, VISION_FLAG_LINE_VALID);
    publish(2, 127, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && !pwm_left && !pwm_right);
    center_line();
    advance(2*SAMPLE_MS);
    assert(recovery_phase == RECOVERY_IDLE && !guide.handoffs);

    /* Sharp left corner probe + false fin=1 keeps turning into the corner rather than freezing (0,0). */
    start_tracking();
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B);
    advance(SAMPLE_MS);
    assert(corner.direction == CORNER_LEFT && pwm_left == 0 && pwm_right == 320);
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE && pwm_left == 0 && pwm_right == 250);
    publish(10, 0, VISION_FLAG_FINISH_LINE);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 0 && pwm_right == 250);
    publish(11, 81, VISION_FLAG_LINE_VALID);
    publish(12, 81, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 0 && pwm_right == 250);
    center_line();
    advance(2 * SAMPLE_MS);
    assert(recovery_phase == RECOVERY_IDLE && pwm_left == 280 && pwm_right == 280);
    assert(!guide.handoffs && !guide.sources && !guide.allowed); /* Blind recovery. */

    start_camera_rescue();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 130);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_CHECK && !pwm_left && !pwm_right);
    assert(vision.mode == VIS_PASSIVE);
    start_camera_rescue();
    for (unsigned i = 1; simulated_ms - wait_since_ms < LINE_LOSS_WAIT_MS; ++i)
        publish((uint8_t)i, 40, VISION_FLAG_LINE_VALID);
    assert(run_state == LINE_LOST && !pwm_left && !pwm_right);
    publish(42, 40, VISION_FLAG_LINE_VALID);
    assert(!motor_armed && !pwm_left && !pwm_right);
    start_camera_rescue();
    set_gray(CH5_A, (1u << 10) | CH4_B);
    advance(SAMPLE_MS);
    assert(vision.mode == VIS_PASSIVE && !pwm_left && !pwm_right);
    assert(recovery_phase == RECOVERY_WAIT);
}

static void test_finish_line_with_avoidance_guard(void)
{
    start_tracking();
    detect_front_obstacle();
    simulate_motion = true;
    advance(180u);
    set_gray(0u, 0u);
    for (unsigned steps = 0; steps < 3000u && avoidance.phase != AVOID_REJOIN; ++steps) {
        if (avoidance.phase != AVOID_SCAN) {
            set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
        }
        advance(SAMPLE_MS);
    }
    center_line();
    for (unsigned steps = 0; steps < 300u && avoidance.phase != AVOID_FOLLOW; ++steps) {
        advance(SAMPLE_MS);
    }
    assert(avoidance.phase == AVOID_FOLLOW);
    assert(completed_bypasses == 1u);
    /* Right after avoidance resume (< FINISH_POST_AVOID_MS), 0xFF must not prematurely stop. */
    all_black_line();
    advance(FINISH_CONFIRM_MS + SAMPLE_MS);
    assert(run_state == DRIVING);
    center_line();
    advance(FINISH_ARM_AFTER_MS + FINISH_POST_AVOID_MS);
    all_black_line();
    advance(30);
    assert(run_state == DRIVING && !finish_pending);
    center_line();
    advance(23000);
    assert(long_approach);
    assert(run_state == DRIVING && normal_track_ms >= FINISH_TRACK_HISTORY_MS);
    all_black_line();
    advance(FINISH_CONFIRM_MS);
    assert(run_state == DRIVING);
    advance(SAMPLE_MS);
    assert(run_state == FINISHED && pwm_left == 0 && pwm_right == 0);
}

static void final_approach(void)
{
    start_tracking();
    advance(FINISH_ARM_AFTER_MS);
    completed_bypasses = 4;
    last_avoid_end_ms = simulated_ms;
    all_black_line();
    advance(3 * SAMPLE_MS);
    assert(run_state == DRIVING);
    center_line();
    advance(FINISH_FINAL_GUARD_MS);
    assert(pwm_left == 220 && pwm_right == 220);
}

static void test_finish_sweep(void)
{
    const uint16_t left = (1u << 10) | (1u << 11) | (1u << 8) | CH4_B;
    const uint16_t right = CH5_A | (1u << 5) | (1u << 12) | (1u << 15);
    final_approach();
    set_gray(0, left);
    advance(4 * SAMPLE_MS);
    assert(run_state == DRIVING); /* A sustained one-sided corner. */
    set_gray(CH5_A | (1u << 5), CH4_B | (1u << 8));
    advance(SAMPLE_MS);
    assert(run_state == DRIVING);
    set_gray(right, 0);
    advance(SAMPLE_MS);
    assert(run_state == FINISHED && !motor_armed);

    final_approach();
    set_gray(right, 0);
    advance(SAMPLE_MS);
    set_gray(CH5_A | (1u << 5), CH4_B | (1u << 8));
    advance(SAMPLE_MS);
    set_gray(0, left);
    advance(SAMPLE_MS);
    assert(run_state == FINISHED);

    final_approach();
    set_gray(0, left);
    advance(SAMPLE_MS);
    set_gray(CH5_A | (1u << 5), CH4_B | (1u << 8));
    advance(FINISH_SWEEP_MS + SAMPLE_MS);
    set_gray(right, 0);
    advance(SAMPLE_MS);
    assert(run_state == DRIVING);
    set_gray(right & ~CH5_A, left & ~CH4_B); /* Split six-channel print. */
    advance(4 * SAMPLE_MS);
    assert(run_state == DRIVING);

    final_approach();
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE);
    set_gray(right, CH4_B | (1u << 8));
    advance(FINISH_CONFIRM_MS + SAMPLE_MS);
    assert(run_state == FINISHED && !motor_armed);

    final_approach();
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + LINE_LOSS_PROBE_MS + 2 * SAMPLE_MS);
    publish(1, 81, VISION_FLAG_LINE_VALID);
    publish(2, 81, VISION_FLAG_LINE_VALID);
    assert(recovery_phase == RECOVERY_WAIT && vision.mode == VIS_PASSIVE);
    all_black_line();
    advance(SAMPLE_MS);
    assert(vision.mode == VIS_PASSIVE && !pwm_left && !pwm_right);
    advance(FINISH_CONFIRM_MS);
    assert(run_state == FINISHED && !motor_armed);

    start_tracking();
    advance(FINISH_ARM_AFTER_MS);
    completed_bypasses = 3;
    set_gray(right, CH4_B | (1u << 8));
    advance(FINISH_CONFIRM_MS + SAMPLE_MS);
    assert(run_state == DRIVING);
}

static void test_finish_two_bypasses(void)
{
    start_tracking();
    completed_bypasses = 2;
    simulate_motion = true;
    advance(20000);
    assert(!long_approach && run_state == DRIVING); /* time alone */
    advance(15000);
    assert(long_approach && run_state == DRIVING);
    assert(pwm_left == 220 && pwm_right == 220);
    /* A slanted bar sweeps left, center and right in successive samples. */
    set_gray(0,(1u<<10)|(1u<<11)|(1u<<8)|CH4_B);
    advance(SAMPLE_MS);
    set_gray(CH5_A|(1u<<5),CH4_B|(1u<<8));
    advance(SAMPLE_MS);
    set_gray(CH5_A|(1u<<5)|(1u<<12)|(1u<<15),0);
    advance(SAMPLE_MS);
    assert(run_state == FINISHED && !motor_armed);
}

static void suggest(uint8_t seq, uint8_t flag, int8_t offset)
{
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){.speed_hint=19, .line_offset=offset, .flags=flag, .seq=seq};
    ++camera.rx_frames;
    advance(SAMPLE_MS);
}

static void hold_frame(uint8_t seq)
{
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){.flags=VISION_MAP_WAIT,.seq=seq,.line_offset=127};
    advance(40);
}

static void test_map_wait_and_limits(void)
{
    reach_rescue();
    const uint32_t start=avoidance.phase_ms;
    set_range(PA6_SONAR_FRONT,PA6_SONAR_ECHO,192);
    next_reading(PA6_SONAR_FRONT);
    hold_frame(1);
    assert(avoidance.extended_search && vision.reason==GUIDE_WAIT && !pwm_left && !pwm_right);
    hold_frame(2);
    assert(avoidance.extended_search && vision.reason==GUIDE_WAIT);
    for (int i=0;i<50;i++) hold_frame((uint8_t)(3+i));
    assert(avoidance.phase_ms==start && avoidance.phase==AVOID_RESCUE);
    /* Front echo, chunk length, and scan_limit do not block or abort rescue. */
    suggest(53,VISION_MAP_DRIVE,0);
    assert(pwm_left==190 && pwm_right==190 && avoidance.attempts==1);
    suggest(55,VISION_MAP_TURN,55);
    assert(pwm_left==190 && pwm_right==-190);
    set_range(PA6_SONAR_FRONT,PA6_SONAR_ECHO,160);
    next_reading(PA6_SONAR_FRONT);
    suggest(56,VISION_MAP_TURN,55);
    assert(pwm_left==190 && pwm_right==-190 && run_state==DRIVING);
    set_range(PA6_SONAR_FRONT,PA6_SONAR_CLEAR,4000);
    suggest(57,VISION_MAP_DRIVE,0);
    assert(pwm_left>0 && pwm_right>0 && avoidance.phase_ms==start);
    for (int i=0;i<550;i++) suggest((uint8_t)(59+i),VISION_MAP_DRIVE,0);
    assert(pwm_left>0 && pwm_right>0 && avoidance.rescue_twice>=600);
    avoidance.rescue_turn=MAP_TURN_MM-1;
    count_left+=12;
    advance(5);
    assert(motor_armed && run_state==DRIVING && avoidance.phase==AVOID_RESCUE);

    start_camera_rescue();
    advance(350);
    hold_frame(1); hold_frame(2); hold_frame(3);
    assert(avoidance.ordinary_search && avoidance.extended_search && !pwm_left && !pwm_right);
    advance(MAP_LIMIT_MS);
    assert(motor_armed && run_state==DRIVING && avoidance.phase==AVOID_RESCUE);
}

static void test_navigation_commands(void)
{
    start_tracking();
    suggest(1,VISION_FLAG_SPIN,100);
    suggest(2,VISION_FLAG_SPIN,100);
    assert(!guide.sources && pwm_left>0 && pwm_right>0);
    start_camera_rescue();
    advance(340);
    for (uint8_t k=1;k<7;k++) suggest(k,VISION_MAP_DRIVE,20);
    assert(avoidance.phase==AVOID_RESCUE && avoidance.ordinary_search);
    assert(pwm_left>pwm_right && (guide.sources&GUIDE_MAP));
    simulate_motion=true;
    center_line();
    advance(500);
    assert(guide.handoffs==1 && completed_bypasses==0 && run_state==DRIVING);
    simulate_motion=false;
    start_tracking();
    reach_rescue();
    suggest(1,VISION_FLAG_MEMORY,-40);
    assert(!pwm_left && !pwm_right);
    suggest(2,VISION_MAP_DRIVE,40);
    assert(guide.sources==GUIDE_MAP && pwm_left>pwm_right);
    suggest(4,VISION_FLAG_MEMORY,20);
    assert(guide.sources==GUIDE_MAP && !pwm_left && !pwm_right);
    for (unsigned i=0; i<3; ++i) {
        const uint8_t retired[] = {VISION_FLAG_SWEEP,VISION_FLAG_SPIN,VISION_FLAG_MAP};
        suggest(6,retired[i],100);
        suggest(7,retired[i],100);
        assert(!pwm_left && !pwm_right);
    }
    suggest(8,VISION_MAP_TURN,-30);
    assert(pwm_left==-190 && pwm_right==190);
    advance(360);
    assert(!pwm_left && !pwm_right && run_state==DRIVING);
    suggest(10,VISION_MAP_TURN,30);
    assert(pwm_left>0 && pwm_right<0);
    center_line();
    advance(SAMPLE_MS);
    assert(!pwm_left && !pwm_right && !guide.allowed);
    advance(500);
    assert(guide.handoffs==1 && completed_bypasses==1 && run_state==DRIVING);

    /* Sonar echoes (192 mm / 90 mm) do not interrupt or abort MAP_TURN rescue. */
    reach_rescue();
    suggest(20,VISION_MAP_TURN,60);
    set_range(PA6_SONAR_FRONT,PA6_SONAR_ECHO,192);
    next_reading(PA6_SONAR_FRONT);
    suggest(21,VISION_MAP_TURN,60);
    assert(pwm_left>0 && pwm_right<0 && run_state==DRIVING);
    set_range(PA6_SONAR_FRONT,PA6_SONAR_ECHO,90);
    next_reading(PA6_SONAR_FRONT);
    suggest(22,VISION_MAP_TURN,60);
    assert(pwm_left>0 && pwm_right<0 && run_state==DRIVING);

    /* A provisional stripe before the first MAP packet need not end the window. */
    reach_rescue();
    const uint32_t before=avoidance.phase_ms;
    center_line();advance(35);
    assert(avoidance.phase==AVOID_VERIFY);
    set_gray(CH5_A,(1u<<10)|CH4_B);advance(5);
    assert(avoidance.phase==AVOID_RESCUE && avoidance.retries==1 && avoidance.phase_ms==before);
    set_gray(0,0);advance(80);
    suggest(1,VISION_MAP_DRIVE,0);
    assert(avoidance.extended_search && pwm_left>0 && pwm_right>0);

    start_bypass_rescue();
    const uint32_t start=avoidance.phase_ms;
    for(unsigned i=0;i<3;i++) {
        center_line();
        advance(35);
        assert(avoidance.phase==AVOID_VERIFY);
        set_gray(CH5_A,(1u<<10)|CH4_B);
        advance(5);
        assert(avoidance.phase==AVOID_RESCUE && avoidance.phase_ms==start);
        assert(avoidance.retries==i+1);
        set_gray(0,0);
        advance(80);
        suggest((uint8_t)(7+i),VISION_MAP_DRIVE,-20);
        assert(pwm_left>0 && pwm_right>0);
    }
    center_line();advance(500);
    assert(guide.handoffs==1 && completed_bypasses==1);
    start_bypass_rescue();
    advance(MAP_LIMIT_MS+100);
    assert(motor_armed && run_state==DRIVING && avoidance.phase==AVOID_RESCUE);
}

static void side_frame(uint8_t seq, uint8_t obstacle)
{
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){.obs_side=obstacle, .flags=VISION_SIDE,
        .line_offset=VISION_UART_OFFSET_INVALID, .seq=seq};
    advance(40);
}

static void test_preset_side(void)
{
    /* 18:22:58 CHECK: 283 mm approach, then L/F/R all CLEAR. */
    for (int variant=0; variant<8; ++variant) {
        start_tracking();
        advance(200);
        avoidance.phase = AVOID_CHECK;
        avoidance.phase_ms = simulated_ms;
        avoidance.check_trigger = "APPROACH";
        avoidance.approach_range_mm = 283;
        avoidance.approach_ms = simulated_ms - (variant==4 ? 1200u : 280u);
        advance(10);
        for (uint8_t seq=1; seq<=6 && avoidance.phase==AVOID_CHECK; ++seq) {
            camera.has_received = true;
            camera.last_rx_ms = simulated_ms;
            camera.latest = (VisionDecision){
                .obs_side=VISION_OBS_RIGHT,
                .line_offset=(int8_t)(variant==5 ? 1 : variant==6 ? 2 :
                                     variant==7 ? (seq%2 ? 1 : 3) : VISION_UART_OFFSET_INVALID),
                .flags=(variant==1 || (variant==2 && seq%2))?VISION_SIDE:VISION_PRESET,
                .seq=variant==3?1:seq
            };
            advance(40);
        }
        if (variant==0 || variant==5) {
            assert(avoidance.phase==AVOID_TURN_OUT && avoidance.preset_used);
            assert(avoidance.route_pin==(variant==5 ? 1 : 0));
            assert(avoidance.side==-1 && avoidance.pass_mm==283);
        } else {
            assert(avoidance.phase==AVOID_SCAN && !avoidance.preset_used);
        }
    }
}

static void test_visual_side(void)
{
    for (uint8_t side=1;side<=2;++side) {
        start_tracking();
        side_frame(1,side);
        side_frame(2,side);
        assert(avoidance.phase==AVOID_FOLLOW && !guide.sources);
        detect_front_obstacle();
        advance(10);
        for (uint8_t seq=3;seq<=7 && avoidance.phase==AVOID_CHECK;seq++) side_frame(seq,side);
        assert(avoidance.phase==AVOID_TURN_OUT && avoidance.visual_used);
        assert(avoidance.side==(side==1?1:-1) && !guide.sources);
    }
    start_tracking();
    detect_front_obstacle();advance(10);
    for(int i=0;i<5;i++)side_frame(1,VISION_OBS_LEFT);
    assert(avoidance.phase==AVOID_SCAN && !avoidance.visual_used);
    start_tracking();
    detect_front_obstacle();advance(10);
    set_range(PA6_SONAR_RIGHT,PA6_SONAR_ECHO,120);
    for(uint8_t i=0;i<7;i++)side_frame(i,VISION_OBS_LEFT);
    assert(!pwm_left && !pwm_right && avoidance.phase==AVOID_CHECK);
}

static void test_check_cancel_preserves_nonzero_probe_pwm(void)
{
    start_tracking();
    assert(pwm_left == 280 && pwm_right == 280);
    detect_front_obstacle();

    /* False alarm clears back to FOLLOW, then immediate line loss probes at nonzero PWM. */
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    next_reading(PA6_SONAR_FRONT);
    advance(45u);
    next_reading(PA6_SONAR_FRONT);
    advance(SAMPLE_MS);
    assert(avoidance.phase == AVOID_FOLLOW && run_state == DRIVING);

    set_gray(0u, 0u);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(run_state == DRIVING && recovery_phase == RECOVERY_PROBE);
    assert(pwm_left == 250 && pwm_right == 250);
}

static void test_stable_profile(void)
{
    start_tracking();
    for (unsigned i = 0; i <= COURSE_BYPASSES; ++i) {
        completed_bypasses = (uint8_t)i;
        center_line();
        advance(50);
        assert(pwm_left == 280 && pwm_right == 280);
        assert(config.kp == 0.20f && config.kd == 0.002f);
        assert(config.curve_min_base_percent == 20 && config.max_percent == 34);
    }
    completed_bypasses = 2;
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 450);
    next_reading(PA6_SONAR_FRONT);
    set_gray(1u << 15, 0);
    advance(35);
    assert(corner.direction == CORNER_RIGHT && pwm_left == 220 && !pwm_right);

    /* 19:51:46: second handoff, then edge after only 59 mm. */
    enter_rejoin();
    completed_bypasses = 1;
    center_line();
    for (int i=0; i<300 && avoidance.phase!=AVOID_FOLLOW; ++i) advance(SAMPLE_MS);
    assert(completed_bypasses==2);
    set_gray(1u<<15,0);
    advance(160);
    assert(corner.direction==CORNER_RIGHT && pwm_left==220 && !pwm_right);
}

static void test_repeated_loss(void)
{
    start_tracking();
    completed_bypasses = 2;
    advance(16000);
    for (int i=0; i<2; ++i) {
        set_gray(0,0);
        advance(450);
        assert(recovery_phase==RECOVERY_PROBE && !guide.allowed);
        center_line();
        advance(200);
    }
    set_gray(0,0);
    advance(320);
    assert(recovery_phase==RECOVERY_WAIT && guide.allowed && !pwm_left && !pwm_right);
    center_line();
    advance(2*SAMPLE_MS);
    all_black_line();
    advance(30);
    assert(run_state==DRIVING && !finish_pending && !guide.allowed);
    center_line();
    advance(600);
    set_gray(0,0);
    advance(2000);
    assert(recovery_phase==RECOVERY_PROBE && !guide.allowed);
    advance(1100);
    assert(recovery_phase==RECOVERY_WAIT && guide.allowed);

    start_tracking();
    completed_bypasses=2;
    advance(16400);
    all_black_line();
    advance(30);
    assert(run_state==DRIVING && !finish_pending);
}

static void realign_request(uint8_t seq)
{
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){.flags=VISION_REALIGN,.seq=seq,.line_offset=127};
    advance(40);
}

static void test_cross_contact(void)
{
    /* No edge history: brake briefly on broad marks, hold on all-black. */
    start_bypass_rescue();
    set_gray(0xffff, CH4_B);
    suggest(102,VISION_MAP_TURN,30);
    assert(!guide.allowed && !pwm_left && !pwm_right);
    advance(30);
    suggest(103,VISION_MAP_TURN,30);
    assert(guide.allowed && pwm_left==190 && pwm_right==-190);
    all_black_line();
    suggest(103,VISION_MAP_TURN,30);
    assert(!guide.allowed && !pwm_left && !pwm_right);
    suggest(104,VISION_MAP_DRIVE,0);
    assert(!guide.allowed && !pwm_left && !pwm_right);
    set_gray(0,0);
    suggest(105,VISION_MAP_TURN,30);
    assert(pwm_left>0 && pwm_right<0);
    center_line();
    advance(5);
    assert(!guide.allowed && !pwm_left && !pwm_right);
    advance(30);
    assert(avoidance.phase==AVOID_VERIFY);
    advance(500);
    assert(avoidance.phase==AVOID_FOLLOW && guide.handoffs==1);

    final_approach();
    all_black_line();
    suggest(1,VISION_MAP_TURN,30); suggest(2,VISION_MAP_TURN,30);
    advance(FINISH_CONFIRM_MS);
    assert(run_state==FINISHED && !motor_armed && !guide.allowed);
}

static void test_rescue_motor_protection_intact(void)
{
    /* 1. PWM cap (REJOIN_RESCUE_PERCENT = 24 -> 240 PWM) holds even if RDK sends speed_hint=100. */
    reach_rescue();
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){.speed_hint=100, .line_offset=0, .flags=VISION_MAP_DRIVE, .seq=1};
    ++camera.rx_frames;
    advance(SAMPLE_MS);
    assert(run_state == DRIVING && pwm_left == 240 && pwm_right == 240);

    /* 2. Stall protection (AVOIDANCE_STALL) still stops motors if wheels stall in AVOID_RESCUE. */
    reach_rescue();
    simulate_motion = false;
    for (unsigned i = 0; i < (MOTION_CHECK_MS / SAMPLE_MS) + 20u && run_state == DRIVING; ++i) {
        suggest((uint8_t)(10 + i), VISION_MAP_DRIVE, 0);
    }
    assert(run_state == AVOIDANCE_STALL && !motor_armed && pwm_left == 0 && pwm_right == 0);

    /* 3. Encoder spike protection (ENCODER_RATE) still triggers in AVOID_RESCUE. */
    start_bypass_rescue();
    count_left += 500;
    advance(ENCODER_WINDOW_MS);
    assert(run_state == ENCODER_RATE && !motor_armed && pwm_left == 0 && pwm_right == 0);

    /* 4. Control loop deadline protection (CONTROL_TIMEOUT) still triggers in AVOID_RESCUE. */
    start_bypass_rescue();
    for (unsigned i = 0; i <= CONTROL_DEADLINE_MS + 5u; ++i) {
        SysTick_Handler();
    }
    assert(run_state == CONTROL_TIMEOUT && !motor_armed && pwm_left == 0 && pwm_right == 0);
}

static void test_realign(void)
{
    start_tracking();
    advance(1800);
    set_range(PA6_SONAR_LEFT,PA6_SONAR_ECHO,205);
    next_reading(PA6_SONAR_LEFT);
    realign_request(251); realign_request(252);
    assert(!realign.used);
    set_range(PA6_SONAR_LEFT,PA6_SONAR_CLEAR,4000);
    advance(500);
    realign_request(1); realign_request(1);
    assert(!realign.used);
    realign_request(2);
    assert(avoidance.realigning && !pwm_left && !pwm_right);
    advance(240);
    suggest(3,VISION_MAP_DRIVE,0); suggest(4,VISION_MAP_DRIVE,0);
    assert(!pwm_left && !pwm_right);
    advance(150);
    simulate_motion=true;
    suggest(5,VISION_MAP_TURN,24); suggest(6,VISION_MAP_TURN,24);
    assert(pwm_left>0 && pwm_right<0);
    set_gray(0,0);
    for (unsigned i=0;i<160 && avoidance.rescue_turn<420;i++) {
        suggest((uint8_t)(7+i),VISION_MAP_TURN,24);
        advance(10);
    }
    assert(avoidance.left_origin && avoidance.rescue_turn>=420);
    center_line(); advance(5);
    assert(!guide.allowed && !pwm_left && !pwm_right);
    advance(600);
    assert(run_state==DRIVING && avoidance.phase==AVOID_FOLLOW && !completed_bypasses);
    realign_request(220); realign_request(221);
    assert(!avoidance.realigning);
    start_tracking(); advance(1800);
    realign_request(1); realign_request(2);
    advance(5100);
    assert(!motor_armed && !strcmp(avoidance.rescue_exit,"REALIGN_LIMIT"));
}

static void test_estop_and_lift_stop(void)
{
    /* 1. E-stop during WAITING suppresses all-black launch. */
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
    set_range(PA6_SONAR_LEFT, PA6_SONAR_CLEAR, 4000u);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    set_range(PA6_SONAR_RIGHT, PA6_SONAR_CLEAR, 4000u);
    all_black_line();
    for (unsigned i = 0; i < (START_ALL_BLACK_MS / 100u) + 3u; ++i) {
        camera.has_received = true;
        camera.last_rx_ms = simulated_ms;
        camera.latest = (VisionDecision){
            .speed_hint = 0u,
            .obs_side = 0u,
            .line_offset = VISION_UART_OFFSET_INVALID,
            .flags = VISION_ESTOP,
            .seq = (uint8_t)i,
        };
        ++camera.rx_frames;
        advance(100u);
    }
    assert(run_state == WAITING && !motor_armed && pwm_left == 0 && pwm_right == 0);

    /* 2. E-stop immediately disarms a driving car. */
    start_tracking();
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){
        .speed_hint = 0u,
        .obs_side = 0u,
        .line_offset = VISION_UART_OFFSET_INVALID,
        .flags = VISION_ESTOP,
        .seq = 1u,
    };
    ++camera.rx_frames;
    advance(SAMPLE_MS);
    assert(run_state == ESTOP && !motor_armed && pwm_left == 0 && pwm_right == 0);

    /* 3. E-stop immediately disarms during AVOID_RESCUE. */
    start_bypass_rescue();
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){
        .speed_hint = 0u,
        .obs_side = 0u,
        .line_offset = VISION_UART_OFFSET_INVALID,
        .flags = VISION_ESTOP,
        .seq = 2u,
    };
    ++camera.rx_frames;
    advance(SAMPLE_MS);
    assert(run_state == ESTOP && !motor_armed && pwm_left == 0 && pwm_right == 0);

    /* 4. Brief all-black (< LIFT_CONFIRM_MS) during rescue does not falsely trigger LIFTED. */
    start_bypass_rescue();
    all_black_line();
    for (unsigned i = 0; i < 20u; ++i) {
        suggest((uint8_t)(10 + i), VISION_MAP_DRIVE, 0);
    }
    assert(run_state == DRIVING && motor_armed);
    set_gray(0u, 0u);
    advance(200u);
    assert(run_state == DRIVING && motor_armed);

    /* 5. Sustained lift-off (all-black >= LIFT_CONFIRM_MS) during rescue stops and disarms. */
    all_black_line();
    for (unsigned i = 0; i < (LIFT_CONFIRM_MS / SAMPLE_MS) + 5u && run_state == DRIVING; ++i) {
        suggest((uint8_t)(40 + i), VISION_MAP_DRIVE, 0);
    }
    assert(run_state == LIFTED && !motor_armed && pwm_left == 0 && pwm_right == 0);
}

static void speed_frame(uint32_t word)
{
    camera.has_received = true;
    camera.last_rx_ms = simulated_ms;
    camera.latest = (VisionDecision){ .speed_hint=(uint8_t)(word>>24), .obs_side=(uint8_t)(word>>16),
        .line_offset=(int8_t)(word>>8), .flags=VISION_SPEED, .seq=(uint8_t)word };
    advance(SAMPLE_MS);
}

static void test_speed(void)
{
    const uint32_t adv = 170201802u;
    const uint32_t sprint = 170235155u;
    const uint32_t ultra = 342535069u;
    const uint32_t max_preset = 498057191u;
    assert(SPEED_STABLE == 170168457u && speed_valid(adv) && speed_valid(sprint));
    assert(speed_valid(ultra) && speed_valid(max_preset));
    assert(speed_valid(1u<<30) && !speed_valid((1u<<30)+1u));
    /* Invalid: base=400 (idx 7) with limit=340 (idx 0) violates base+30 <= limit. */
    const uint32_t bad_base = (SPEED_STABLE & ~7u) | 7u;
    assert(!speed_valid(0) && !speed_valid(bad_base));
    const int stable[] = {280,200,320,340,250,310,260,285,255,220};
    for (unsigned i=0;i<10;i++) assert(speed_pwm(SPEED_STABLE,i)==stable[i]);
    const int top[] = {400,260,420,480,290,430,300,365,315,260};
    for (unsigned i=0;i<10;i++) assert(speed_pwm(max_preset,i)==top[i]);
    start_tracking();
    speed_frame(adv); speed_frame(adv);
    assert(speed_word == SPEED_STABLE);
    stop(WAITING);
    all_black_line();
    speed_frame(adv); speed_frame(adv);
    assert(speed_word == SPEED_STABLE);
    center_line();
    speed_frame(bad_base); speed_frame(bad_base);
    speed_frame(adv); advance(1500); speed_frame(adv);
    advance(495);
    assert(speed_word == SPEED_STABLE);
    speed_frame(adv);
    assert(Control_Status().speed_word == adv && config.base_percent==30 && config.max_percent==36);

    /* Verify highest preset (狂飙) sharp-corner outer wheel = 420, inner = 0, and path-invariant curve ratio. */
    speed_frame(max_preset); speed_frame(max_preset);
    assert(Control_Status().speed_word == max_preset && config.base_percent==40 && config.max_percent==48);
    all_black_line();
    advance(START_ALL_BLACK_MS + SAMPLE_MS);
    assert(run_state == DRIVING && motor_armed && pwm_left == 400 && pwm_right == 400);
    center_line();
    advance(SAMPLE_MS);
    assert(left_start_bar && pwm_left == 400 && pwm_right == 400);
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B);
    advance(SAMPLE_MS);
    assert(corner.direction == CORNER_LEFT && pwm_left == 0 && pwm_right == 420);
    center_line();
    advance(CORNER_CENTER_SAMPLES * SAMPLE_MS);
    assert(corner.direction == CORNER_NONE);
    /* Steady curve on CH2 (error = -30 mm): compare turning curvature ratio across 狂飙 and 稳定. */
    set_gray(0u, (1u << 11));
    advance(200u);
    assert(pwm_right > pwm_left && pwm_right <= 480 && pwm_right > 340);
    const float ratio_max = (float)(pwm_right - pwm_left) / (float)(pwm_right + pwm_left);
    stop(WAITING);
    center_line();
    speed_frame(SPEED_STABLE); speed_frame(SPEED_STABLE);
    assert(speed_word==SPEED_STABLE && config.base_percent==28 && config.max_percent==34);
    start_tracking();
    set_gray(0u, (1u << 11));
    advance(200u);
    assert(pwm_right > pwm_left && pwm_right <= 340 && pwm_right > 292);
    const float ratio_stable = (float)(pwm_right - pwm_left) / (float)(pwm_right + pwm_left);
    const float ratio_diff = ratio_max > ratio_stable ? ratio_max - ratio_stable : ratio_stable - ratio_max;
    assert(ratio_diff < 0.03f);
    stop(WAITING);
}

int main(void)
{
    test_speed();
    test_estop_and_lift_stop();
    test_cross_contact();
    test_rescue_motor_protection_intact();
    test_realign();
    test_map_wait_and_limits();
    test_stable_profile();
    test_repeated_loss();
    test_check_cancel_preserves_nonzero_probe_pwm();
    test_finish_two_bypasses();
    test_preset_side();
    test_visual_side();
    test_navigation_commands();
    test_camera_recovery();
    puts("PASS MAP drive/turn/retry, retired frames rejected, visual side and sonar fallback");
    test_track_and_corner();
    test_disappearing_obstacle();
    test_sonar_fault_preempts_line_motion();
    test_bypass_rejoins_tracking();
    test_bypass_rescue();
    test_avoidance_stall_protection();
    test_finish_line_with_avoidance_guard();
    test_finish_sweep();
    puts("R08-FT 200 Hz integrated tracking, clearance, sonar fault, stall and lane rejoin passed");
    return 0;
}
