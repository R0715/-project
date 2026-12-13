#include <assert.h>
#include <math.h>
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
    assert(left >= 0 && left <= MOTOR_PWM_LIMIT);
    assert(right >= 0 && right <= MOTOR_PWM_LIMIT);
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
    assert(avoidance.phase == AVOID_TURN_OUT);
    assert(avoidance.side == (avoidance.obstacle_count == 3u ? 1 : -1));
    assert(avoidance.side < 0 ? (!pwm_left && pwm_right > 0) : (pwm_left > 0 && !pwm_right));
}

static void test_disappearing_obstacle(void)
{
    start_tracking();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 220u);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_FOLLOW && !avoidance.obstacle_count);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000u);
    next_reading(PA6_SONAR_FRONT);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_FOLLOW && !avoidance.obstacle_count);
    assert(pwm_left == 280 && pwm_right == 280);
}

static void test_sonar_fault_preempts_line_motion(void)
{
    start_tracking();
    set_gray(0u, 0u);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE && pwm_left == 180 && pwm_right == 180);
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

static void complete_bypass(void)
{
    detect_front_obstacle();
    simulate_motion = true;
    advance(180u);
    assert(avoidance.phase == AVOID_TURN_OUT);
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
    assert(corner.direction == CORNER_NONE && pwm_left == 220 && pwm_right == 220);
    advance(SAMPLE_MS);
    assert(run_state == DRIVING && avoidance.post_bypass && pwm_left == 220 && pwm_right == 220);
    for (unsigned steps = 0; steps < 400u && avoidance.post_bypass; ++steps) {
        advance(SAMPLE_MS);
    }
    assert(run_state == DRIVING && !avoidance.post_bypass);
    assert(rejoin.active && pwm_left == 220 && pwm_right == 220);
}

static void test_avoidance_stall_protection(void)
{
    start_tracking();
    detect_front_obstacle();
    simulate_motion = false;
    advance(180u);
    assert(avoidance.phase == AVOID_TURN_OUT);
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
    assert(vision.mode == VIS_STEER && pwm_left == 110 && pwm_right == 180);
}

static void test_camera_recovery(void)
{
    start_camera_probe();
    publish(1, 50, VISION_FLAG_LINE_VALID);
    assert(pwm_left == 180 && pwm_right == 110);
    publish(2, 127, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 180 && pwm_right == 180);
    publish(3, 0, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE);
    publish(4, 0, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_STEER && pwm_left == 180 && pwm_right == 180);
    /* False VISION_FLAG_FINISH_LINE must NEVER freeze the car in VIS_HOLD! */
    publish(5, -50, VISION_FLAG_LINE_VALID | VISION_FLAG_FINISH_LINE);
    assert(vision.mode == VIS_STEER && pwm_left == 110 && pwm_right == 180);
    center_line();
    advance(SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE);
    advance(SAMPLE_MS);
    assert(recovery_phase == RECOVERY_IDLE && pwm_left == 280 && pwm_right == 280);

    start_camera_probe();
    advance(250);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 180 && pwm_right == 180);
    start_camera_probe();
    for (unsigned i = 0; i < 55; ++i) publish(0, -50, VISION_FLAG_LINE_VALID);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 180 && pwm_right == 180);

    /* Sharp left corner probe + false fin=1 keeps turning into the corner rather than freezing (0,0). */
    start_tracking();
    set_gray(CH5_A, (1u << 10) | (1u << 11) | (1u << 8) | CH4_B);
    advance(SAMPLE_MS);
    assert(corner.direction == CORNER_LEFT && pwm_left == 0 && pwm_right == 280);
    set_gray(0, 0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(recovery_phase == RECOVERY_PROBE && pwm_left == 0 && pwm_right == 180);
    publish(10, 0, VISION_FLAG_FINISH_LINE);
    assert(vision.mode == VIS_PASSIVE && pwm_left == 0 && pwm_right == 180);

    start_camera_probe();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 130);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_TURN_OUT && !pwm_left && pwm_right > 0);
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
    advance(FINISH_ARM_AFTER_MS);
    for (unsigned n = 0; n <= 4; ++n) {
        assert(avoidance.obstacle_count == n);
        assert(run_state == DRIVING && normal_track_ms >= FINISH_TRACK_HISTORY_MS);
        all_black_line();
        advance(SAMPLE_MS);
        if (n == 4u) {
            assert(run_state == FINISHED && !motor_armed && !pwm_left && !pwm_right);
            break;
        }
        advance(200u); /* A broad marking before obstacle four is not the finish. */
        assert(run_state == DRIVING && pwm_left > 0 && pwm_right > 0);
        center_line();
        advance(100u);
        complete_bypass();
        assert(avoidance.obstacle_count == n + 1u);
        assert(simulated_ms - last_avoid_end_ms < FINISH_POST_AVOID_MS);
        all_black_line();
        advance(SAMPLE_MS);
        assert(run_state == DRIVING);
        center_line();
        advance(FINISH_POST_AVOID_MS);
    }
    start_tracking();
    assert(avoidance.obstacle_count == 0u);
}

static void gray_mask(uint8_t mask)
{
    set_gray((mask & 0x30u) | ((mask & 0x40u) << 6) | ((mask & 0x80u) << 8),
             ((mask & 3u) << 10) | ((mask & 4u) << 6) | ((mask & 8u) >> 2));
}

/* T-shaped finish. The centre of the sensor row starts just short of
 * first contact, displaced laterally by shift mm. Angle is row vs bar. */
static FinishMark run_finish(int angle, int shift, int speed, int bias, bool lag)
{
    start_tracking();
    avoidance.obstacle_count = 4;
    advance(FINISH_ARM_AFTER_MS);
    double th = angle * (3.141592653589793 / 180.0);
    double x = shift - 71 * sin(th), y = -11 - 42 * fabs(sin(th)) - 71 * cos(th);
    double left = 0, right = 0, pl = pwm_left, pr = pwm_right;
    for (int ms = 0; ms <= 800; ms += SAMPLE_MS) {
        uint8_t mask = 0;
        for (int i = 0; i < 8; ++i) {
            const double off = i * 12 - 42;
            const double sx = x + 71 * sin(th) + off * cos(th);
            const double sy = y + 71 * cos(th) - off * sin(th);
            if ((fabs(sx) <= 10 && sy <= 0) || (fabs(sy) <= 10 && fabs(sx) <= 250))
                mask |= (uint8_t)(1u << i);
        }
        gray_mask(mask);
        advance(SAMPLE_MS);
        if (run_state == FINISHED) {
            const FinishMark mark = Control_Status().finish_mark;
            assert(mark != FINISH_NONE && !motor_armed && !pwm_left && !pwm_right);
            assert(stopped_black_mask == mask && avoidance.obstacle_count == 4);
            gray_mask(0);
            advance(50);
            assert(run_state == FINISHED && !motor_armed && !pwm_left && !pwm_right);
            return mark;
        }
        if (run_state != DRIVING || y + 71 * cos(th) > 75) break;
        if (lag) {
            pl += (pwm_left - pl) * 5.0 / (5 + (pwm_left ? 40 : 15));
            pr += (pwm_right - pr) * 5.0 / (5 + (pwm_right ? 40 : 15));
        } else {
            pl = pwm_left;
            pr = pwm_right;
        }
        const double dl = 0.005 * speed * pl / 280 * (1.0 + bias / 100.0);
        const double dr = 0.005 * speed * pr / 280;
        const double ds = (dl + dr) * 0.5, dt = (dl - dr) / 147;
        x += ds * sin(th + dt * 0.5);
        y += ds * cos(th + dt * 0.5);
        th += dt;
        left += dl;
        right += dr;
        count_left = (int32_t)lround(left * 869 / 151);
        count_right = (int32_t)lround(right * 876 / 151);
    }
    fprintf(stderr, "finish missed angle=%d shift=%d speed=%d bias=%d lag=%d\n",
            angle, shift, speed, bias, lag);
    assert(0);
    return FINISH_NONE;
}

static void test_finish_angles(void)
{
    unsigned results[FINISH_RIGHT_FIRST + 1] = {0};
    for (int angle = -50; angle <= 50; angle += 5)
        for (int shift = -18; shift <= 18; shift += 6)
            for (int speed = 180; speed <= 480; speed += 100)
                for (int bias = -10; bias <= 10; bias += 10) {
                    ++results[run_finish(angle, shift, speed, bias, false)];
                    ++results[run_finish(angle, shift, speed, bias, true)];
                }
    assert(!results[FINISH_NONE] && results[FINISH_FULL] && results[FINISH_WIDE]);
    assert(results[FINISH_LEFT_FIRST] && results[FINISH_RIGHT_FIRST]);
    printf("PASS 3528 finishes full=%u wide=%u left-first=%u right-first=%u\n",
           results[FINISH_FULL], results[FINISH_WIDE],
           results[FINISH_LEFT_FIRST], results[FINISH_RIGHT_FIRST]);
}

static void test_finish_filter(void)
{
    /* Early marks and signals seen inside the post-bypass guard are discarded. */
    for (unsigned n = 0; n <= 4; ++n) {
        start_tracking();
        advance(FINISH_ARM_AFTER_MS);
        avoidance.obstacle_count = (uint16_t)n;
        if (n == 4) last_avoid_end_ms = simulated_ms;
        simulate_motion = true;
        const uint8_t early[] = {0x7e, 0x0f, 0x1e, 0x3c, 0x78, 0xf0};
        for (unsigned i = 0; i < sizeof early; ++i) {
            gray_mask(early[i]);
            advance(20);
            assert(run_state == DRIVING && !finish_detector.previous);
        }
    }

    /* One or two wide readings, ordinary bends, text and a narrow line
     * moving from left to right must not stop an eligible car. */
    start_tracking();
    avoidance.obstacle_count = 4;
    advance(FINISH_ARM_AFTER_MS);
    simulate_motion = true;
    gray_mask(0x7e);
    advance(2 * SAMPLE_MS);
    center_line();
    advance(100);
    const uint8_t noise[] = {0x1f, 0x18, 0xf8, 0x18, 0x3f, 0x18, 0xfc, 0x18,
                             0x55, 0xaa, 0x99, 0x18, 0x03, 0x06, 0x0c, 0x18,
                             0x30, 0x60, 0xc0, 0x18};
    for (unsigned i = 0; i < sizeof noise; ++i) {
        gray_mask(noise[i]);
        advance(100);
        assert(run_state == DRIVING && finish_mark == FINISH_NONE);
    }
    gray_mask(0x7e);
    advance(3 * SAMPLE_MS);
    assert(run_state == FINISHED && finish_mark == FINISH_WIDE);

    /* Replay the same sequence with missing, implausible or interrupted
     * travel. Include a wrap of the monotonic millisecond clock. */
    const uint8_t frames[] = {0x0f, 0x0f, 0x0f, 0x1e, 0x1c, 0x38, 0x70, 0x70};
    for (int trial = 0; trial <= 6; ++trial) {
        FinishDetector d = {0};
        uint32_t now = UINT32_MAX - 15;
        FinishMark mark = FINISH_NONE;
        for (unsigned i = 0; i < sizeof frames; ++i) {
            int32_t mm = (int32_t)i * 2;
            uint8_t mask = frames[i];
            now += SAMPLE_MS;
            if (trial == 1) mm = 0;
            if (trial == 2 && i == 4) now += 20;
            if (trial == 3 && i == 4) mask = 0;
            if (trial == 4 && i == 4) mask = 0x55;
            if (trial == 5 && i >= 4) mm += 90;
            if (trial == 6 && i == 4) mm = -1;
            mark = finish_line_step(&d, mask, now, mm, mm);
            if (i + 1 < sizeof frames) assert(mark == FINISH_NONE);
        }
        assert(mark == (trial == 0 ? FINISH_LEFT_FIRST : FINISH_NONE));
    }
}

static void test_post_bypass_turns(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        start_tracking();
        complete_bypass();
        gray_mask(dir < 0 ? 0x03 : 0xc0);
        advance(2 * SAMPLE_MS);
        assert(corner.direction == CORNER_NONE);
        advance(SAMPLE_MS);
        assert(dir < 0 ? corner.direction == CORNER_LEFT : corner.direction == CORNER_RIGHT);
        gray_mask(0);
        advance(100);
        assert(rejoin.searching && recovery_phase == RECOVERY_IDLE);
        assert(pwm_left == (dir < 0 ? 0 : 280) && pwm_right == (dir < 0 ? 280 : 0));
        gray_mask(0x3c);
        advance(3 * SAMPLE_MS);
        gray_mask(0x42);
        advance(3 * SAMPLE_MS);
        center_line();
        advance(SAMPLE_MS);
        assert(rejoin.searching);
        advance(SAMPLE_MS);
        assert(!rejoin.searching && pwm_left == 220 && pwm_right == 220);
        assert(avoidance.obstacle_count == 1 && run_state == DRIVING);
        advance(2500);
        assert(!rejoin.active && pwm_left == 280 && pwm_right == 280);
    }

    start_tracking();
    complete_bypass();
    set_range(PA6_SONAR_FRONT, PA6_SONAR_FAULT, 0);
    next_reading(PA6_SONAR_FRONT);
    assert(!pwm_left && !pwm_right);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000);
    next_reading(PA6_SONAR_FRONT);
    assert(rejoin.active && pwm_left == 220 && pwm_right == 220);
    gray_mask(0x01); /* A single possibly spurious edge cannot start a blind pivot. */
    advance(SAMPLE_MS);
    gray_mask(0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(rejoin.searching && !pwm_left && !pwm_right);
    set_range(PA6_SONAR_FRONT, PA6_SONAR_ECHO, 140);
    next_reading(PA6_SONAR_FRONT);
    assert(avoidance.phase == AVOID_TURN_OUT && avoidance.obstacle_count == 2);

    start_tracking();
    complete_bypass();
    simulate_motion = false;
    advance(REJOIN_CAUTION_MAX_MS);
    assert(!rejoin.active && pwm_left == 280 && pwm_right == 280);

    start_tracking();
    complete_bypass();
    gray_mask(0x07);
    advance(SAMPLE_MS);
    center_line();
    advance(REJOIN_TURN_MEMORY_MS + 50);
    gray_mask(0);
    advance(LINE_LOSS_CONFIRM_MS + SAMPLE_MS);
    assert(rejoin.searching && !pwm_left && !pwm_right);
    advance(REJOIN_LOSS_MAX_MS);
    assert(run_state == LINE_LOST && !motor_armed);

    start_tracking();
    complete_bypass();
    gray_mask(0x07);
    advance(SAMPLE_MS);
    gray_mask(0);
    for (int i = 0; i < 220 && run_state == DRIVING; ++i) {
        count_right += 9; /* Fast enough to reach the angle bound first. */
        advance(SAMPLE_MS);
    }
    assert(run_state == LINE_LOST && !motor_armed && !pwm_left && !pwm_right);
}

/* Approximate the two bends in the Dunhuang-Hami photo. X points up the
 * photo and Y to the left. Scale is estimated from the apparent line width.
 * Only the host simulation uses these coordinates. */
static double distance_to_track(double x, double y)
{
    static const int point[][2] = {
        {1560,1028}, {1520,1013}, {1485,1002}, {1435,990}, {1375,975},
        {1315,957}, {1274,940}, {1232,916}, {1200,891}, {1173,863},
        {1154,830}, {1140,795}, {1132,762}, {1128,723}, {1128,672},
        {1129,615}, {1128,567}, {1124,532}, {1114,497}, {1095,469},
        {1066,448}, {1031,434}, {987,425}, {940,422}, {893,426},
        {851,436}, {799,458}, {756,485}, {710,516}, {665,544},
        {617,563}, {575,569}, {527,567}, {482,559}, {436,549}
    };
    double best = 1e6;
    for (unsigned i = 1; i < sizeof point / sizeof point[0]; ++i) {
        const int *a = point[i - 1], *b = point[i];
        const double ax = (1028 - a[1]) / 1.27, ay = (1560 - a[0]) / 1.44;
        if (fabs(x - ax) > 100 || fabs(y - ay) > 100) continue;
        const double dx = (a[1] - b[1]) / 1.27, dy = (a[0] - b[0]) / 1.44;
        double t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy);
        if (t < 0) t = 0;
        if (t > 1) t = 1;
        const double ex = x - ax - dx * t, ey = y - ay - dy * t;
        if (ex * ex + ey * ey < best) best = ex * ex + ey * ey;
    }
    return sqrt(best);
}

static void run_turns(int start, int angle, int bias, int width, bool lag, bool armed)
{
    start_tracking();
    if (armed) {
        avoidance.obstacle_count = 4;
        advance(FINISH_ARM_AFTER_MS);
    } else {
        detect_front_obstacle();
        set_range(PA6_SONAR_FRONT, PA6_SONAR_CLEAR, 4000);
    }
    const double degree = 3.141592653589793 / 180.0;
    double th = angle * degree, x = -start * sin(th), y = -start * cos(th);
    double left = 0, right = 0, motor_l = 0, motor_r = 0;
    if (armed) {
        x = start;
        y = 0;
        motor_l = motor_r = 280;
    }
    for (int ms = SAMPLE_MS; ms <= 13000; ms += SAMPLE_MS) {
        /* Test ideal motion and a first-order response with illustrative
         * time constants of 40 ms driving and 15 ms braking. */
        if (lag) {
            motor_l += (pwm_left - motor_l) * 5.0 / (5 + (pwm_left ? 40 : 15));
            motor_r += (pwm_right - motor_r) * 5.0 / (5 + (pwm_right ? 40 : 15));
        } else {
            motor_l = pwm_left;
            motor_r = pwm_right;
        }
        const double dl = 0.0055 * (1.0 + bias / 100.0) * motor_l;
        const double dr = 0.0055 * motor_r;
        const double ds = (dl + dr) * 0.5, dt = (dl - dr) / 147.0;
        x += ds * sin(th + dt / 2);
        y += ds * cos(th + dt / 2);
        th += dt;
        left += dl;
        right += dr;
        count_left = (int32_t)lround(left * 869 / 151);
        count_right = (int32_t)lround(right * 876 / 151);
        uint8_t mask = 0;
        for (int i = 0; i < 8; ++i) {
            const double off = i * 12 - 42;
            const double sx = x + 71 * sin(th) + off * cos(th);
            const double sy = y + 71 * cos(th) - off * sin(th);
            if (distance_to_track(sx, sy) <= 0.5 * width) mask |= (uint8_t)(1u << i);
        }
        gray_mask(mask);
        advance(SAMPLE_MS);
        assert(line.black_mask == mask && avoidance.obstacle_count == (armed ? 4 : 1));
        if (run_state != DRIVING || fabs(th) > 3.5 || y > 680) break;
        /* Keep driving after VERIFY until past the left turn, aligned
         * with the exit and reading the stripe again. */
        if (avoidance.phase == AVOID_FOLLOW) {
            const double distance = distance_to_track(x, y);
            if (armed && y >= 575) return;
            if (distance > 95) break;
            if (y >= 575 && distance < 35 && fabs(th / degree + 30) < 25 && mask) return;
        }
    }
    fprintf(stderr, "turn failed start=%d angle=%d bias=%d width=%d lag=%d phase=%d\n",
            start, angle, bias, width, lag, avoidance.phase);
    assert(0);
}

static void test_track_after_first_obstacle(void)
{
    for (int width = 18; width <= 24; ++width)
        for (int start = 180; start <= 420; start += 20)
            for (int angle = 10; angle <= 50; angle += 5)
                for (int bias = -20; bias <= 20; bias += 10) {
                    run_turns(start, angle, bias, width, false, false);
                    run_turns(start, angle, bias, width, true, false);
                }
    puts("PASS 4095 ideal + 4095 lagged first-obstacle rejoin and right/left turn simulations");
}

static void test_bends_after_four(void)
{
    for (int angle = 16; angle <= 26; angle += 2)
        for (int bias = -20; bias <= 20; bias += 10)
            for (int width = 18; width <= 24; width += 2)
                for (int shift = -6; shift <= 6; shift += 3)
                    run_turns(shift, angle, bias, width, true, true);
    puts("PASS 600 consecutive bends with finish detection armed");
}

int main(void)
{
    test_camera_recovery();
    puts("PASS camera directions, invalid/timeout/replay, gray handover, sonar priority and timeout");
    test_track_and_corner();
    test_disappearing_obstacle();
    test_sonar_fault_preempts_line_motion();
    test_avoidance_stall_protection();
    test_finish_line_with_avoidance_guard();
    test_finish_filter();
    test_finish_angles();
    test_post_bypass_turns();
    test_bends_after_four();
    test_track_after_first_obstacle();
    puts("R08-FT 200 Hz integrated tracking, clearance, sonar fault, stall and lane rejoin passed");
    return 0;
}
