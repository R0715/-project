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

#ifndef LINE_SAMPLE_MS
#define LINE_SAMPLE_MS 10
#endif

#if LINE_SAMPLE_MS == 5
#define SAMPLE_BANNER " | 200 Hz"
#elif LINE_SAMPLE_MS == 10
#define SAMPLE_BANNER ""
#else
#error "LINE_SAMPLE_MS must be 5 or 10"
#endif

#ifndef LINE_LOSS_CONFIRM_MS
#define LINE_LOSS_CONFIRM_MS 0
#endif

#if LINE_LOSS_CONFIRM_MS == 15
#define LOSS_BANNER " | LOSS CONFIRM 15 ms"
#elif LINE_LOSS_CONFIRM_MS == 0
#define LOSS_BANNER ""
#else
#error "LINE_LOSS_CONFIRM_MS must be 0 or 15"
#endif

#ifndef LINE_LOSS_PROBE_MS
#define LINE_LOSS_PROBE_MS 0
#endif

#if LINE_LOSS_PROBE_MS == 100
#define PROBE_BANNER " | PROBE 100 ms"
#elif LINE_LOSS_PROBE_MS == 3000
#define PROBE_BANNER " | PROBE 3 s"
#elif LINE_LOSS_PROBE_MS == 0
#define PROBE_BANNER ""
#else
#error "LINE_LOSS_PROBE_MS must be 0, 100 or 3000"
#endif

#ifndef LINE_LOSS_WAIT_MS
#define LINE_LOSS_WAIT_MS 0
#endif

#if LINE_LOSS_WAIT_MS == 3000 && LINE_LOSS_PROBE_MS != 0
#define WAIT_BANNER " | WAIT 3 s"
#elif LINE_LOSS_WAIT_MS == 0
#define WAIT_BANNER ""
#else
#error "A 3000 ms wait requires a probe interval"
#endif

enum {
    TRACK_BASE_PERCENT = 28,
    TRACK_MAX_PERCENT = 34,
    CURVE_MIN_BASE_PERCENT = 20,
    CORNER_OUTER_PERCENT = 28,
    PROBE_PWM_PERCENT = 18,
    REACQUIRE_SAMPLES = 2,
    SAMPLE_MS = LINE_SAMPLE_MS,
    /* Keep 20 ms between the first and last confirming sample. */
    CORNER_EDGE_SAMPLES = 1 + 20 / SAMPLE_MS,
    CORNER_CENTER_SAMPLES = 1 + 20 / SAMPLE_MS,
    CORNER_TIMEOUT_MS = 1500,
    SENSOR_STARTUP_MS = 5000,
    CENTERED_START_MS = 300,
    CONTROL_DEADLINE_MS = 60,
    ENCODER_WINDOW_MS = 20,
    ENCODER_MAX_COUNTS_PER_MS = 8,
    REPORT_MS = 500
};

static const float center_tolerance_mm = 12.0f;
static const float corner_edge_mm = 36.0f;

_Static_assert(MOTOR_PWM_LIMIT == TRACK_MAX_PERCENT * 10, "PWM limit mismatch");
_Static_assert(CORNER_OUTER_PERCENT <= TRACK_MAX_PERCENT, "Corner PWM exceeds limit");
_Static_assert(PROBE_PWM_PERCENT <= TRACK_MAX_PERCENT, "Probe PWM exceeds limit");

typedef enum {
    WAITING, DRIVING, LINE_LOST, LINE_AMBIGUOUS, MOTOR_ERROR, ENCODER_RATE, CONTROL_TIMEOUT,
    CORNER_TIMEOUT
} RunState;

typedef enum { CORNER_NONE, CORNER_LEFT, CORNER_RIGHT } CornerDirection;
typedef enum { RECOVERY_IDLE, RECOVERY_PROBE, RECOVERY_WAIT } RecoveryPhase;

typedef struct {
    CornerDirection direction;
    CornerDirection edge_direction;
    uint32_t started_ms;
    uint8_t edge_samples;
    uint8_t center_samples;
} CornerState;

static volatile RunState run_state;
static volatile uint32_t last_control_ms;
static uint32_t centered_since_ms;
static bool white_pending;
static uint32_t white_since_ms;
static RecoveryPhase recovery_phase;
static uint32_t wait_since_ms;
static uint8_t reacquire_samples;
static uint8_t last_left_percent, last_right_percent;
static volatile uint8_t last_black_mask, stopped_black_mask;
static uint32_t last_encoder_ms;
static int32_t previous_left, previous_right;
static LineFollowConfig config;
static LineFollowState line_state;
static LineFollowResult line;
static CornerState corner;

static void stop(RunState fault)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (run_state == DRIVING) {
        if (LINE_LOSS_PROBE_MS != 0) {
            stopped_black_mask = last_black_mask;
        }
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
    config.curve_min_base_percent = CURVE_MIN_BASE_PERCENT;
    config.kp = 0.25f;
    config.search_timeout_ms = 0;
    line_follow_reset(&line_state);
    corner = (CornerState){0};
    white_pending = false;
    recovery_phase = RECOVERY_IDLE;
    reacquire_samples = 0;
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

static bool line_is_centered(void)
{
    return line.status == LINE_FOLLOW_TRACKING && (line.black_mask & 0x18u) != 0u &&
           line.error_mm >= -center_tolerance_mm && line.error_mm <= center_tolerance_mm;
}

static void start_if_centered(uint32_t now)
{
    if (now < SENSOR_STARTUP_MS || !line_is_centered()) {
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

static CornerDirection wide_corner_hint(uint8_t black_mask)
{
    /* Three to five adjacent black readings starting at an outermost sensor. */
    switch (black_mask) {
    case 0x07u: case 0x0fu: case 0x1fu:
        return CH1_IS_LEFT ? CORNER_LEFT : CORNER_RIGHT;
    case 0xe0u: case 0xf0u: case 0xf8u:
        return CH1_IS_LEFT ? CORNER_RIGHT : CORNER_LEFT;
    default:
        return CORNER_NONE;
    }
}

static CornerDirection persistent_edge_hint(void)
{
    CornerDirection edge = CORNER_NONE;
    if (line.error_mm <= -corner_edge_mm) {
        edge = CORNER_LEFT;
    } else if (line.error_mm >= corner_edge_mm) {
        edge = CORNER_RIGHT;
    }
    if (edge != corner.edge_direction) {
        corner.edge_direction = edge;
        corner.edge_samples = 0;
    }
    if (edge == CORNER_NONE) {
        return CORNER_NONE;
    }
    ++corner.edge_samples;
    return corner.edge_samples >= CORNER_EDGE_SAMPLES ? edge : CORNER_NONE;
}

static bool corner_timed_out(uint32_t now)
{
    return corner.direction != CORNER_NONE && now - corner.started_ms >= CORNER_TIMEOUT_MS;
}

static void update_corner(uint32_t now, CornerDirection hint)
{
    if (corner.direction == CORNER_NONE) {
        if (hint == CORNER_NONE) {
            hint = persistent_edge_hint();
        }
        if (hint != CORNER_NONE) {
            corner = (CornerState){ .direction = hint, .started_ms = now };
        }
        return;
    }

    if (corner_timed_out(now)) {
        stop(CORNER_TIMEOUT);
        return;
    }

    if (line_is_centered()) {
        if (++corner.center_samples >= CORNER_CENTER_SAMPLES) {
            corner = (CornerState){0};
        }
    } else {
        corner.center_samples = 0;
        /* If we passed the center between samples, let normal steering correct it. */
        if (line.status == LINE_FOLLOW_TRACKING &&
            ((corner.direction == CORNER_LEFT && line.error_mm > center_tolerance_mm) ||
             (corner.direction == CORNER_RIGHT && line.error_mm < -center_tolerance_mm))) {
            corner = (CornerState){0};
        }
    }
}

static void set_drive_pwm(uint8_t left, uint8_t right)
{
    /* A SysTick fault must win even if it arrives just before the PWM update. */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (run_state == DRIVING) {
        Motor_SetPWM((int16_t)(left * 10), (int16_t)(right * 10));
        last_left_percent = left;
        last_right_percent = right;
    }
    __set_PRIMASK(mask);
}

static void begin_probe(void)
{
    uint8_t left = last_left_percent;
    uint8_t right = last_right_percent;
    const uint8_t peak = left > right ? left : right;
    if (peak > PROBE_PWM_PERCENT) {
        /* Reduce both requests together to keep turning toward the line. */
        left = (uint8_t)((unsigned)left * PROBE_PWM_PERCENT / peak);
        right = (uint8_t)((unsigned)right * PROBE_PWM_PERCENT / peak);
    }
    if (LINE_LOSS_WAIT_MS != 0) {
        /* The timed recovery takes over from the active corner. */
        corner = (CornerState){0};
    }
    recovery_phase = RECOVERY_PROBE;
    set_drive_pwm(left, right);
}

static bool line_ready_to_track(uint32_t now, bool valid_line)
{
    if (valid_line && recovery_phase == RECOVERY_IDLE) {
        white_pending = false;
        return true;
    }
    if (!white_pending) {
        white_pending = true;
        white_since_ms = now;
        /* This sample breaks both consecutive corner confirmations. */
        corner.edge_samples = 0;
        corner.center_samples = 0;
    }
    const uint32_t elapsed = now - white_since_ms;
    const uint32_t confirm_ms = LINE_LOSS_CONFIRM_MS;
    const uint32_t probe_ms = LINE_LOSS_PROBE_MS;
    const uint32_t wait_ms = LINE_LOSS_WAIT_MS;
    if ((wait_ms == 0u && elapsed >= confirm_ms + probe_ms) ||
        (recovery_phase == RECOVERY_WAIT && now - wait_since_ms >= wait_ms)) {
        stop(LINE_LOST);
        return false;
    }
    if (corner_timed_out(now)) {
        stop(CORNER_TIMEOUT);
        return false;
    }

    if (!valid_line) {
        reacquire_samples = 0;
    } else if (++reacquire_samples >= REACQUIRE_SAMPLES) {
        recovery_phase = RECOVERY_IDLE;
        white_pending = false;
        return true;
    }

    check_encoders(now);
    if (run_state != DRIVING) {
        return false;
    }
    if (probe_ms != 0u && recovery_phase == RECOVERY_IDLE && elapsed >= confirm_ms) {
        begin_probe();
    } else if (wait_ms != 0u && recovery_phase == RECOVERY_PROBE && elapsed >= confirm_ms + probe_ms) {
        recovery_phase = RECOVERY_WAIT;
        wait_since_ms = now;
        set_drive_pwm(0, 0);
    }
    return false;
}

static void control_step(uint32_t now)
{
    if (now - last_control_ms < SAMPLE_MS) {
        return;
    }
    last_control_ms = now;
    const uint8_t raw = line_follow_pack_r03((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
    line = line_follow_step(&line_state, &config, raw, now);
    if (LINE_LOSS_PROBE_MS != 0) {
        last_black_mask = line.black_mask;
    }
    if (run_state == WAITING) {
        start_if_centered(now);
    }
    if (run_state != DRIVING) {
        return;
    }
    const CornerDirection hint = wide_corner_hint(line.black_mask);
    const bool ambiguous = line.status == LINE_FOLLOW_AMBIGUOUS &&
        (hint == CORNER_NONE || (corner.direction != CORNER_NONE && corner.direction != hint));
    if (ambiguous && recovery_phase != RECOVERY_WAIT) {
        stop(LINE_AMBIGUOUS);
        return;
    }
    if (!line_ready_to_track(now, line.black_mask != 0u && !ambiguous)) {
        return;
    }
    update_corner(now, hint);
    if (run_state != DRIVING) {
        return;
    }

    uint8_t left = line.left_percent, right = line.right_percent;
    if (corner.direction == CORNER_LEFT) {
        left = 0;
        right = CORNER_OUTER_PERCENT;
    } else if (corner.direction == CORNER_RIGHT) {
        left = CORNER_OUTER_PERCENT;
        right = 0;
    }

    check_encoders(now);
    set_drive_pwm(left, right);
}

static void report_status(RunState state)
{
    switch (state) {
    case WAITING: DebugUart_Write("WAIT CENTERED LINE\r\n"); break;
    case DRIVING:
        if (recovery_phase == RECOVERY_PROBE) {
            DebugUart_Write("PROBE\r\n");
        } else if (recovery_phase == RECOVERY_WAIT) {
            DebugUart_Write("WAIT_LINE\r\n");
        } else if (corner.direction == CORNER_LEFT) {
            DebugUart_Write("TURN_LEFT\r\n");
        } else if (corner.direction == CORNER_RIGHT) {
            DebugUart_Write("TURN_RIGHT\r\n");
        } else {
            DebugUart_Write("TRACK\r\n");
        }
        break;
    case LINE_LOST: DebugUart_Write("STOP LINE_LOST\r\n"); break;
    case LINE_AMBIGUOUS: DebugUart_Write("STOP LINE_AMBIGUOUS\r\n"); break;
    case MOTOR_ERROR: DebugUart_Write("STOP MOTOR_INIT\r\n"); break;
    case ENCODER_RATE: DebugUart_Write("STOP ENCODER_RATE\r\n"); break;
    case CONTROL_TIMEOUT: DebugUart_Write("STOP CONTROL_TIMEOUT\r\n"); break;
    case CORNER_TIMEOUT: DebugUart_Write("STOP CORNER_TIMEOUT\r\n"); break;
    }
    if (LINE_LOSS_PROBE_MS != 0 && state != WAITING && state != DRIVING && state != MOTOR_ERROR) {
        const uint8_t mask = stopped_black_mask;
        char channels[] = "00000000";
        for (unsigned ch = 0; ch < 8u; ++ch) {
            if ((mask & (1u << ch)) != 0u) {
                channels[ch] = '1';
            }
        }
        DebugUart_Write("STOP GRAY CH1-8=");
        DebugUart_Write(channels);
        DebugUart_Write("\r\n");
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

    DebugUart_Write(CH1_IS_LEFT
        ? "PA6 CORNER LINE | CH1 LEFT" SAMPLE_BANNER LOSS_BANNER PROBE_BANNER WAIT_BANNER "\r\n"
        : "PA6 CORNER LINE | CH1 RIGHT" SAMPLE_BANNER LOSS_BANNER PROBE_BANNER WAIT_BANNER "\r\n");
    uint32_t last_report_ms = 0;
    RunState last_reported_state = WAITING;
    CornerDirection last_reported_corner = CORNER_NONE;
    RecoveryPhase last_reported_recovery = RECOVERY_IDLE;
    for (;;) {
        const uint32_t now = SysTick_Millis();
        control_step(now);
        const RunState state = run_state;
        if (state != last_reported_state || corner.direction != last_reported_corner ||
            recovery_phase != last_reported_recovery ||
            now - last_report_ms >= REPORT_MS) {
            last_report_ms = now;
            last_reported_state = state;
            last_reported_corner = corner.direction;
            last_reported_recovery = recovery_phase;
            report_status(state);
        }
        DebugUart_Poll();
    }
}
