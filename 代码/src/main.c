#include "debug_uart.h"
#include "line_follow.h"
#include "motor_stm32.h"
#include "stm32f1xx.h"
#include "sys_tick.h"
#include "vision_uart.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
#include "obstacle_avoidance.h"

enum {
    WHEEL_CIRCUMFERENCE_MM = 151,
    MOTION_CHECK_MS = 1200,
    MOTION_MIN_MM = 4
};

static const uint16_t encoder_counts_left = PA6_ENCODER_LEFT_COUNTS;
static const uint16_t encoder_counts_right = PA6_ENCODER_RIGHT_COUNTS;
static ObstacleAvoidance avoidance;
static bool avoidance_had_control;
static int32_t start_left_counts, start_right_counts;
static struct {
    uint32_t since_ms;
    int32_t left_mm, right_mm;
    int8_t left_direction, right_direction;
} avoidance_motion;
#endif

#if MOTOR_PINOUT != MOTOR_PINOUT_WHEELTEC && MOTOR_PINOUT != MOTOR_PINOUT_R08_FT
#error "This firmware requires the PA6 or R08-FT motor pinout"
#endif

#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
#define PINOUT_TAG "R08-FT"
#else
#define PINOUT_TAG "PA6"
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

#if LINE_LOSS_CONFIRM_MS == 80
#define LOSS_BANNER " | LOSS CONFIRM 80 ms"
#elif LINE_LOSS_CONFIRM_MS == 40
#define LOSS_BANNER " | LOSS CONFIRM 40 ms"
#elif LINE_LOSS_CONFIRM_MS == 15
#define LOSS_BANNER " | LOSS CONFIRM 15 ms"
#elif LINE_LOSS_CONFIRM_MS == 0
#define LOSS_BANNER ""
#else
#error "LINE_LOSS_CONFIRM_MS must be 0, 15, 40 or 80"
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
    VISION_RESCUE_BASE_PERCENT = 17,
    VISION_RESCUE_DIFF_PERCENT = 17,
    VISION_RESCUE_MAX_PERCENT = 26,
    VISION_RESCUE_MS = 2500,
    VISION_RESCUE_BLIND_MS = 450,
    REACQUIRE_SAMPLES = 2,
    SAMPLE_MS = LINE_SAMPLE_MS,
    /* Keep 20 ms between the first and last confirming sample. */
    CORNER_EDGE_SAMPLES = 1 + 20 / SAMPLE_MS,
    CORNER_CENTER_SAMPLES = 1 + 20 / SAMPLE_MS,
    CORNER_TIMEOUT_MS = 3000,
    SENSOR_STARTUP_MS = 5000,
    CENTERED_START_MS = 300,
    AMBIGUOUS_CONFIRM_MS = 600,
    CONTROL_DEADLINE_MS = 60,
    ENCODER_WINDOW_MS = 20,
    ENCODER_MAX_COUNTS_PER_MS = 12,
    REPORT_MS = 500
};

static const float center_tolerance_mm = 12.0f;
static const float corner_exit_mm = 18.0f;
static const float corner_edge_mm = 40.0f;

_Static_assert(MOTOR_PWM_LIMIT == TRACK_MAX_PERCENT * 10, "PWM limit mismatch");
_Static_assert(CORNER_OUTER_PERCENT <= TRACK_MAX_PERCENT, "Corner PWM exceeds limit");
_Static_assert(PROBE_PWM_PERCENT <= TRACK_MAX_PERCENT, "Probe PWM exceeds limit");
_Static_assert(VISION_RESCUE_MAX_PERCENT <= TRACK_MAX_PERCENT, "Vision rescue PWM exceeds limit");

typedef enum {
    WAITING, DRIVING, LINE_LOST, LINE_AMBIGUOUS, MOTOR_ERROR, ENCODER_RATE, CONTROL_TIMEOUT,
    CORNER_TIMEOUT,
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    AVOIDANCE_ERROR,
    AVOIDANCE_STALL,
#endif
} RunState;

typedef enum { CORNER_NONE, CORNER_LEFT, CORNER_RIGHT } CornerDirection;
typedef enum { RECOVERY_IDLE, RECOVERY_PROBE, RECOVERY_WAIT, RECOVERY_VISION_RESCUE } RecoveryPhase;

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
static bool ambiguous_pending;
static uint32_t ambiguous_since_ms;
static RecoveryPhase recovery_phase;
static uint32_t wait_since_ms;
static uint32_t vision_rescue_since_ms;
static uint32_t vision_rescue_last_ok_ms;
static bool vision_rescue_attempted;
static bool vision_rescue_from_avoid;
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
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        Motor_Disarm();
#endif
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
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
        &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRL,
        &GPIOA->CRL, &GPIOA->CRL, &GPIOA->CRH, &GPIOA->CRH
#else
        &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH, &GPIOB->CRH,
        &GPIOB->CRL, &GPIOA->CRL, &GPIOA->CRH, &GPIOA->CRH
#endif
    };
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    const unsigned pins[] = {10, 11, 8, 1, 4, 5, 12, 15};
#else
    const unsigned pins[] = {10, 11, 8, 9, 5, 5, 12, 15};
#endif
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
    config.kp = 0.20f;
    config.kd = 0.002f;
    config.search_timeout_ms = 0;
    line_follow_reset(&line_state);
    corner = (CornerState){0};
    white_pending = false;
    ambiguous_pending = false;
    recovery_phase = RECOVERY_IDLE;
    vision_rescue_since_ms = 0;
    vision_rescue_last_ok_ms = 0;
    vision_rescue_attempted = false;
    vision_rescue_from_avoid = false;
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

static unsigned black_bit_count(uint8_t mask)
{
    unsigned count = 0u;
    for (unsigned ch = 0u; ch < 8u; ++ch) {
        if ((mask & (1u << ch)) != 0u) {
            ++count;
        }
    }
    return count;
}

static bool line_is_centered(void)
{
    return line.status == LINE_FOLLOW_TRACKING && (line.black_mask & 0x18u) != 0u &&
           line.error_mm >= -center_tolerance_mm && line.error_mm <= center_tolerance_mm;
}

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
enum {
    BLACKBOX_FLASH_ADDR = 0x0800FC00u,
    BLACKBOX_MAGIC = 0xA5u,
    BLACKBOX_CAPACITY = 42u
};

typedef struct {
    uint8_t magic;
    uint8_t run_state;
    uint8_t avoid_phase;
    uint8_t avoid_fault;
    int8_t side;
    uint8_t black_mask;
    uint16_t t_10ms;
    uint16_t left_mm;
    uint16_t front_mm;
    uint16_t right_mm;
    uint16_t radius_mm;
    int32_t enc_left;
    int32_t enc_right;
} BlackboxRecord;

_Static_assert(sizeof(BlackboxRecord) == 24u, "BlackboxRecord must be 24 bytes");

static unsigned blackbox_count;
static bool blackbox_ready;

static void flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
    }
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
}

static void blackbox_reset(void)
{
    flash_unlock();
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = BLACKBOX_FLASH_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
    }
    FLASH->CR &= ~FLASH_CR_PER;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_LOCK;
    blackbox_count = 0u;
    blackbox_ready = true;
}

static uint16_t blackbox_range_mm(const AvoidanceRange *range, uint32_t now)
{
    if (!range->seen || !range->valid || now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS) {
        return 0u;
    }
    return range->raw_mm < range->mm ? range->raw_mm : range->mm;
}

static void blackbox_log(uint32_t now, RunState state)
{
    if (!blackbox_ready || blackbox_count >= BLACKBOX_CAPACITY ||
        (blackbox_count == BLACKBOX_CAPACITY - 1u && state == DRIVING)) {
        return;
    }
    int32_t left = 0, right = 0;
    Encoder_GetCounts(&left, &right);
    const uint32_t t10 = now / 10u;
    union {
        BlackboxRecord rec;
        uint16_t words[sizeof(BlackboxRecord) / 2u];
    } payload;
    payload.rec = (BlackboxRecord){
        .magic = BLACKBOX_MAGIC,
        .run_state = (uint8_t)state,
        .avoid_phase = (uint8_t)avoidance.phase,
        .avoid_fault = (uint8_t)avoidance.fault,
        .side = avoidance.side,
        .black_mask = last_black_mask,
        .t_10ms = t10 > UINT16_MAX ? UINT16_MAX : (uint16_t)t10,
        .left_mm = blackbox_range_mm(&avoidance.ranges[PA6_SONAR_LEFT], now),
        .front_mm = blackbox_range_mm(&avoidance.ranges[PA6_SONAR_FRONT], now),
        .right_mm = blackbox_range_mm(&avoidance.ranges[PA6_SONAR_RIGHT], now),
        .radius_mm = avoidance.radius_mm,
        .enc_left = left,
        .enc_right = right,
    };
    const uintptr_t addr = BLACKBOX_FLASH_ADDR + blackbox_count * sizeof(BlackboxRecord);
    flash_unlock();
    FLASH->CR |= FLASH_CR_PG;
    for (unsigned i = 0u; i < sizeof(BlackboxRecord) / 2u; ++i) {
        *(volatile uint16_t *)(addr + i * 2u) = payload.words[i];
        while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_LOCK;
    ++blackbox_count;
}

static void blackbox_print_range(uint16_t mm)
{
    if (mm == 0u) {
        DebugUart_Write("NO");
    } else if (mm == UINT16_MAX) {
        DebugUart_Write("CLR");
    } else {
        DebugUart_Number((int32_t)mm);
    }
}

static void blackbox_dump(void)
{
    static const char *const state_names[] = {
        "WAIT", "DRV", "LOST", "AMBIG", "MOT", "ERATE", "CTRL_TO", "CRN_TO", "AV_ERR", "AV_STL"
    };
    static const char *const phase_names[] = {
        "FLW", "CHK", "SCN", "T_OUT", "SHFT", "ALGN", "PASS", "T_IN", "REJN", "STOP"
    };
    _Static_assert(sizeof phase_names / sizeof phase_names[0] == AVOID_STOPPED + 1, "bb phase_names mismatch");
    static const char *const fault_names[] = { "-", "SONAR", "NOSP", "TO", "LINETO" };

    const BlackboxRecord *recs = (const BlackboxRecord *)BLACKBOX_FLASH_ADDR;
    if (recs[0].magic != BLACKBOX_MAGIC) {
        DebugUart_Write("BB: EMPTY\r\n");
        DebugUart_Flush();
        return;
    }
    DebugUart_Write("=== LAST RUN BLACKBOX ===\r\n");
    DebugUart_Flush();
    for (unsigned i = 0u; i < BLACKBOX_CAPACITY; ++i) {
        const BlackboxRecord r = recs[i];
        if (r.magic != BLACKBOX_MAGIC) {
            break;
        }
        DebugUart_Write("BB t=");
        DebugUart_Number((int32_t)r.t_10ms * 10);
        DebugUart_Write(" S=");
        DebugUart_Write(r.run_state < sizeof state_names / sizeof state_names[0]
                        ? state_names[r.run_state] : "?");
        DebugUart_Write(" P=");
        DebugUart_Write(r.avoid_phase < sizeof phase_names / sizeof phase_names[0]
                        ? phase_names[r.avoid_phase] : "?");
        DebugUart_Write(" F=");
        DebugUart_Write(r.avoid_fault < sizeof fault_names / sizeof fault_names[0]
                        ? fault_names[r.avoid_fault] : "?");
        DebugUart_Write(" SD=");
        DebugUart_Number((int32_t)r.side);
        DebugUart_Write(" R=");
        DebugUart_Number((int32_t)r.radius_mm);
        DebugUart_Write(" L/F/R=");
        blackbox_print_range(r.left_mm);
        DebugUart_PutChar('/');
        blackbox_print_range(r.front_mm);
        DebugUart_PutChar('/');
        blackbox_print_range(r.right_mm);
        DebugUart_Write(" E=");
        DebugUart_Number(r.enc_left);
        DebugUart_PutChar(',');
        DebugUart_Number(r.enc_right);
        DebugUart_Write(" G=");
        for (unsigned ch = 0u; ch < 8u; ++ch) {
            DebugUart_PutChar((r.black_mask & (1u << ch)) != 0u ? '1' : '0');
        }
        DebugUart_Write("\r\n");
        DebugUart_Flush();
    }
    DebugUart_Write("=== END BLACKBOX ===\r\n");
    DebugUart_Flush();
}
#endif

static void start_if_centered(uint32_t now)
{
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    if (encoder_counts_left == 0u || encoder_counts_right == 0u) {
        return;
    }
#endif
    if (now < SENSOR_STARTUP_MS || !line_is_centered() || black_bit_count(line.black_mask) > 3u) {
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
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
    blackbox_reset();
    last_control_ms = SysTick_Millis();
#endif
    Encoder_GetCounts(&previous_left, &previous_right);
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    start_left_counts = previous_left;
    start_right_counts = previous_right;
#endif
    last_encoder_ms = SysTick_Millis();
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
        if (line.status == LINE_FOLLOW_TRACKING) {
            /* Still seeing a valid line: release corner latch back to proportional tracking. */
            corner = (CornerState){0};
            return;
        }
        stop(CORNER_TIMEOUT);
        return;
    }

    const bool corner_recentered = line.status == LINE_FOLLOW_TRACKING &&
        line.error_mm >= -corner_exit_mm && line.error_mm <= corner_exit_mm;
    if (corner_recentered) {
        if (++corner.center_samples >= CORNER_CENTER_SAMPLES) {
            corner = (CornerState){0};
        }
    } else {
        corner.center_samples = 0;
        /* If we passed the center between samples, let normal steering correct it. */
        if (line.status == LINE_FOLLOW_TRACKING &&
            ((corner.direction == CORNER_LEFT && line.error_mm > corner_exit_mm) ||
             (corner.direction == CORNER_RIGHT && line.error_mm < -corner_exit_mm))) {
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

static bool vision_rescue_pwm(uint32_t now, uint8_t *out_left, uint8_t *out_right)
{
    VisionSnapshot vis;
    VisionUart_GetSnapshot(&vis);
    if (!VisionUart_IsFresh(&vis, now, VISION_UART_DEFAULT_TIMEOUT_MS) ||
        (vis.latest.flags & VISION_FLAG_LINE_VALID) == 0u ||
        vis.latest.line_offset == VISION_UART_OFFSET_INVALID) {
        return false;
    }
    int32_t off = (int32_t)vis.latest.line_offset;
    if (off > 100) {
        off = 100;
    } else if (off < -100) {
        off = -100;
    }
    const int32_t diff = (off * VISION_RESCUE_DIFF_PERCENT) / 100;
    int32_t left = (int32_t)VISION_RESCUE_BASE_PERCENT + diff;
    int32_t right = (int32_t)VISION_RESCUE_BASE_PERCENT - diff;
    if (left < 0) {
        left = 0;
    } else if (left > (int32_t)VISION_RESCUE_MAX_PERCENT) {
        left = (int32_t)VISION_RESCUE_MAX_PERCENT;
    }
    if (right < 0) {
        right = 0;
    } else if (right > (int32_t)VISION_RESCUE_MAX_PERCENT) {
        right = (int32_t)VISION_RESCUE_MAX_PERCENT;
    }
    *out_left = (uint8_t)left;
    *out_right = (uint8_t)right;
    return true;
}

static bool try_enter_vision_rescue(uint32_t now, bool from_avoid)
{
    if (vision_rescue_attempted) {
        return false;
    }
    uint8_t left = 0u, right = 0u;
    if (!vision_rescue_pwm(now, &left, &right)) {
        return false;
    }
    vision_rescue_attempted = true;
    vision_rescue_from_avoid = from_avoid;
    vision_rescue_since_ms = now;
    vision_rescue_last_ok_ms = now;
    corner = (CornerState){0};
    white_pending = true;
    recovery_phase = RECOVERY_VISION_RESCUE;
    set_drive_pwm(left, right);
    return true;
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
        vision_rescue_attempted = false;
        vision_rescue_from_avoid = false;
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
    if (recovery_phase == RECOVERY_VISION_RESCUE) {
        if (now - vision_rescue_since_ms >= VISION_RESCUE_MS ||
            now - vision_rescue_last_ok_ms >= VISION_RESCUE_BLIND_MS) {
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
            stop(vision_rescue_from_avoid ? AVOIDANCE_ERROR : LINE_LOST);
#else
            stop(LINE_LOST);
#endif
            return false;
        }
    } else if ((wait_ms == 0u && elapsed >= confirm_ms + probe_ms) ||
               (recovery_phase == RECOVERY_WAIT && now - wait_since_ms >= wait_ms)) {
        if (try_enter_vision_rescue(now, false)) {
            return false;
        }
        stop(LINE_LOST);
        return false;
    }
    if (corner_timed_out(now)) {
        if (!valid_line && try_enter_vision_rescue(now, false)) {
            return false;
        }
        stop(CORNER_TIMEOUT);
        return false;
    }

    if (!valid_line) {
        reacquire_samples = 0;
    } else if (++reacquire_samples >= REACQUIRE_SAMPLES) {
        recovery_phase = RECOVERY_IDLE;
        white_pending = false;
        vision_rescue_attempted = false;
        vision_rescue_from_avoid = false;
        return true;
    }

    check_encoders(now);
    if (run_state != DRIVING) {
        return false;
    }
    if (recovery_phase == RECOVERY_VISION_RESCUE) {
        uint8_t left = 0u, right = 0u;
        if (vision_rescue_pwm(now, &left, &right)) {
            vision_rescue_last_ok_ms = now;
            set_drive_pwm(left, right);
        }
    } else if (probe_ms != 0u && recovery_phase == RECOVERY_IDLE && elapsed >= confirm_ms) {
        begin_probe();
    } else if (wait_ms != 0u && recovery_phase == RECOVERY_PROBE && elapsed >= confirm_ms + probe_ms) {
        recovery_phase = RECOVERY_WAIT;
        wait_since_ms = now;
        set_drive_pwm(0, 0);
    }
    return false;
}

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
static int32_t travel_mm(int32_t current, int32_t start, uint16_t per_turn)
{
    const uint32_t difference = (uint32_t)current - (uint32_t)start;
    const int64_t counts = difference <= INT32_MAX ? (int64_t)difference :
                           (int64_t)difference - (INT64_C(1) << 32);
    const int64_t travel = counts * WHEEL_CIRCUMFERENCE_MM / per_turn;
    if (travel > INT32_MAX) {
        return INT32_MAX;
    }
    return travel < INT32_MIN ? INT32_MIN : (int32_t)travel;
}

static bool avoidance_motion_ok(const AvoidanceCommand *command, uint32_t now,
                                int32_t left_mm, int32_t right_mm)
{
    const int8_t left_direction = command->left_pwm < 0 ? -1 : command->left_pwm > 0;
    const int8_t right_direction = command->right_pwm < 0 ? -1 : command->right_pwm > 0;
    if (left_direction != avoidance_motion.left_direction ||
        right_direction != avoidance_motion.right_direction) {
        avoidance_motion.left_direction = left_direction;
        avoidance_motion.right_direction = right_direction;
    } else if (now - avoidance_motion.since_ms < MOTION_CHECK_MS) {
        return true;
    } else {
        const int32_t left_abs = command->left_pwm < 0 ? -command->left_pwm : command->left_pwm;
        const int32_t right_abs = command->right_pwm < 0 ? -command->right_pwm : command->right_pwm;
        const bool check_left = left_direction != 0 && (left_abs >= 190 || left_abs >= right_abs);
        const bool check_right = right_direction != 0 && (right_abs >= 190 || right_abs >= left_abs);
        if ((check_left &&
             left_direction * ((int64_t)left_mm - avoidance_motion.left_mm) < MOTION_MIN_MM) ||
            (check_right &&
             right_direction * ((int64_t)right_mm - avoidance_motion.right_mm) < MOTION_MIN_MM)) {
            return false;
        }
    }
    avoidance_motion.since_ms = now;
    avoidance_motion.left_mm = left_mm;
    avoidance_motion.right_mm = right_mm;
    return true;
}

static bool avoidance_allows_track(uint32_t now, uint8_t raw, uint16_t *track_limit)
{
    check_encoders(now);
    if (run_state != DRIVING) {
        return false;
    }
    int32_t left, right;
    Encoder_GetCounts(&left, &right);
    const int32_t left_mm = travel_mm(left, start_left_counts, encoder_counts_left);
    const int32_t right_mm = travel_mm(right, start_right_counts, encoder_counts_right);
    const AvoidanceCommand command = obstacle_avoidance_step(&avoidance, now, left_mm, right_mm, &line);
    if (avoidance.phase == AVOID_STOPPED) {
        if (avoidance.fault == AVOID_LINE_TIMEOUT && !vision_rescue_attempted) {
            uint8_t left = 0u, right = 0u;
            if (vision_rescue_pwm(now, &left, &right)) {
                AvoidanceRange saved_ranges[3];
                for (unsigned i = 0u; i < 3u; ++i) {
                    saved_ranges[i] = avoidance.ranges[i];
                }
                obstacle_avoidance_reset(&avoidance);
                for (unsigned i = 0u; i < 3u; ++i) {
                    avoidance.ranges[i] = saved_ranges[i];
                }
                avoidance_had_control = false;
                avoidance_motion.left_direction = 0;
                avoidance_motion.right_direction = 0;
                configure_line_follow();
                (void)try_enter_vision_rescue(now, true);
                white_since_ms = now;
                return true;
            }
        }
        stop(AVOIDANCE_ERROR);
        return false;
    }
    if (command.action == AVOID_DRIVE || command.action == AVOID_BRAKE) {
        if (!avoidance_motion_ok(&command, now, left_mm, right_mm)) {
            stop(AVOIDANCE_STALL);
            return false;
        }
        avoidance_had_control = true;
        last_left_percent = 0u;
        last_right_percent = 0u;
        /* SysTick can stop the car immediately before this motor command. */
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (run_state == DRIVING) {
            Motor_SetPWM(command.left_pwm, command.right_pwm);
        }
        __set_PRIMASK(mask);
        return false;
    }
    if (avoidance_had_control || command.action == AVOID_RESUME_TRACK) {
        configure_line_follow();
        line = line_follow_step(&line_state, &config, raw, now);
        avoidance_had_control = false;
        avoidance_motion.left_direction = 0;
        avoidance_motion.right_direction = 0;
    }
    if (command.action == AVOID_LIMIT_TRACK) {
        *track_limit = command.track_pwm_limit;
    }
    return true;
}

static void report_avoidance(uint32_t now)
{
    static const char *const phase_names[] = {
        "FOLLOW", "CHECK", "SCAN", "TURN_OUT", "SHIFT_OUT", "ALIGN", "PASS", "TURN_IN", "REJOIN", "STOPPED"
    };
    _Static_assert(sizeof phase_names / sizeof phase_names[0] == AVOID_STOPPED + 1, "phase_names mismatch");
    static const char *const fault_names[] = {
        "-", "SONAR", "NO_SPACE", "MANEUVER_TIMEOUT", "LINE_TIMEOUT"
    };
    static const char *const sensor_labels[] = {" L=", " F=", " R="};
    DebugUart_Write("AVOID=");
    DebugUart_Write(phase_names[avoidance.phase]);
    DebugUart_Write(" FAULT=");
    DebugUart_Write(fault_names[avoidance.fault]);
    if (avoidance.phase == AVOID_TURN_OUT || avoidance.phase == AVOID_TURN_IN) {
        DebugUart_Write(" RADIUS=");
        DebugUart_Number((int32_t)avoidance.radius_mm);
    }
    for (unsigned i = 0; i < sizeof sensor_labels / sizeof sensor_labels[0]; ++i) {
        const AvoidanceRange *range = &avoidance.ranges[i];
        DebugUart_Write(sensor_labels[i]);
        if (!range->seen) {
            DebugUart_Write("WAIT");
        } else if (now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS) {
            DebugUart_Write("STALE");
        } else if (!range->valid) {
            DebugUart_Write("NO_ECHO");
        } else if (range->mm == UINT16_MAX) {
            DebugUart_Write("CLEAR");
        } else {
            DebugUart_Number((int32_t)range->mm);
        }
    }
    int32_t left, right;
    Encoder_GetCounts(&left, &right);
    DebugUart_Write(" ENC=");
    DebugUart_Number(left);
    DebugUart_PutChar(',');
    DebugUart_Number(right);
    DebugUart_Write("\r\n");
}
#endif

static void control_step(uint32_t now)
{
    if (now - last_control_ms < SAMPLE_MS) {
        return;
    }
    last_control_ms = now;
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    const uint8_t raw = line_follow_pack_r08_ft((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
#else
    const uint8_t raw = line_follow_pack_r03((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR);
#endif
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
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    uint16_t track_limit = MOTOR_PWM_LIMIT;
    if (!avoidance_allows_track(now, raw, &track_limit)) {
        return;
    }
#endif
    const CornerDirection hint = wide_corner_hint(line.black_mask);
    const bool ambiguous = line.status == LINE_FOLLOW_AMBIGUOUS &&
        (hint == CORNER_NONE || (corner.direction != CORNER_NONE && corner.direction != hint));
    if (ambiguous && recovery_phase != RECOVERY_WAIT) {
        if (!ambiguous_pending) {
            ambiguous_pending = true;
            ambiguous_since_ms = now;
        } else if (now - ambiguous_since_ms >= AMBIGUOUS_CONFIRM_MS) {
            stop(LINE_AMBIGUOUS);
            return;
        }
        /* Treat brief ambiguous frames as noise while keeping safety checks active. */
        corner.edge_samples = 0;
        corner.center_samples = 0;
        reacquire_samples = 0;
        if (corner_timed_out(now)) {
            stop(CORNER_TIMEOUT);
            return;
        }
#if !defined(PA6_AVOIDANCE) || !PA6_AVOIDANCE
        check_encoders(now);
#endif
        return;
    }
    ambiguous_pending = false;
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

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    if (corner.direction == CORNER_NONE) {
        const uint8_t peak = left > right ? left : right;
        if ((unsigned)peak * 10u > track_limit) {
            left = (uint8_t)((unsigned)left * (track_limit / 10u) / peak);
            right = (uint8_t)((unsigned)right * (track_limit / 10u) / peak);
        }
    }
#else
    check_encoders(now);
#endif
    set_drive_pwm(left, right);
}

static void report_status(RunState state)
{
    switch (state) {
    case WAITING: {
        static const char *const lf_names[] = { "TRK", "SRCH", "LOST", "AMBIG" };
        char channels[] = "00000000";
        for (unsigned ch = 0; ch < 8u; ++ch) {
            if ((line.black_mask & (1u << ch)) != 0u) {
                channels[ch] = '1';
            }
        }
        DebugUart_Write("WAIT CENTERED LINE G=");
        DebugUart_Write(channels);
        DebugUart_Write(" ST=");
        DebugUart_Write(lf_names[line.status]);
        DebugUart_Write("\r\n");
        break;
    }
    case DRIVING:
        if (recovery_phase == RECOVERY_PROBE) {
            DebugUart_Write("PROBE\r\n");
        } else if (recovery_phase == RECOVERY_WAIT) {
            DebugUart_Write("WAIT_LINE\r\n");
        } else if (recovery_phase == RECOVERY_VISION_RESCUE) {
            DebugUart_Write("VISION_RESCUE\r\n");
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
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    case AVOIDANCE_ERROR: DebugUart_Write("STOP AVOIDANCE\r\n"); break;
    case AVOIDANCE_STALL: DebugUart_Write("STOP AVOIDANCE_STALL\r\n"); break;
#endif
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

static void report_vision(uint32_t now)
{
    VisionSnapshot vis;
    VisionUart_GetSnapshot(&vis);
    if (VisionUart_IsFresh(&vis, now, VISION_UART_DEFAULT_TIMEOUT_MS)) {
        DebugUart_Write("VIS=OK(spd=");
        DebugUart_Number((int32_t)vis.latest.speed_hint);
        DebugUart_Write(",obs=");
        DebugUart_Number((int32_t)vis.latest.obs_side);
        DebugUart_Write(",off=");
        DebugUart_Number((int32_t)vis.latest.line_offset);
        DebugUart_Write(",fin=");
        DebugUart_Number((vis.latest.flags & VISION_FLAG_FINISH_LINE) != 0u ? 1 : 0);
        DebugUart_Write(",rx=");
        DebugUart_Number((int32_t)vis.rx_frames);
        DebugUart_Write(")\r\n");
    } else {
        DebugUart_Write("VIS=TIMEOUT(rx=");
        DebugUart_Number((int32_t)vis.rx_frames);
        DebugUart_Write(",bad=");
        DebugUart_Number((int32_t)vis.bad_checksums);
        DebugUart_Write(")\r\n");
    }
}

int main(void)
{
    /* The bench test established A-left forward +, B-right forward -. */
    const MotorWiring wiring = {
        .swap_ab = false,
        .swap_encoder_ab = true,
        .left_drive_sign = -1,
        .right_drive_sign = 1,
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        .left_encoder_sign = PA6_ENCODER_LEFT_SIGN,
        .right_encoder_sign = PA6_ENCODER_RIGHT_SIGN,
#else
        .left_encoder_sign = 1,
        .right_encoder_sign = 1,
#endif
    };
    DebugUart_Init(115200);
    VisionUart_Init(115200u);
    DebugUart_SetMirror(VisionUart_PutChar, VisionUart_PollTx, VisionUart_TxBusy);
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

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    obstacle_avoidance_reset(&avoidance);
    if (!pa6_sonar_init()) {
        DebugUart_Write("STOP SONAR_INIT\r\n");
        for (;;) {
            DebugUart_Poll();
        }
    }
    if (encoder_counts_left == 0u || encoder_counts_right == 0u) {
        DebugUart_Write("SONAR CHECK | MOTOR DISARMED\r\n");
    } else {
        DebugUart_Write("SONAR AVOIDANCE | " PINOUT_TAG "\r\n");
    }
#endif
    DebugUart_Write(CH1_IS_LEFT
        ? PINOUT_TAG " CORNER LINE | CH1 LEFT" SAMPLE_BANNER LOSS_BANNER PROBE_BANNER WAIT_BANNER "\r\n"
        : PINOUT_TAG " CORNER LINE | CH1 RIGHT" SAMPLE_BANNER LOSS_BANNER PROBE_BANNER WAIT_BANNER "\r\n");
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
    DebugUart_Flush();
    blackbox_dump();
#endif
    uint32_t last_report_ms = 0;
    RunState last_reported_state = WAITING;
    CornerDirection last_reported_corner = CORNER_NONE;
    RecoveryPhase last_reported_recovery = RECOVERY_IDLE;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
    AvoidancePhase last_logged_phase = AVOID_FOLLOW;
    AvoidanceFault last_logged_fault = AVOID_NO_FAULT;
#endif
    for (;;) {
        const uint32_t now = SysTick_Millis();
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        Pa6SonarReading reading;
        if (pa6_sonar_poll(now, &reading)) {
            obstacle_avoidance_record(&avoidance, &reading);
        }
#if defined(FLASH)
        uint8_t cmd = 0u;
        if (run_state == WAITING && DebugUart_ReadByte(&cmd) && (cmd == 'd' || cmd == 'D')) {
            blackbox_dump();
        }
#endif
#endif
        control_step(now);
        const RunState state = run_state;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
        if (state != last_reported_state || avoidance.phase != last_logged_phase ||
            avoidance.fault != last_logged_fault) {
            last_logged_phase = avoidance.phase;
            last_logged_fault = avoidance.fault;
            if (state != WAITING) {
                blackbox_log(now, state);
            }
        }
#endif
        if (state != last_reported_state || corner.direction != last_reported_corner ||
            recovery_phase != last_reported_recovery ||
            now - last_report_ms >= REPORT_MS) {
            last_report_ms = now;
            last_reported_state = state;
            last_reported_corner = corner.direction;
            last_reported_recovery = recovery_phase;
            report_status(state);
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
            report_avoidance(now);
#endif
            report_vision(now);
        }
        DebugUart_Poll();
    }
}
