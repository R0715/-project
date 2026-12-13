#include "control.h"
#include "car_config.h"
#include "gray.h"
#include "sys_tick.h"
#include "blackbox.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
#include "obstacle_avoidance.h"

enum {
    WHEEL_CIRCUMFERENCE_MM = 151,
    REJOIN_LOSS_YAW_MM = WHEEL_TRACK_MM * 2007 / 1000, /* ~115 degrees */
    MOTION_CHECK_MS = 1800,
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
    CORNER_TIMEOUT_MS = 3000,
    START_ALL_BLACK_MS = 5000,
    START_LAUNCH_MAX_MS = 600,
    FINISH_ARM_AFTER_MS = 5000,
    FINISH_TRACK_HISTORY_MS = 300,
    FINISH_POST_AVOID_MS = 1500,
    REJOIN_CAUTION_MM = 500, REJOIN_CAUTION_MAX_MS = 4000,
    REJOIN_TURN_MEMORY_MS = 120,
    REJOIN_LOSS_MAX_MS = 1300,
    REJOIN_EDGE_SAMPLES = 1 + 10 / SAMPLE_MS,
    AMBIGUOUS_CONFIRM_MS = 600,
    CONTROL_DEADLINE_MS = 60,
    ENCODER_WINDOW_MS = 20,
    ENCODER_MAX_COUNTS_PER_MS = 12
};

static const float corner_exit_mm = 18.0f;
static const float corner_edge_mm = 40.0f;

_Static_assert(MOTOR_PWM_LIMIT == TRACK_MAX_PERCENT * 10, "PWM limit mismatch");
_Static_assert(CORNER_OUTER_PERCENT <= TRACK_MAX_PERCENT, "Corner PWM exceeds limit");
_Static_assert(PROBE_PWM_PERCENT <= TRACK_MAX_PERCENT, "Probe PWM exceeds limit");

typedef struct {
    CornerDirection direction;
    CornerDirection edge_direction;
    uint32_t started_ms;
    uint8_t edge_samples;
    uint8_t center_samples;
} CornerState;

static volatile RunState run_state;
static volatile uint32_t last_control_ms;
static bool all_black_pending;
static uint32_t all_black_since_ms;
static uint32_t drive_started_ms;
static bool left_start_bar;
static uint32_t normal_track_ms;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
static uint32_t last_avoid_end_ms;
static FinishDetector finish_detector;
static FinishMark finish_mark;
static struct {
    bool active, searching;
    CornerDirection direction, candidate;
    uint32_t turn_ms;
    int32_t left, right;
} rejoin;
#endif
static bool white_pending;
static uint32_t white_since_ms;
static bool ambiguous_pending;
static uint32_t ambiguous_since_ms;
static RecoveryPhase recovery_phase;
static VisionRecovery vision;
static uint32_t wait_since_ms;
static uint8_t reacquire_samples;
static uint8_t last_left_percent, last_right_percent;
static uint8_t probe_left_percent, probe_right_percent;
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

void Control_Init(void)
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
    vision = (VisionRecovery){0};
    reacquire_samples = 0;
    normal_track_ms = 0u;
#if PA6_AVOIDANCE
    finish_detector = (FinishDetector){0};
    finish_mark = FINISH_NONE;
    rejoin.active = rejoin.searching = false;
    rejoin.direction = rejoin.candidate = CORNER_NONE;
#endif
    probe_left_percent = 0u;
    probe_right_percent = 0u;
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

static void start_if_all_black(uint32_t now)
{
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    if (encoder_counts_left == 0u || encoder_counts_right == 0u) {
        return;
    }
#endif
    if (line.black_mask != 0xFFu) {
        all_black_pending = false;
        return;
    }
    if (!all_black_pending) {
        all_black_pending = true;
        all_black_since_ms = now;
        return;
    }
    if (now - all_black_since_ms < START_ALL_BLACK_MS) {
        return;
    }
    if (!Motor_Arm()) {
        run_state = MOTOR_ERROR;
        return;
    }
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
    Blackbox_Reset();
    last_control_ms = SysTick_Millis();
#endif
    Encoder_GetCounts(&previous_left, &previous_right);
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    start_left_counts = previous_left;
    start_right_counts = previous_right;
    last_avoid_end_ms = 0u;
#endif
    last_encoder_ms = SysTick_Millis();
    drive_started_ms = last_control_ms;
    left_start_bar = false;
    normal_track_ms = 0u;
    all_black_pending = false;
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
    float edge_mm = corner_edge_mm;
    unsigned samples = CORNER_EDGE_SAMPLES;
#if PA6_AVOIDANCE
    if (rejoin.active && !line_mask_split(line.black_mask)) {
        edge_mm = 30.0f;
        samples = REJOIN_EDGE_SAMPLES;
    }
#endif
    if (line.error_mm <= -edge_mm) {
        edge = CORNER_LEFT;
    } else if (line.error_mm >= edge_mm) {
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
    return corner.edge_samples >= samples ? edge : CORNER_NONE;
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
    probe_left_percent = left;
    probe_right_percent = right;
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
        vision = (VisionRecovery){0};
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
        vision = (VisionRecovery){0};
        wait_since_ms = now;
        set_drive_pwm(0, 0);
    }
    if (recovery_phase == RECOVERY_PROBE) {
        VisionSnapshot snap;
        VisionUart_GetSnapshot(&snap);
        VisionRecovery_Step(&vision, &snap, now, white_since_ms, PROBE_PWM_PERCENT);
        if (vision.mode == VIS_STEER) {
            set_drive_pwm(vision.left, vision.right);
        } else if (vision.mode == VIS_HOLD) {
            set_drive_pwm(0u, 0u);
        } else {
            set_drive_pwm(probe_left_percent, probe_right_percent);
        }
    }
    return false;
}

static bool finish_armed(uint32_t now)
{
    return left_start_bar && recovery_phase == RECOVERY_IDLE &&
           now - drive_started_ms >= FINISH_ARM_AFTER_MS &&
           normal_track_ms >= FINISH_TRACK_HISTORY_MS;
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
        /* A brief sonar brake during FOLLOW must not drop rejoin protection. */
        const bool protect = rejoin.active || command.action == AVOID_RESUME_TRACK;
        Control_Init();
        last_avoid_end_ms = now;
        rejoin.active = protect;
        line = line_follow_step(&line_state, &config, raw, now);
        avoidance_had_control = false;
        avoidance_motion.left_direction = 0;
        avoidance_motion.right_direction = 0;
    }
    /* Reuse the encoder snapshot above. Check the raw bar before any
     * corner interpretation or recovery PWM changes the heading. */
    if (avoidance.obstacle_count >= FINISH_MIN_OBSTACLES && avoidance.phase == AVOID_FOLLOW &&
        now - last_avoid_end_ms >= FINISH_POST_AVOID_MS && finish_armed(now) &&
        (!rejoin.searching || line.black_mask == 0xffu)) {
        finish_mark = finish_line_step(&finish_detector, line.black_mask, now, left_mm, right_mm);
        if (finish_mark != FINISH_NONE) {
            stop(FINISHED);
            return false;
        }
    } else if (finish_detector.previous) {
        finish_detector = (FinishDetector){0};
    }
    /* The first bend may be reached at different speeds. Measure travel from
     * the verified handoff, independent of the shorter sonar rearm window. */
    if (rejoin.active && !rejoin.searching) {
        const int64_t twice = (int64_t)left_mm - avoidance.entry_left_mm +
                              (int64_t)right_mm - avoidance.entry_right_mm;
        if (twice >= 2 * REJOIN_CAUTION_MM || now - avoidance.phase_ms >= REJOIN_CAUTION_MAX_MS)
            rejoin.active = false;
    }
    if (command.action == AVOID_LIMIT_TRACK || command.action == AVOID_RESUME_TRACK) {
        *track_limit = command.track_pwm_limit;
    }
    return true;
}

/* After a bypass the bar can pass through the middle of a tight corner
 * and briefly read white. Keep the last supported bend direction instead
 * of projecting the last pair of wheel speeds forward for three seconds. */
static bool rejoin_lost(uint32_t now)
{
    if (!rejoin.active || (!rejoin.searching && line.black_mask)) return false;
    int32_t left, right;
    Encoder_GetCounts(&left, &right);
    if (!rejoin.searching) {
        rejoin.searching = true;
        rejoin.left = left;
        rejoin.right = right;
        white_since_ms = now;
        reacquire_samples = 0;
        if (now - rejoin.turn_ms > REJOIN_TURN_MEMORY_MS)
            rejoin.direction = CORNER_NONE;
    }
    /* A single contiguous run with no pair three probes apart is 1-3 wide. */
    if (line.status == LINE_FOLLOW_TRACKING && !line_mask_split(line.black_mask) &&
        !(line.black_mask & (line.black_mask >> 3))) {
        if (++reacquire_samples >= REACQUIRE_SAMPLES) {
            rejoin.searching = false;
            rejoin.direction = rejoin.candidate = CORNER_NONE;
            corner = (CornerState){0};
            return false;
        }
    } else {
        reacquire_samples = 0;
    }
    const int64_t yaw = (int64_t)travel_mm(left, rejoin.left, encoder_counts_left)
                         - travel_mm(right, rejoin.right, encoder_counts_right);
    if (now - white_since_ms >= REJOIN_LOSS_MAX_MS ||
        yaw >= REJOIN_LOSS_YAW_MM || yaw <= -REJOIN_LOSS_YAW_MM) {
        stop(LINE_LOST);
    } else if (rejoin.direction == CORNER_NONE) {
        const uint32_t confirm_ms = LINE_LOSS_CONFIRM_MS;
        if (now - white_since_ms >= confirm_ms) set_drive_pwm(0, 0);
    } else {
        corner.direction = rejoin.direction;
        set_drive_pwm(rejoin.direction == CORNER_LEFT ? 0 : CORNER_OUTER_PERCENT,
                      rejoin.direction == CORNER_RIGHT ? 0 : CORNER_OUTER_PERCENT);
    }
    return true;
}

void Control_ResetAvoidance(void)
{
    obstacle_avoidance_reset(&avoidance);
}

void Control_PollSonar(uint32_t now)
{
    Pa6SonarReading reading;
    if (pa6_sonar_poll(now, &reading)) {
        obstacle_avoidance_record(&avoidance, &reading);
    }
}
#endif

void Control_Step(uint32_t now)
{
    if (now - last_control_ms < SAMPLE_MS) {
        return;
    }
    last_control_ms = now;
    const uint8_t raw = Gray_Read();
    line = line_follow_step(&line_state, &config, raw, now);
    if (LINE_LOSS_PROBE_MS != 0) {
        last_black_mask = line.black_mask;
    }
    if (run_state == WAITING) {
        start_if_all_black(now);
        now = last_control_ms;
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
    if (!left_start_bar && line.black_mask != 0xFFu) {
        left_start_bar = true;
    }
    if (!left_start_bar && now - drive_started_ms < START_LAUNCH_MAX_MS) {
        ambiguous_pending = false;
        uint8_t launch = TRACK_BASE_PERCENT;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        if ((unsigned)launch * 10u > track_limit) {
            launch = (uint8_t)(track_limit / 10u);
        }
#else
        check_encoders(now);
        if (run_state != DRIVING) {
            return;
        }
#endif
        set_drive_pwm(launch, launch);
        return;
    }
#if PA6_AVOIDANCE
    if (rejoin_lost(now)) return;
#else
    if (finish_armed(now) && line.black_mask == 0xffu) {
        stop(FINISHED);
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
        /* A wide mark is not a steering cue. Do not latch stale vision PWM. */
        if (recovery_phase == RECOVERY_PROBE) {
            vision = (VisionRecovery){ .mode = VIS_HOLD };
            set_drive_pwm(0, 0);
            const uint32_t probe_end_ms = LINE_LOSS_CONFIRM_MS + LINE_LOSS_PROBE_MS;
            if (now - white_since_ms >= probe_end_ms) {
                if (LINE_LOSS_WAIT_MS == 0) {
                    stop(LINE_LOST);
                } else {
                    recovery_phase = RECOVERY_WAIT;
                    vision = (VisionRecovery){0};
                    wait_since_ms = now;
                }
            }
        }
#if PA6_AVOIDANCE
        if (rejoin.active) rejoin.candidate = CORNER_NONE;
#endif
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
    if (line.status == LINE_FOLLOW_TRACKING && normal_track_ms < FINISH_TRACK_HISTORY_MS) {
        normal_track_ms += SAMPLE_MS;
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
    if (rejoin.active) {
        const bool clean = line.status == LINE_FOLLOW_TRACKING && !line_mask_split(line.black_mask);
        CornerDirection next = hint;
        if (clean && line.error_mm <= -24.0f) next = CORNER_LEFT;
        if (clean && line.error_mm >= 24.0f) next = CORNER_RIGHT;
        /* A lone edge sample must not launch an entire blind turn. */
        if (next != CORNER_NONE && (next == rejoin.candidate || hint != CORNER_NONE)) {
            rejoin.direction = next;
            rejoin.turn_ms = now;
        } else if (next != CORNER_NONE && next != rejoin.direction) {
            rejoin.direction = CORNER_NONE;
        }
        rejoin.candidate = next;
        if (track_limit > FOLLOW_LIMIT_PWM) track_limit = FOLLOW_LIMIT_PWM;
    }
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


ControlStatus Control_Status(void)
{
    return (ControlStatus){
        .state = run_state, .direction = corner.direction, .recovery = recovery_phase,
        .vision = vision.mode,
        .black_mask = line.black_mask, .stopped_mask = stopped_black_mask,
        .line_status = line.status,
#if PA6_AVOIDANCE
        .avoid = &avoidance, .finish_mark = finish_mark,
#endif
    };
}
