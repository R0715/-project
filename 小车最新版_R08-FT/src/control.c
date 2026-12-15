#include "control.h"
#include "speed_profile.h"
#include "car_config.h"
#include "gray.h"
#include "sys_tick.h"
#include "blackbox.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
#include "obstacle_avoidance.h"

enum {
    WHEEL_CIRCUMFERENCE_MM = 151,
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
    TRACK_MAX_PWM = TRACK_MAX_PERCENT * 10,
    CURVE_MIN_BASE_PERCENT = 20,
    CORNER_OUTER_PERCENT = 28,
    REPEATED_LOSS_MS = 900,
    STEADY_TRACK_MS = 500,
    PROBE_PWM_PERCENT = 25,
    REJOIN_RESCUE_PERCENT = 24,
    REACQUIRE_SAMPLES = 2,
    SAMPLE_MS = LINE_SAMPLE_MS,
    /* Keep 20 ms between the first and last confirming sample. */
    CORNER_EDGE_SAMPLES = 1 + 20 / SAMPLE_MS,
    CORNER_CENTER_SAMPLES = 1 + 20 / SAMPLE_MS,
    CORNER_TIMEOUT_MS = 3000,
    START_ALL_BLACK_MS = 5000,
    START_LAUNCH_MAX_MS = 600,
    FINISH_ARM_AFTER_MS = 10000,
    FINISH_TRACK_HISTORY_MS = 300,
    FINISH_POST_AVOID_MS = 2500,
    COURSE_BYPASSES = 4,
    /* Some practice laps omit obstacles. Wheel travel includes the bypass
     * arcs and is only permission to examine the bar, never a stop trigger. */
    FINISH_DISTANCE_ARM_MS = 18000,
    FINISH_MEAN_MM = 7300,
    FINISH_MIN_WHEEL_MM = 6400,
    FINISH_FINAL_GUARD_MS = 1000,
    HANDOFF_SLOW_MM = 250,
    HANDOFF_SLOW_MS = 1000,
    POST_OBS4_BOOST_END_MM = 900,
    POST_OBS4_BASE_PERCENT = 31,
    POST_OBS4_CURVE_MIN_PERCENT = 22,
    POST_OBS4_CORNER_LEFT_PERCENT = 33,
    FINISH_SWEEP_MS = 90,
    SLOW_TRACK_PWM = 220,
    TRACK_PITCH_MM = 12,
    TRACK_EDGE_MM = 42,
    TRACK_D_TAU_MS = 20,
    TRACK_D_LIMIT_PM = 30,
    TRACK_RATE_SLOW_START = 120,
    TRACK_BASE_ACCEL_PM = 10,
    TRACK_BASE_DECEL_PM = 20,
    TRACK_STEER_STEP_PM = 10,
    TRACK_OUTER_ERR_MM = 24,
    TRACK_OUTER_STEER_STEP_PM = 30,
    FINISH_CONFIRM_MS = 10,
    AMBIGUOUS_CONFIRM_MS = 600,
    LIFT_CONFIRM_MS = 500,
    CONTROL_DEADLINE_MS = 60,
    ENCODER_WINDOW_MS = 20,
    ENCODER_MAX_COUNTS_PER_MS = 12
};

static const float corner_exit_mm = 18.0f;
static const float corner_edge_mm = 40.0f;

_Static_assert(MOTOR_PWM_LIMIT >= TRACK_MAX_PWM, "PWM limit below track max");
_Static_assert(CORNER_OUTER_PERCENT <= TRACK_MAX_PERCENT, "Corner PWM exceeds limit");
_Static_assert(PROBE_PWM_PERCENT <= TRACK_MAX_PERCENT, "Probe PWM exceeds limit");
_Static_assert(POST_OBS4_BASE_PERCENT <= TRACK_MAX_PERCENT, "Post-obs4 base PWM exceeds limit");
_Static_assert(POST_OBS4_CORNER_LEFT_PERCENT <= TRACK_MAX_PERCENT, "Post-obs4 corner PWM exceeds limit");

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
static bool finish_pending;
static uint32_t finish_since_ms;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
static uint32_t last_avoid_end_ms;
static int32_t last_avoid_end_left_mm, last_avoid_end_right_mm;
static uint8_t completed_bypasses;
static bool long_approach;
static struct {
    bool pending, used;
    uint8_t seq;
    uint32_t at;
} realign;
static bool slow_handoff;
static uint32_t probe_total_ms, stable_track_ms;
static uint8_t loss_count;
static struct {
    uint32_t start_ms, last_ms;
    uint8_t covered, previous;
    bool crossed_center;
} finish_sweep;
#endif
static bool white_pending;
static uint32_t white_since_ms;
static bool ambiguous_pending;
static uint32_t ambiguous_since_ms;
static bool lift_pending;
static uint32_t lift_since_ms;
static RecoveryPhase recovery_phase;
static VisionRecovery vision;
/* MAP motion requires explicit authorization. CHECK only accepts a side. */
static struct {
    bool allowed, used_in_window;
    uint8_t sources, handoffs;
    int16_t left, right;
} guide;
typedef struct {
    uint16_t turned, remaining, chunk_start;
    uint32_t began, paused;
    bool moving, settling;
    GuideReason pause_reason;
    int32_t last_l, last_r, drift;
    int8_t direction;
    uint8_t side_seq, side_seen, side_source, side_pin;
    bool side_confirmed;
    uint32_t side_ms;
} SearchBudget;
static SearchBudget search;
static uint32_t vision_after_ms;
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
typedef struct {
    bool has_error;
    bool has_output;
    float last_error_mm;
    float filtered_rate;
    uint32_t last_ms;
    float last_base_pm;
    float last_steer_pm;
} TrackSmooth;
static TrackSmooth track_smooth;

static void reset_track_smooth(void)
{
    track_smooth = (TrackSmooth){0};
}

static void reset_guide_window(void)
{
    guide.allowed = false;
    guide.used_in_window = false;
    search = (SearchBudget){0};
}

static void guide_handoff(void)
{
    if (guide.used_in_window && guide.handoffs < UINT8_MAX) ++guide.handoffs;
    reset_guide_window();
}

/* Called inside the existing interrupt mask, after checking DRIVING. */
static void apply_pwm(int16_t left, int16_t right)
{
    Motor_SetPWM(left, right);
    guide.left = left;
    guide.right = right;
    if (guide.allowed && vision.mode == VIS_STEER && (left || right)) {
        guide.sources |= vision.source;
        guide.used_in_window = true;
    }
}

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

static uint32_t speed_word = SPEED_STABLE;
static uint8_t speed_percent(unsigned field)
{
    return (uint8_t)(speed_pwm(speed_word, field) / 10);
}

static void apply_track_profile(void)
{
    config.base_percent = speed_percent(SPD_BASE);
    config.max_percent = speed_percent(SPD_MAX);
    config.curve_min_base_percent = speed_percent(SPD_CURVE);
    config.kp = 0.20f;
    config.kd = 0.002f;
}

/* One complete profile per packet. Require two distinct arrivals in WAIT.
 * Never write flash or change the profile while armed or on the launch bar. */
static void accept_speed(uint32_t now)
{
    static uint32_t candidate, at;
    VisionSnapshot f;
    VisionUart_GetSnapshot(&f);
    const VisionDecision *d = &f.latest;
    if (line.black_mask == 255u || d->flags != VISION_SPEED ||
        !VisionUart_IsFresh(&f, now, 150u)) {
        if (line.black_mask == 255u || d->flags != VISION_SPEED) candidate = 0;
        return;
    }
    const uint32_t w = ((uint32_t)d->speed_hint << 24) | ((uint32_t)d->obs_side << 16) |
                       ((uint32_t)(uint8_t)d->line_offset << 8) | d->seq;
    if (!speed_valid(w) || w == speed_word) { candidate = 0; return; }
    if (candidate != w || now - at > 1400u) {
        candidate = w;
        at = f.last_rx_ms;
    } else if (f.last_rx_ms != at) {
        speed_word = w;
        apply_track_profile();
        candidate = 0;
    }
}

void Control_Init(void)
{
    config = line_follow_default_config(false, CH1_IS_LEFT != 0);
    config.search_timeout_ms = 0;
    apply_track_profile();
    line_follow_reset(&line_state);
    reset_track_smooth();
    corner = (CornerState){0};
    white_pending = false;
#if PA6_AVOIDANCE
    probe_total_ms = stable_track_ms = loss_count = 0u;
#endif
    ambiguous_pending = false;
    lift_pending = false;
    recovery_phase = RECOVERY_IDLE;
    vision = (VisionRecovery){0};
    reset_guide_window();
    reacquire_samples = 0;
    normal_track_ms = 0u;
    finish_pending = false;
    finish_since_ms = 0u;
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

static unsigned black_count(uint8_t mask)
{
    unsigned count = 0u;
    for (unsigned ch = 0u; ch < 8u; ++ch) {
        if ((mask & (1u << ch)) != 0u) {
            ++count;
        }
    }
    return count;
}

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
/* A diagonal crossing of the 20 mm bar can sweep the array without seven
 * channels ever being black together. Reject separated strokes and gaps. */
static bool finish_swept(uint8_t mask, unsigned count, uint32_t now)
{
    if (count < 4u || line_mask_split(mask)) {
        finish_sweep.covered = 0;
        return false;
    }
    if (!finish_sweep.covered || now - finish_sweep.start_ms > FINISH_SWEEP_MS ||
        now - finish_sweep.last_ms > 2u * SAMPLE_MS || !(mask & finish_sweep.previous)) {
        finish_sweep.start_ms = now;
        finish_sweep.covered = 0;
        finish_sweep.crossed_center = false;
    }
    finish_sweep.last_ms = now;
    finish_sweep.previous = mask;
    finish_sweep.covered |= mask;
    if ((mask & 0x3cu) == 0x3cu) finish_sweep.crossed_center = true;
    return finish_sweep.covered == 0xffu && finish_sweep.crossed_center &&
           now - finish_sweep.start_ms >= FINISH_CONFIRM_MS;
}
#endif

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
    last_avoid_end_left_mm = 0;
    last_avoid_end_right_mm = 0;
    completed_bypasses = 0u;
    long_approach = false;
    realign.pending = realign.used = false;
    slow_handoff = false;
    finish_sweep.covered = 0u;
#endif
    last_encoder_ms = SysTick_Millis();
    drive_started_ms = last_control_ms;
    guide.sources = guide.handoffs = 0u;
    reset_guide_window();
    left_start_bar = false;
    normal_track_ms = 0u;
    finish_pending = false;
    finish_since_ms = 0u;
    all_black_pending = false;
    lift_pending = false;
    reset_track_smooth();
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

static void set_drive_pwm_pm(uint16_t left_pm, uint16_t right_pm)
{
    /* A SysTick fault must win even if it arrives just before the PWM update. */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (run_state == DRIVING) {
        apply_pwm((int16_t)left_pm, (int16_t)right_pm);
        last_left_percent = (uint8_t)((left_pm + 5u) / 10u);
        last_right_percent = (uint8_t)((right_pm + 5u) / 10u);
    }
    __set_PRIMASK(mask);
}

static void set_drive_pwm(uint8_t left, uint8_t right)
{
    set_drive_pwm_pm((uint16_t)((unsigned)left * 10u), (uint16_t)((unsigned)right * 10u));
}

static void begin_probe(uint8_t limit)
{
    uint8_t left = last_left_percent;
    uint8_t right = last_right_percent;
    const uint8_t peak = left > right ? left : right;
    if (peak == 0u) {
        left = limit;
        right = limit;
    } else if (peak > limit) {
        /* Reduce both requests together to keep turning toward the line. */
        left = (uint8_t)((unsigned)left * limit / peak);
        right = (uint8_t)((unsigned)right * limit / peak);
    }
    if (LINE_LOSS_WAIT_MS != 0) {
        /* The timed recovery takes over from the active corner. */
        corner = (CornerState){0};
    }
    reset_track_smooth();
    recovery_phase = RECOVERY_PROBE;
    probe_left_percent = left;
    probe_right_percent = right;
}

static void suspend_vision(uint32_t now)
{
    guide.allowed = false;
    vision = (VisionRecovery){0};
    vision_after_ms = now;
}

static void request_vision(uint32_t now, uint8_t limit)
{
    guide.allowed = true;
    VisionSnapshot snap;
    VisionUart_GetSnapshot(&snap);
    VisionRecovery_Step(&vision, &snap, now, vision_after_ms, limit);
}

static bool line_ready_to_track(uint32_t now, bool valid_line, uint8_t limit)
{
    bool repeated_loss = false;
#if PA6_AVOIDANCE
    /* Count only actual probing. A brief line crossing still gives gray
     * immediate priority, but cannot replenish the whole blind budget. */
    if (valid_line && recovery_phase == RECOVERY_IDLE &&
        line.status == LINE_FOLLOW_TRACKING && !line_mask_split(line.black_mask) &&
        black_count(line.black_mask) <= 3u && (line.black_mask & 0x3cu)) {
        if (stable_track_ms < STEADY_TRACK_MS) stable_track_ms += SAMPLE_MS;
        if (stable_track_ms >= STEADY_TRACK_MS) probe_total_ms = loss_count = 0u;
    } else {
        stable_track_ms = 0;
    }
    if (!valid_line && recovery_phase == RECOVERY_PROBE) {
        if (probe_total_ms < REPEATED_LOSS_MS) probe_total_ms += SAMPLE_MS;
        repeated_loss = loss_count >= 2 && probe_total_ms >= REPEATED_LOSS_MS;
    }
#endif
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
        guide_handoff();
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
#if PA6_AVOIDANCE
        if (loss_count < UINT8_MAX) ++loss_count;
#endif
        begin_probe(limit);
    } else if (wait_ms != 0u && recovery_phase == RECOVERY_PROBE && (repeated_loss || elapsed >= confirm_ms + probe_ms)) {
        recovery_phase = RECOVERY_WAIT;
        reset_track_smooth();
        reset_guide_window();
        suspend_vision(now);
        wait_since_ms = now;
        set_drive_pwm(0, 0);
    }
    if (recovery_phase == RECOVERY_PROBE) {
        /* A single loss keeps the full probe interval. */
        uint8_t peak = probe_left_percent > probe_right_percent ? probe_left_percent : probe_right_percent;
        if (peak > limit) {
            probe_left_percent = (uint8_t)(probe_left_percent * limit / peak);
            probe_right_percent = (uint8_t)(probe_right_percent * limit / peak);
        }
        set_drive_pwm(probe_left_percent, probe_right_percent);
    } else if (recovery_phase == RECOVERY_WAIT) {
        /* Only the remaining braked wait can be used for vision. A gray hit
         * suspends steering immediately while the second sample confirms it. */
        if (line.black_mask != 0u) {
            suspend_vision(now);
        } else {
            request_vision(now, speed_percent(SPD_PROBE));
        }
        /* Both entry paths use the same gray verification and sonar guards. */
#if PA6_AVOIDANCE
        if (vision.mode == VIS_STEER || vision.reason == GUIDE_WAIT) {
            avoidance.contact = (RescueContact){0};
            avoidance.phase = AVOID_RESCUE;
            avoidance.phase_ms = wait_since_ms;
            avoidance.cross.active = avoidance.cross.advancing = false;
            avoidance.cross.dark_samples = 0;
            avoidance.ordinary_search = true;
            avoidance.extended_search = true;
            avoidance.rescue_twice = avoidance.retries = 0;
            avoidance.rescue_start = wait_since_ms;
            avoidance.rescue_turn = avoidance.attempts = 0;
            avoidance.entry_left_mm = avoidance.rescue_left = avoidance.pose_left_mm;
            avoidance.entry_right_mm = avoidance.rescue_right = avoidance.pose_right_mm;
            avoidance.check = (RejoinCheck){0};
            avoidance.centered_frames = avoidance.contact_frames = 0;
            avoidance.rescue_exit = 0;
            recovery_phase = RECOVERY_IDLE;
            suspend_vision(now);
        }
#endif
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

/* CHECK and confirmation SCAN each require two fresh sequences. */
static void read_side(uint32_t now)
{
    VisionSnapshot f;
    VisionUart_GetSnapshot(&f);
    const VisionDecision *d = &f.latest;
    avoidance.visual_bypass = 0;
    avoidance.preset_confirmed = false;
    const bool preset = d->flags == VISION_PRESET && avoidance.phase == AVOID_CHECK;
    const uint8_t pin = (uint8_t)d->line_offset;
    const bool numbered = preset && pin >= 1u && pin <= 4u &&
        d->obs_side == (pin == 2u ? VISION_OBS_LEFT : VISION_OBS_RIGHT);
    avoidance.preset_pin = 0;
    if (!VisionUart_IsFresh(&f, now, 130) || now-f.last_rx_ms >= now-avoidance.phase_ms ||
        (!preset && d->flags != VISION_SIDE) || d->speed_hint || (!numbered && pin != VISION_UART_OFFSET_INVALID) ||
        (d->obs_side != VISION_OBS_LEFT && d->obs_side != VISION_OBS_RIGHT)) {
        search.side_confirmed = false;
        search.side_seen = 0;
        return;
    }
    if (search.side_pin != pin || search.side_source != d->flags || search.side_seen != d->obs_side ||
        now-search.side_ms > 130u || now-search.side_ms >= now-avoidance.phase_ms ||
        (uint8_t)(d->seq-search.side_seq) >= 128u) {
        search.side_confirmed = false;
        search.side_source = d->flags;
        search.side_pin = pin;
        search.side_seen = d->obs_side;
        search.side_seq = d->seq;
        search.side_ms = f.last_rx_ms;
    } else if (d->seq != search.side_seq) {
        search.side_confirmed = true;
        search.side_seq = d->seq;
        search.side_ms = f.last_rx_ms;
    }
    if (search.side_confirmed) {
        avoidance.visual_bypass = d->obs_side == VISION_OBS_LEFT ? 1 : -1;
        avoidance.preset_confirmed = preset;
        avoidance.preset_pin = numbered ? pin : 0u;
    }
}

/* The first angular target is a hard encoder limit. Repeated packets
 * cannot extend it. Require a brake and new frames before driving. */
static void pause_search(uint32_t now, GuideReason why)
{
    search.moving = false;
    search.direction = 0;
    search.settling = true;
    search.paused = now;
    search.pause_reason = why;
    suspend_vision(now);
    guide.allowed = true; /* permit fresh replanning frames, never reuse old motion */
    vision.reason = why;
}

static const char *gate_search(uint32_t now, int32_t left, int32_t right)
{
    if (avoidance.realigning && now-avoidance.rescue_start < 120u) {
        suspend_vision(now);
        vision.reason = GUIDE_SETTLE;
        return 0;
    }
    if (vision.reason == GUIDE_WAIT) avoidance.extended_search = true;
    if (!avoidance.realigning) {
        /* Rescue phase: lift all software gates (settle, sonar, chunk, pivot cap, drift).
         * Motor protection (AVOIDANCE_STALL, ENCODER_RATE, CONTROL_TIMEOUT, PWM cap) stays active. */
        search.settling = false;
        if (vision.mode != VIS_STEER) {
            search.direction = 0;
            search.moving = false;
            return 0;
        }
        avoidance.extended_search = true;
        const int8_t dir = vision.left > vision.right ? 1 : vision.left < vision.right ? -1 : 0;
        if (!search.moving) {
            search.moving = true;
            search.began = now;
            search.chunk_start = avoidance.rescue_twice;
            if (avoidance.attempts < UINT8_MAX) ++avoidance.attempts;
        }
        search.direction = vision.pivot ? dir : 0;
        search.last_l = left;
        search.last_r = right;
        return 0;
    }
    if (search.settling && now-search.paused < 100) {
        suspend_vision(now);
        guide.allowed = true;
        vision.reason = search.pause_reason;
        return 0;
    }
    search.settling = false;
    if (vision.mode != VIS_STEER) {
        search.direction = 0;
        search.moving = false;
        return 0;
    }
    avoidance.extended_search = true;
    const int8_t dir = vision.left > vision.right ? 1 : vision.left < vision.right ? -1 : 0;
    if (!rescue_permitted(&avoidance, dir, vision.pivot)) {
        const AvoidanceRange *front = &avoidance.ranges[PA6_SONAR_FRONT];
        const int bound = vision.pivot ? 180 : 231;
        pause_search(now, front->raw_mm < bound || front->mm < bound ||
            (!vision.pivot && front->blocked) ? GUIDE_FRONT :
            avoidance.ranges[0].raw_mm < avoidance.ranges[2].raw_mm ? GUIDE_LEFT : GUIDE_RIGHT);
        return 0;
    }
    if (search.moving && (now-search.began >= 4000 ||
        avoidance.rescue_twice-search.chunk_start >= 600 ||
        (vision.pivot ? dir : 0) != search.direction)) {
        pause_search(now, GUIDE_SETTLE);
        return 0;
    }
    const AvoidanceRange *front = &avoidance.ranges[PA6_SONAR_FRONT];
    if (vision.pivot && (front->raw_mm < 260 || front->mm < 260) &&
        (vision.left > 19 || vision.left < -19)) {
        vision.left = (int8_t)(19 * dir);
        vision.right = (int8_t)-vision.left;
    }
    if (!search.moving) {
        search.moving = true;
        search.began = now;
        search.chunk_start = avoidance.rescue_twice;
        if (avoidance.attempts < UINT8_MAX) ++avoidance.attempts;
        search.direction = vision.pivot ? dir : 0;
        const int target = vision.angle * dir * 513 / 100;
        search.remaining = (uint16_t)(target > 310 ? 310 : target);
        search.last_l = left;
        search.last_r = right;
        search.drift = 0;
    }
    if (!vision.pivot) return 0;
    const int32_t dl = left - search.last_l, dr = right - search.last_r;
    const int32_t turn = dir * (dl-dr);
    search.last_l = left;
    search.last_r = right;
    search.drift += dl+dr;
    if (turn < -4 || turn > 32 || search.drift > 240 || search.drift < -240) return "ENCODER";
    if (turn+6 >= search.remaining) pause_search(now, GUIDE_SETTLE);
    else if (turn>0) search.remaining -= (uint16_t)turn;
    return 0;
}

/* Once per run, after finish and obstacle checks. The request contains
 * no steering. Stop first, then require a new pair of pivot packets. */
static bool accept_realign(uint32_t now)
{
    VisionSnapshot f;
    VisionUart_GetSnapshot(&f);
    const VisionDecision *d = &f.latest;
    if (realign.used || !left_start_bar || avoidance.phase != AVOID_FOLLOW ||
        avoidance.missing || line.status != LINE_FOLLOW_TRACKING ||
        recovery_phase != RECOVERY_IDLE || now-drive_started_ms < 1500u ||
        (line.black_mask != 8 && line.black_mask != 16 && line.black_mask != 24 &&
         line.black_mask != 12 && line.black_mask != 48) ||
        !VisionUart_IsFresh(&f, now, 100) || d->flags != VISION_REALIGN ||
        d->line_offset != 127 || d->speed_hint || d->obs_side ||
        !rescue_permitted(&avoidance, -1, true) || !rescue_permitted(&avoidance, 1, true)) {
        realign.pending = false;
        return false;
    }
    const uint8_t delta = (uint8_t)(d->seq-realign.seq);
    if (!realign.pending || now-realign.at > 130) {
        realign.pending = true;
        realign.at = f.last_rx_ms;
        realign.seq = d->seq;
        return false;
    }
    if (!delta || delta >= 128 || f.last_rx_ms == realign.at) return false;
    realign.used = true;
    reset_guide_window();
    suspend_vision(now);
    reset_track_smooth();
    corner = (CornerState){0};
    avoidance.phase = AVOID_RESCUE;
    avoidance.contact = (RescueContact){0};
    avoidance.phase_ms = avoidance.rescue_start = now;
    avoidance.ordinary_search = avoidance.extended_search = avoidance.realigning = true;
    avoidance.left_origin = false;
    avoidance.rescue_twice = avoidance.retries = 0;
    avoidance.rescue_turn = avoidance.attempts = 0;
    avoidance.entry_left_mm = avoidance.rescue_left = avoidance.pose_left_mm;
    avoidance.entry_right_mm = avoidance.rescue_right = avoidance.pose_right_mm;
    avoidance.check = (RejoinCheck){0};
    avoidance.centered_frames = avoidance.contact_frames = 0;
    avoidance.rescue_exit = 0;
    set_drive_pwm(0,0);
    return true;
}

static bool avoidance_allows_track(uint32_t now, uint8_t raw, uint16_t *track_limit,
                                   bool *post_obs4_boost)
{
    *post_obs4_boost = false;
    check_encoders(now);
    if (run_state != DRIVING) {
        return false;
    }
    int32_t left, right;
    Encoder_GetCounts(&left, &right);
    const int32_t left_mm = travel_mm(left, start_left_counts, encoder_counts_left);
    const int32_t right_mm = travel_mm(right, start_right_counts, encoder_counts_right);
    if (!long_approach && avoidance.phase == AVOID_FOLLOW &&
        now - drive_started_ms >= FINISH_DISTANCE_ARM_MS &&
        left_mm >= FINISH_MIN_WHEEL_MM && right_mm >= FINISH_MIN_WHEEL_MM &&
        (int64_t)left_mm + right_mm >= 2 * FINISH_MEAN_MM) {
        long_approach = true;
    }
    if (avoidance.phase == AVOID_FOLLOW) {
        avoidance.pose_left_mm = left_mm;
        avoidance.pose_right_mm = right_mm;
    }
    /* Keep the finish approach and ordinary gray tracking out of this lease. */
    avoidance.cross.enabled = avoidance.phase == AVOID_RESCUE && avoidance.extended_search &&
        !avoidance.realigning && !long_approach && completed_bypasses < COURSE_BYPASSES &&
        !finish_pending && left_start_bar;
    avoidance.speed_word = speed_word;
    const AvoidancePhase previous_phase = avoidance.phase;
    if (previous_phase == AVOID_CHECK || previous_phase == AVOID_SCAN) read_side(now);
    AvoidanceCommand command = obstacle_avoidance_step(&avoidance, now, left_mm, right_mm, &line);
    if ((avoidance.phase == AVOID_RESCUE && previous_phase != AVOID_RESCUE && previous_phase != AVOID_VERIFY) ||
        (previous_phase == AVOID_FOLLOW && avoidance.phase != AVOID_FOLLOW)) {
        reset_guide_window();
    }
    if (previous_phase == AVOID_RESCUE ||
        (previous_phase == AVOID_VERIFY && avoidance.check.search == AVOID_RESCUE))
        search.turned = avoidance.rescue_turn;
    if (command.action == AVOID_REQUEST_VISION) {
        request_vision(now, avoidance.realigning ? 18u : REJOIN_RESCUE_PERCENT);
        if (avoidance.realigning && vision.mode == VIS_STEER && !vision.pivot) {
            pause_search(now, GUIDE_INVALID);
        }
        const char *fault = gate_search(now, left_mm, right_mm);
        if (fault) {
            avoidance.rescue_exit = fault;
            avoidance.fault = AVOID_LINE_TIMEOUT;
            avoidance.phase = AVOID_STOPPED;
            stop(AVOIDANCE_ERROR);
            return false;
        }
        if (avoidance.phase == AVOID_RESCUE && !avoidance.cross.active &&
            !avoidance.realigning && vision.mode == VIS_STEER && !line.black_mask) {
            avoidance.cross.advancing = !vision.pivot;
            if (!vision.pivot) avoidance.cross.last_drive_ms = now;
        }
        command = (AvoidanceCommand){
            .action = vision.mode == VIS_STEER ? AVOID_DRIVE : AVOID_BRAKE,
            .left_pwm = (int16_t)(10 * vision.left),
            .right_pwm = (int16_t)(10 * vision.right)
        };
    } else if (command.action == AVOID_DRIVE || command.action == AVOID_BRAKE) {
        suspend_vision(now);
        if (avoidance.missing || (avoidance.phase == AVOID_RESCUE &&
            line.black_mask && !rescue_permitted(&avoidance, 0, false))) vision.reason = GUIDE_BLOCKED;
        search.moving = false;
        search.direction = 0;
    }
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
        if (avoidance.phase != AVOID_CHECK && avoidance.phase != AVOID_SCAN) {
            last_left_percent = 0u;
            last_right_percent = 0u;
        }
        /* SysTick can stop the car immediately before this motor command. */
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (run_state == DRIVING) {
            apply_pwm(command.left_pwm, command.right_pwm);
        }
        __set_PRIMASK(mask);
        return false;
    }
    if (avoidance_had_control || command.action == AVOID_RESUME_TRACK) {
        if (command.action == AVOID_RESUME_TRACK && avoidance.check.search == AVOID_RESCUE)
            guide_handoff();
        if (command.action == AVOID_RESUME_TRACK && !avoidance.ordinary_search &&
            completed_bypasses < COURSE_BYPASSES)
            ++completed_bypasses;
        if (avoidance.ordinary_search) avoidance.post_bypass = false;
        avoidance.ordinary_search = avoidance.extended_search = false;
        finish_sweep.covered = 0u;
        Control_Init();
        last_avoid_end_ms = now;
        if (command.action == AVOID_RESUME_TRACK) {
            last_avoid_end_left_mm = left_mm;
            last_avoid_end_right_mm = right_mm;
            slow_handoff = true;
        }
        line = line_follow_step(&line_state, &config, raw, now);
        avoidance_had_control = false;
        avoidance_motion.left_direction = 0;
        avoidance_motion.right_direction = 0;
    }
    if (command.action == AVOID_LIMIT_TRACK) {
        *track_limit = command.track_pwm_limit;
    }
    /* Rearming obstacle detection must never cancel the slow handoff. */
    if (slow_handoff) {
        int64_t twice = (int64_t)left_mm - last_avoid_end_left_mm +
                        (int64_t)right_mm - last_avoid_end_right_mm;
        if (twice >= 2 * HANDOFF_SLOW_MM && now - last_avoid_end_ms >= HANDOFF_SLOW_MS) {
            slow_handoff = false;
        } else if (*track_limit > SLOW_TRACK_PWM) {
            *track_limit = SLOW_TRACK_PWM;
        }
    }
    /* Known track layout: continuous left bend right after the 4th bypass can boost until 900 mm. */
    if (!slow_handoff && completed_bypasses >= COURSE_BYPASSES && last_avoid_end_ms != 0u) {
        const int64_t twice = (int64_t)left_mm - last_avoid_end_left_mm +
                              (int64_t)right_mm - last_avoid_end_right_mm;
        if (twice >= 2 * HANDOFF_SLOW_MM && twice < 2 * POST_OBS4_BOOST_END_MM) {
            *post_obs4_boost = true;
        }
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

static float slew_float(float current, float target, float max_up, float max_down)
{
    if (target > current + max_up) {
        return current + max_up;
    }
    if (target < current - max_down) {
        return current - max_down;
    }
    return target;
}

static void clamp_track_pair(int32_t *left, int32_t *right, uint16_t track_limit)
{
    const int32_t cap = speed_pwm(speed_word, SPD_MAX);
    const int32_t limit = track_limit < cap ? (int32_t)track_limit : cap;
    if (*left < 0) *left = 0;
    else if (*left > cap) *left = cap;
    if (*right < 0) *right = 0;
    else if (*right > cap) *right = cap;
    const int32_t peak = *left > *right ? *left : *right;
    if (peak > limit && peak > 0) {
        *left = *left * limit / peak;
        *right = *right * limit / peak;
    }
}

/* Post-avoidance normal tracking only. Keeps line.error_mm raw for avoidance/corner. */
static void smooth_track_pwm(uint32_t now, uint16_t track_limit, bool boost_left_curve,
                             uint16_t *out_left, uint16_t *out_right)
{
    if (line.status != LINE_FOLLOW_TRACKING) {
        int32_t left = (int32_t)line.left_percent * 10;
        int32_t right = (int32_t)line.right_percent * 10;
        clamp_track_pair(&left, &right, track_limit);
        *out_left = (uint16_t)left;
        *out_right = (uint16_t)right;
        return;
    }

    float ctrl_error = line.error_mm;
    if (!line_mask_split(line.black_mask)) {
        const float abs_raw = ctrl_error < 0.0f ? -ctrl_error : ctrl_error;
        if ((line.black_mask & 0x18u) == 0x18u && abs_raw <= 6.0f) {
            ctrl_error = 0.0f;
        } else if (line.black_mask == 0x08u || line.black_mask == 0x10u) {
            ctrl_error *= 0.25f;
        }
    }

    float rate = 0.0f;
    if (track_smooth.has_error) {
        const uint32_t dt = now - track_smooth.last_ms;
        if (dt > 0u && dt <= 50u) {
            const float raw_rate =
                (ctrl_error - track_smooth.last_error_mm) * 1000.0f / (float)dt;
            const float alpha = (float)dt / (float)(TRACK_D_TAU_MS + dt);
            rate = track_smooth.filtered_rate +
                   alpha * (raw_rate - track_smooth.filtered_rate);
        }
    }
    track_smooth.has_error = true;
    track_smooth.last_error_mm = ctrl_error;
    track_smooth.filtered_rate = rate;
    track_smooth.last_ms = now;

    const float cruise_pm = (float)(boost_left_curve ? speed_percent(SPD_BOOST) : speed_percent(SPD_BASE)) * 10.0f;
    const float max_pm = (float)speed_percent(SPD_MAX) * 10.0f;
    const uint8_t curve_min_pct = (boost_left_curve && POST_OBS4_CURVE_MIN_PERCENT > speed_percent(SPD_CURVE))
        ? (uint8_t)POST_OBS4_CURVE_MIN_PERCENT
        : speed_percent(SPD_CURVE);
    const float curve_min_pm = (float)curve_min_pct * 10.0f;
    const float offset = ctrl_error < 0.0f ? -ctrl_error : ctrl_error;
    const float abs_rate = rate < 0.0f ? -rate : rate;
    float base_pm = cruise_pm;
    if (offset > (float)TRACK_PITCH_MM) {
        const float range = (float)(TRACK_EDGE_MM - TRACK_PITCH_MM);
        base_pm -= ((offset - (float)TRACK_PITCH_MM) / range) * (cruise_pm - curve_min_pm);
    }
    if (abs_rate > (float)TRACK_RATE_SLOW_START) {
        base_pm -= (abs_rate - (float)TRACK_RATE_SLOW_START) * 0.08f;
    }
    if (base_pm < curve_min_pm) {
        base_pm = curve_min_pm;
    }

    /* Scale steering by base_pm / stable_ref_base_pm so curve curvature (steering / base_pm)
     * stays mathematically invariant across all higher speed presets. */
    float ref_base_pm = (float)(TRACK_BASE_PERCENT * 10);
    if (offset > (float)TRACK_PITCH_MM) {
        const float range = (float)(TRACK_EDGE_MM - TRACK_PITCH_MM);
        ref_base_pm -= ((offset - (float)TRACK_PITCH_MM) / range) *
                       (float)((TRACK_BASE_PERCENT - CURVE_MIN_BASE_PERCENT) * 10);
    }
    if (ref_base_pm < (float)(CURVE_MIN_BASE_PERCENT * 10)) {
        ref_base_pm = (float)(CURVE_MIN_BASE_PERCENT * 10);
    }
    const float speed_scale = base_pm > ref_base_pm ? (base_pm / ref_base_pm) : 1.0f;
    const float d_limit = (float)TRACK_D_LIMIT_PM * speed_scale;
    float d_term = config.kd * 10.0f * speed_scale * rate;
    if (d_term > d_limit) {
        d_term = d_limit;
    } else if (d_term < -d_limit) {
        d_term = -d_limit;
    }
    const float p_scale = (boost_left_curve && ctrl_error < 0.0f) ? 1.15f : 1.0f;
    float steering = config.kp * 10.0f * p_scale * speed_scale * ctrl_error + d_term;
    const float headroom = max_pm - base_pm;
    const float steer_limit = base_pm < headroom ? base_pm : headroom;
    if (steering > steer_limit) {
        steering = steer_limit;
    } else if (steering < -steer_limit) {
        steering = -steer_limit;
    }

    /* Speed up outer-wheel curve turning by scaling both wheels together (constant v_in/v_out). */
    float raw_left = base_pm + steering;
    float raw_right = base_pm - steering;
    if (offset > (float)TRACK_PITCH_MM) {
        const float outer = raw_left > raw_right ? raw_left : raw_right;
        const float outer_cap = (float)track_limit < max_pm ? (float)track_limit : max_pm;
        if (outer > 0.0f && outer < outer_cap) {
            float ramp = (offset - (float)TRACK_PITCH_MM) / (float)(TRACK_EDGE_MM - TRACK_PITCH_MM);
            if (ramp > 1.0f) ramp = 1.0f;
            float boost = 1.0f + 0.15f * ramp;
            if (outer * boost > outer_cap) {
                boost = outer_cap / outer;
            }
            raw_left *= boost;
            raw_right *= boost;
        }
    }

    int32_t target_left = (int32_t)(raw_left + 0.5f);
    int32_t target_right = (int32_t)(raw_right + 0.5f);
    clamp_track_pair(&target_left, &target_right, track_limit);

    float out_base = 0.5f * (float)(target_left + target_right);
    float out_steer = 0.5f * (float)(target_left - target_right);
    if (track_smooth.has_output) {
        const float steer_step = (offset >= (float)TRACK_OUTER_ERR_MM
            ? (float)TRACK_OUTER_STEER_STEP_PM
            : (float)TRACK_STEER_STEP_PM) * speed_scale;
        out_base = slew_float(track_smooth.last_base_pm, out_base,
                              (float)TRACK_BASE_ACCEL_PM * speed_scale,
                              (float)TRACK_BASE_DECEL_PM * speed_scale);
        out_steer = slew_float(track_smooth.last_steer_pm, out_steer,
                               steer_step, steer_step);
    }

    int32_t left = (int32_t)(out_base + out_steer + 0.5f);
    int32_t right = (int32_t)(out_base - out_steer + 0.5f);
    clamp_track_pair(&left, &right, track_limit);

    track_smooth.has_output = true;
    track_smooth.last_base_pm = 0.5f * (float)(left + right);
    track_smooth.last_steer_pm = 0.5f * (float)(left - right);
    *out_left = (uint16_t)left;
    *out_right = (uint16_t)right;
}

static bool check_remote_estop(uint32_t now)
{
    VisionSnapshot f;
    VisionUart_GetSnapshot(&f);
    const VisionDecision *d = &f.latest;
    return VisionUart_IsFresh(&f, now, 250u) && d->flags == VISION_ESTOP &&
           d->speed_hint == 0u && d->obs_side == 0u &&
           d->line_offset == VISION_UART_OFFSET_INVALID;
}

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
    const bool estop = check_remote_estop(now);
    if (run_state == WAITING) {
        if (estop) {
            all_black_pending = false;
            return;
        }
        accept_speed(now);
        start_if_all_black(now);
        now = last_control_ms;
    }
    if (run_state != DRIVING) {
        return;
    }
    if (estop) {
        stop(ESTOP);
        return;
    }
    const bool lift_guard_active = (left_start_bar || now - drive_started_ms >= START_LAUNCH_MAX_MS) &&
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        (avoidance.phase != AVOID_FOLLOW || recovery_phase != RECOVERY_IDLE);
#else
        (recovery_phase != RECOVERY_IDLE);
#endif
    if (lift_guard_active && black_count(line.black_mask) >= 7u) {
        if (!lift_pending) {
            lift_pending = true;
            lift_since_ms = now;
        } else if (now - lift_since_ms >= LIFT_CONFIRM_MS) {
            stop(LIFTED);
            return;
        }
    } else {
        lift_pending = false;
    }
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    uint16_t track_limit = (uint16_t)speed_pwm(speed_word, SPD_MAX);
    bool post_obs4_boost = false;
    if (!avoidance_allows_track(now, raw, &track_limit, &post_obs4_boost)) {
        return;
    }
#endif
    if (!left_start_bar && line.black_mask != 0xFFu) {
        left_start_bar = true;
    }
    if (!left_start_bar && now - drive_started_ms < START_LAUNCH_MAX_MS) {
        ambiguous_pending = false;
        uint8_t launch = speed_percent(SPD_BASE);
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
    const unsigned width = black_count(line.black_mask);
    bool finish_ready = left_start_bar && now - drive_started_ms >= FINISH_ARM_AFTER_MS &&
                        normal_track_ms >= FINISH_TRACK_HISTORY_MS;
    bool bar = width >= 7u;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    const bool all_bypassed = completed_bypasses >= COURSE_BYPASSES;
    const bool final_leg = all_bypassed || long_approach;
    const unsigned guard = all_bypassed ? FINISH_FINAL_GUARD_MS : FINISH_POST_AVOID_MS;
    finish_ready = finish_ready && final_leg && (last_avoid_end_ms == 0u || now - last_avoid_end_ms >= guard);
    if (finish_ready) {
        if (!post_obs4_boost && track_limit > SLOW_TRACK_PWM) {
            track_limit = SLOW_TRACK_PWM;
        }
        if (finish_swept(line.black_mask, width, now)) {
            stop(FINISHED);
            return;
        }
        bar = bar || (width == 6u && !line_mask_split(line.black_mask));
    } else {
        finish_sweep.covered = 0u;
    }
#else
    finish_ready = finish_ready && recovery_phase == RECOVERY_IDLE;
#endif
    if (finish_ready && bar) {
        if (recovery_phase == RECOVERY_WAIT) {
            suspend_vision(now);
            set_drive_pwm(0u, 0u);
        }
        if (!finish_pending) {
            finish_pending = true;
            finish_since_ms = now;
        } else if (now - finish_since_ms >= FINISH_CONFIRM_MS) {
            stop(FINISHED);
            return;
        }
        corner.edge_samples = 0;
        corner.center_samples = 0;
        reacquire_samples = 0;
        ambiguous_pending = false;
#if !defined(PA6_AVOIDANCE) || !PA6_AVOIDANCE
        check_encoders(now);
#endif
        return;
    }
    finish_pending = false;
#if PA6_AVOIDANCE
    if (accept_realign(now)) return;
#endif
    const CornerDirection hint = wide_corner_hint(line.black_mask);
    const bool ambiguous = line.status == LINE_FOLLOW_AMBIGUOUS &&
        (hint == CORNER_NONE || (corner.direction != CORNER_NONE && corner.direction != hint));
#if PA6_AVOIDANCE
    if (ambiguous) stable_track_ms = 0;
#endif
    if (ambiguous && recovery_phase != RECOVERY_WAIT) {
        if (!ambiguous_pending) {
            ambiguous_pending = true;
            ambiguous_since_ms = now;
        } else if (now - ambiguous_since_ms >= AMBIGUOUS_CONFIRM_MS) {
            stop(LINE_AMBIGUOUS);
            return;
        }
        /* A wide mark is not a steering cue. Pause the blind probe. */
        if (recovery_phase == RECOVERY_PROBE) {
            set_drive_pwm(0, 0);
            if (now - white_since_ms >= LINE_LOSS_CONFIRM_MS + LINE_LOSS_PROBE_MS) {
                if (LINE_LOSS_WAIT_MS == 0) {
                    stop(LINE_LOST);
                } else {
                    recovery_phase = RECOVERY_WAIT;
                    reset_track_smooth();
                    reset_guide_window();
                    suspend_vision(now);
                    wait_since_ms = now;
                }
            }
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
    uint8_t probe_limit = speed_percent(SPD_PROBE);
#if PA6_AVOIDANCE
    if (track_limit < 10u * probe_limit) probe_limit = (uint8_t)(track_limit / 10u);
#endif
    if (!line_ready_to_track(now, line.black_mask != 0u && !ambiguous, probe_limit)) {
        return;
    }
    if (line.status == LINE_FOLLOW_TRACKING && normal_track_ms < FINISH_TRACK_HISTORY_MS) {
        normal_track_ms += SAMPLE_MS;
    }
    update_corner(now, hint);
    if (run_state != DRIVING) {
        return;
    }

    if (corner.direction != CORNER_NONE) {
        reset_track_smooth();
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        const uint8_t cfg_corner = speed_percent(SPD_CORNER);
        const uint8_t outer_percent = (post_obs4_boost && corner.direction == CORNER_LEFT &&
                                       POST_OBS4_CORNER_LEFT_PERCENT > cfg_corner)
            ? (uint8_t)POST_OBS4_CORNER_LEFT_PERCENT
            : cfg_corner;
#else
        const uint8_t outer_percent = speed_percent(SPD_CORNER);
#endif
        uint8_t left = corner.direction == CORNER_RIGHT ? outer_percent : 0u;
        uint8_t right = corner.direction == CORNER_LEFT ? outer_percent : 0u;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
        const uint8_t peak = left > right ? left : right;
        if ((unsigned)peak * 10u > track_limit) {
            left = (uint8_t)((unsigned)left * (track_limit / 10u) / peak);
            right = (uint8_t)((unsigned)right * (track_limit / 10u) / peak);
        }
#else
        check_encoders(now);
#endif
        set_drive_pwm(left, right);
        return;
    }

    uint16_t left_pm = 0u, right_pm = 0u;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    smooth_track_pwm(now, track_limit, post_obs4_boost, &left_pm, &right_pm);
#else
    check_encoders(now);
    smooth_track_pwm(now, (uint16_t)speed_pwm(speed_word, SPD_MAX), false, &left_pm, &right_pm);
#endif
    set_drive_pwm_pm(left_pm, right_pm);
}


ControlStatus Control_Status(void)
{
    const bool driving = run_state == DRIVING;
    const bool acting = driving && guide.allowed && vision.mode == VIS_STEER;
    return (ControlStatus){
        .speed_word = speed_word,
        .state = run_state, .direction = corner.direction, .recovery = recovery_phase,
        .vision = acting ? VIS_STEER : VIS_PASSIVE,
        .guide_allowed = driving && guide.allowed,
        .guide_reason = line.black_mask && vision.reason == GUIDE_IDLE ? GUIDE_GRAY : vision.reason,
        .guide_sources = guide.sources, .guide_handoffs = guide.handoffs,
        .pwm_left = driving ? guide.left : 0, .pwm_right = driving ? guide.right : 0,
        .guide_active = acting ? vision.source : 0u,
        .scan_mm = search.turned,
        .guide_left = acting ? vision.left : 0, .guide_right = acting ? vision.right : 0,
        .guide_seq = vision.seq,
        .black_mask = line.black_mask, .stopped_mask = stopped_black_mask,
        .line_status = line.status,
#if PA6_AVOIDANCE
        .avoid = &avoidance,
#endif
    };
}
