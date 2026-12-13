#include "control.h"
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
    CURVE_MIN_BASE_PERCENT = 20,
    CORNER_OUTER_PERCENT = 28,
    PROBE_PWM_PERCENT = 25,
    REJOIN_RESCUE_PERCENT = 22,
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
    FINISH_SWEEP_MS = 60,
    FINISH_APPROACH_PWM = 220,
    FINISH_CONFIRM_MS = 10,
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
static bool finish_pending;
static uint32_t finish_since_ms;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
static uint32_t last_avoid_end_ms;
static uint8_t completed_bypasses;
static bool long_approach;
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
static RecoveryPhase recovery_phase;
static VisionRecovery vision;
/* Diagnostic state only. No RDK input is used outside the existing gate. */
static struct {
    bool allowed, used_in_window;
    uint8_t sources, handoffs;
    int16_t left, right;
} guide;
typedef struct {
    uint16_t sweep, spin;
    int32_t last_l, last_r;
    int32_t drift;
    int8_t direction;
    bool rotating, acquired;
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
    completed_bypasses = 0u;
    long_approach = false;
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
        apply_pwm((int16_t)(left * 10), (int16_t)(right * 10));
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
    if (peak == 0u) {
        left = PROBE_PWM_PERCENT;
        right = PROBE_PWM_PERCENT;
    } else if (peak > PROBE_PWM_PERCENT) {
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
        begin_probe();
    } else if (wait_ms != 0u && recovery_phase == RECOVERY_PROBE && elapsed >= confirm_ms + probe_ms) {
        recovery_phase = RECOVERY_WAIT;
        reset_guide_window();
        suspend_vision(now);
        wait_since_ms = now;
        set_drive_pwm(0, 0);
    }
    if (recovery_phase == RECOVERY_PROBE) {
        /* Preserve the original blind probe even with a healthy camera. */
        set_drive_pwm(probe_left_percent, probe_right_percent);
    } else if (recovery_phase == RECOVERY_WAIT) {
        /* Only the remaining braked wait can be used for vision. A gray hit
         * suspends steering immediately while the second sample confirms it. */
        if (line.black_mask != 0u) {
            suspend_vision(now);
        } else {
            request_vision(now, PROBE_PWM_PERCENT);
        }
        if (vision.mode == VIS_STEER && vision.source != GUIDE_CAMERA) {
            /* Ordinary loss uses the same bounded, sonar-checked recovery
             * as post-bypass loss. Never pass negative PWM to set_drive_pwm. */
#if PA6_AVOIDANCE
            if (now - wait_since_ms >= 300u) {
                avoidance.phase = AVOID_RESCUE;
                avoidance.phase_ms = now;
                avoidance.ordinary_search = true;
                avoidance.extended_search = false;
                avoidance.entry_left_mm = avoidance.pose_left_mm;
                avoidance.entry_right_mm = avoidance.pose_right_mm;
                avoidance.check = (RejoinCheck){0};
                avoidance.centered_frames = avoidance.contact_frames = 0;
                recovery_phase = RECOVERY_IDLE;
            }
#endif
            suspend_vision(now);
            set_drive_pwm(0, 0);
        } else if (vision.mode == VIS_STEER) {
            set_drive_pwm((uint8_t)vision.left, (uint8_t)vision.right);
        } else {
            set_drive_pwm(0u, 0u);
        }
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

/* Independent of RDK timing. Never integrate signed average travel as
 * angular travel: an ideal differential pivot has zero mean displacement. */
static const char *search_fault(uint32_t now, int32_t left, int32_t right)
{
    if (search.rotating) {
        int64_t dl = (int64_t)left - search.last_l, dr = (int64_t)right - search.last_r;
        int64_t turn = dl - dr;
        if (turn < 0) turn = -turn;
        if (turn > 32 || dl + dr > 32 || dl + dr < -32) return "ENCODER";
        search.drift += (int32_t)(dl + dr);
        uint16_t *sum = search.direction ? &search.spin : &search.sweep;
        *sum = (uint16_t)(*sum + (unsigned)turn);
        search.last_l = left;
        search.last_r = right;
        /* 147 mm track, ~100 degrees cumulative local, ~356 full with
         * a small coast allowance. One budget per window, not per packet. */
        if (search.sweep >= 260 || search.spin >= 914 ||
            search.drift > 70 || search.drift < -70) return "SCAN_LIMIT";
    }
    if (avoidance.extended_search) {
        if (now - avoidance.phase_ms >= 11000u) return "TIME";
        for (unsigned i = 0; i < 3; i++) {
            const AvoidanceRange *r = &avoidance.ranges[i];
            if (!r->valid || r->blocked || now - r->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS ||
                r->raw_mm < 300 || r->mm < 300) return "CLEARANCE";
        }
    }
    return 0;
}

static void gate_search(uint32_t now, int32_t left, int32_t right)
{
    const bool pivot = vision.source == GUIDE_SPIN || vision.source == GUIDE_SWEEP;
    if (vision.mode != VIS_STEER) return;
    if (!pivot) {
        if (avoidance.extended_search) {
            if (vision.source != GUIDE_CAMERA) { suspend_vision(now); return; }
            search.acquired = true;
            search.rotating = false;
        }
        return;
    }
    const int8_t dir = vision.left > 0 ? 1 : -1;
    if (search.acquired || (search.direction && (vision.source != GUIDE_SPIN || dir != search.direction)) ||
        now - avoidance.phase_ms < (vision.source == GUIDE_SPIN ? 1100u : 500u)) {
        suspend_vision(now);
        return;
    }
    avoidance.extended_search = true;
    if (vision.source == GUIDE_SPIN) search.direction = dir;
    search.rotating = true;
    search.last_l = left;
    search.last_r = right;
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
    const AvoidancePhase previous_phase = avoidance.phase;
    const char *fault = previous_phase == AVOID_RESCUE ? search_fault(now, left_mm, right_mm) : 0;
    if (fault) {
        avoidance.rescue_exit = fault;
        avoidance.fault = AVOID_LINE_TIMEOUT;
        avoidance.phase = AVOID_STOPPED;
        stop(AVOIDANCE_ERROR);
        return false;
    }
    AvoidanceCommand command = obstacle_avoidance_step(&avoidance, now, left_mm, right_mm, &line);
    if ((avoidance.phase == AVOID_RESCUE && previous_phase != AVOID_RESCUE) ||
        (previous_phase == AVOID_FOLLOW && avoidance.phase != AVOID_FOLLOW)) {
        reset_guide_window();
    }
    if (command.action == AVOID_REQUEST_VISION) {
        request_vision(now, REJOIN_RESCUE_PERCENT);
        gate_search(now, left_mm, right_mm);
        if (avoidance.extended_search) {
            fault = vision.reason == GUIDE_STALE ? "LINK" : search_fault(now, left_mm, right_mm);
        }
        if (fault) {
            avoidance.rescue_exit = fault;
            avoidance.fault = AVOID_LINE_TIMEOUT;
            avoidance.phase = AVOID_STOPPED;
            stop(AVOIDANCE_ERROR);
            return false;
        }
        command = (AvoidanceCommand){
            .action = vision.mode == VIS_STEER ? AVOID_DRIVE : AVOID_BRAKE,
            .left_pwm = (int16_t)(10 * vision.left),
            .right_pwm = (int16_t)(10 * vision.right)
        };
    } else if (command.action == AVOID_DRIVE || command.action == AVOID_BRAKE) {
        suspend_vision(now);
        if (avoidance.missing) vision.reason = GUIDE_BLOCKED;
        if (avoidance.phase == AVOID_RESCUE && line.black_mask && avoidance.extended_search) {
            search.acquired = true;
            search.rotating = false;
        }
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
    const unsigned width = black_count(line.black_mask);
    bool finish_ready = left_start_bar && now - drive_started_ms >= FINISH_ARM_AFTER_MS &&
                        normal_track_ms >= FINISH_TRACK_HISTORY_MS;
    bool bar = width >= 7u;
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    const bool all_bypassed = completed_bypasses >= COURSE_BYPASSES;
    const bool final_leg = all_bypassed || long_approach;
    const unsigned guard = all_bypassed ? FINISH_FINAL_GUARD_MS : FINISH_POST_AVOID_MS;
    finish_ready = finish_ready && (last_avoid_end_ms == 0u || now - last_avoid_end_ms >= guard) &&
                   (recovery_phase == RECOVERY_IDLE || final_leg);
    if (final_leg && finish_ready) {
        if (track_limit > FINISH_APPROACH_PWM) track_limit = FINISH_APPROACH_PWM;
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
        /* A wide mark is not a steering cue. Pause the blind probe. */
        if (recovery_phase == RECOVERY_PROBE) {
            set_drive_pwm(0, 0);
            if (now - white_since_ms >= LINE_LOSS_CONFIRM_MS + LINE_LOSS_PROBE_MS) {
                if (LINE_LOSS_WAIT_MS == 0) {
                    stop(LINE_LOST);
                } else {
                    recovery_phase = RECOVERY_WAIT;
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
    const bool driving = run_state == DRIVING;
    const bool acting = driving && guide.allowed && vision.mode == VIS_STEER;
    return (ControlStatus){
        .state = run_state, .direction = corner.direction, .recovery = recovery_phase,
        .vision = acting ? VIS_STEER : VIS_PASSIVE,
        .guide_allowed = driving && guide.allowed,
        .guide_reason = line.black_mask && vision.reason == GUIDE_IDLE ? GUIDE_GRAY : vision.reason,
        .guide_sources = guide.sources, .guide_handoffs = guide.handoffs,
        .pwm_left = driving ? guide.left : 0, .pwm_right = driving ? guide.right : 0,
        .guide_active = acting ? vision.source : 0u,
        .scan_mm = search.direction ? search.spin : search.sweep,
        .guide_left = acting ? vision.left : 0, .guide_right = acting ? vision.right : 0,
        .guide_seq = vision.seq,
        .black_mask = line.black_mask, .stopped_mask = stopped_black_mask,
        .line_status = line.status,
#if PA6_AVOIDANCE
        .avoid = &avoidance,
#endif
    };
}
