#include "obstacle_avoidance.h"

/* NewCarLine 12L.21 LOW_PWM_MOTORS, adapted to R08-FT. Distances are mm.
 * A positive left-minus-right wheel difference turns the car to the right. */
enum {
    FRONT_TRIGGER_MM = 230, SIDE_TRIGGER_MM = 160,
    FRONT_IMMEDIATE_MM = 200, SIDE_IMMEDIATE_MM = 145,
    FRONT_SLOW_MM = 380, SIDE_SLOW_MM = 300,
    RELEASE_MARGIN_MM = 45, CONFIRM_READINGS = 2,
    HARD_CONTACT_MM = 50, EMERGENCY_MM = 95,
    DRIVE_FRONT_CLEARANCE_MM = 160, DRIVE_OUTER_CLEARANCE_MM = 130,
    CLOSE_HOLD_MM = 140, CLOSE_HOLD_MS = 450,
    SENSOR_TIMEOUT_MS = 1500, NO_SPACE_MS = 2100, SAMPLE_GAP_MS = 10,
    AVOID_PWM_MAX = 340,
    PIVOT_PWM = 280, PASS_PWM = 230, SEEK_PWM = 180,
    HEADING_GAIN = 6, HEADING_LIMIT = 65,
    OUT_YAW_MM = WHEEL_TRACK_MM * 733 / 1000,    /* 42 degrees */
    MAX_OUT_YAW_MM = WHEEL_TRACK_MM * 1222 / 1000,
    IN_YAW_MM = WHEEL_TRACK_MM * 1222 / 1000,    /* 70 degrees inward from the original line */
    TURN_OUT_CLEAR_MM = 195, TURN_TIMEOUT_MS = 2500,
    MIN_PASS_MM = 90, PASS_MM = 160,
    ARC_RADIUS_MM = 205, ARC_GUARD_MM = 160, ARC_GUARD_MAX_MS = 300,
    OBLIQUE_YAW_MM = WHEEL_TRACK_MM * 560 / 1000,
    LOCK_YAW_MM = WHEEL_TRACK_MM * 400 / 1000,
    BEND_AFTER_MM = 140, BEND_YAW_MM = WHEEL_TRACK_MM * 2400 / 1000,
    REJOIN_ARM_MS = 150, SEEK_TIMEOUT_MS = 2500, SEEK_LIMIT_MM = 550,
    TRAVEL_TIMEOUT_MS = 9000, BYPASS_TIMEOUT_MS = 20000,
    LEAVE_FRAMES = 3, REJOIN_FRAMES = 3, CENTER_MIN_MS = 20,
    TEXT_BLANK_MS = 45, ALIGN_LOST_AFTER_MM = 12, ALIGN_ADVANCE_MM = 76,
    ALIGN_BEND_ADVANCE_MM = 16, ALIGN_PIVOT_AFTER_MM = 45,
    PERP_LOCK_MM = WHEEL_TRACK_MM * 722 / 1000,      /* ~41 degrees */
    PERP_BEND_LOCK_MM = WHEEL_TRACK_MM * 600 / 1000, /* ~34 degrees */
    PERP_PIVOT_MM = WHEEL_TRACK_MM * 785 / 1000, /* 45 degrees */
    PERP_CIRCLE_MM = WHEEL_TRACK_MM * 6283 / 1000,
    PERP_RADIUS_MM = 190, PERP_MIN_MS = 150, PERP_ATTEMPTS = 2,
    CREEP_MM = 40,
    BEND_MAX_YAW_MM = WHEEL_TRACK_MM * 2530 / 1000, /* ~145 degrees */
    BEND_TIMEOUT_MS = 1800, BEND_CONFIRM_FRAMES = 3,
    SHALLOW_CONTACT_MM = 52,
    VERIFY_PWM = 180, VERIFY_DISTANCE_MM = 30, VERIFY_GAP_MM = 5,
    VERIFY_GAP_MS = 80, VERIFY_COVERAGE_PERCENT = 85, VERIFY_TIMEOUT_MS = 2000,
    VERIFY_STEP_MAX_MM = 10,
    COOLDOWN_MS = 500, REARM_MM = 120
};

static const float VERIFY_JUMP_MM = 30.0f; /* 2.5 sensor pitches. */
static const AvoidanceCommand brake = { .action = AVOID_BRAKE };
static const AvoidanceCommand follow = { .action = AVOID_USE_TRACK };
static const AvoidanceCommand slow = {
    .action = AVOID_LIMIT_TRACK, .track_pwm_limit = FOLLOW_LIMIT_PWM
};

void obstacle_avoidance_reset(ObstacleAvoidance *avoidance)
{
    *avoidance = (ObstacleAvoidance){0};
}

static uint16_t trigger_distance(unsigned sensor)
{
    return sensor == PA6_SONAR_FRONT ? FRONT_TRIGGER_MM : SIDE_TRIGGER_MM;
}

static uint16_t min_u16(uint16_t a, uint16_t b)
{
    return a < b ? a : b;
}

static uint16_t median3_u16(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) {
        const uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        const uint16_t t = b;
        b = c;
        c = t;
    }
    return a > b ? a : b;
}

static uint16_t effective_range_mm(const AvoidanceRange *range)
{
    return min_u16(range->raw_mm, range->mm);
}

static uint16_t recent_close_mm(const AvoidanceRange *range, uint32_t now)
{
    return range->close_mm != 0u && now - range->close_sample_ms < CLOSE_HOLD_MS
               ? range->close_mm : UINT16_MAX;
}

static void reset_range_filters(ObstacleAvoidance *avoidance)
{
    for (unsigned i = 0u; i < sizeof avoidance->ranges / sizeof avoidance->ranges[0]; ++i) {
        avoidance->ranges[i].history_count = 0u;
        avoidance->ranges[i].history_idx = 0u;
    }
}

void obstacle_avoidance_record(ObstacleAvoidance *avoidance, const Pa6SonarReading *reading)
{
    const unsigned sensor = (unsigned)reading->sensor;
    if (sensor >= sizeof avoidance->ranges / sizeof avoidance->ranges[0]) {
        return;
    }

    AvoidanceRange *range = &avoidance->ranges[sensor];
    const uint32_t interval = reading->sample_ms - range->sample_ms;
    if (range->seen && (interval == 0u || interval > UINT32_MAX / 2u)) {
        return;
    }
    if (interval > AVOIDANCE_RANGE_MAX_AGE_MS) {
        range->near_count = 0;
        range->clear_count = 0;
        range->history_count = 0;
        range->history_idx = 0;
    }
    range->sample_ms = reading->sample_ms;
    range->seen = true;
    range->valid = reading->status == PA6_SONAR_CLEAR ||
                   (reading->status == PA6_SONAR_ECHO && reading->mm != 0u);
    const uint16_t raw_mm = reading->status == PA6_SONAR_CLEAR ? UINT16_MAX : reading->mm;

    const uint16_t trigger = trigger_distance(sensor);
    if (!range->valid) {
        range->mm = 0u;
        range->raw_mm = 0u;
        range->near_count = 0;
        range->clear_count = 0;
        range->history_count = 0;
        range->history_idx = 0;
        return;
    }

    range->raw_mm = raw_mm;
    if (raw_mm <= CLOSE_HOLD_MM) {
        range->close_mm = raw_mm;
        range->close_sample_ms = reading->sample_ms;
    }
    range->history[range->history_idx] = raw_mm;
    range->history_idx = (uint8_t)((range->history_idx + 1u) % 3u);
    if (range->history_count < 3u) {
        ++range->history_count;
        range->mm = raw_mm;
    } else {
        range->mm = median3_u16(range->history[0], range->history[1], range->history[2]);
    }

    /* Count distinct raw echoes so the median cannot delay confirmation. */
    if (raw_mm <= trigger) {
        range->clear_count = 0;
        if (range->near_count < CONFIRM_READINGS) ++range->near_count;
    } else {
        range->near_count = 0;
        if (raw_mm <= trigger + RELEASE_MARGIN_MM) {
            range->clear_count = 0;
        } else if (range->clear_count < CONFIRM_READINGS) {
            ++range->clear_count;
        }
    }
}

static bool ranges_ready(const ObstacleAvoidance *avoidance, uint32_t now)
{
    for (unsigned i = 0; i < sizeof avoidance->ranges / sizeof avoidance->ranges[0]; ++i) {
        const AvoidanceRange *range = &avoidance->ranges[i];
        if (!range->valid || now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS) {
            return false;
        }
    }
    return true;
}

static void reset_capture(ObstacleAvoidance *a)
{
    a->bend_frames = a->wide_frames = a->centered_frames = a->contact_frames = 0u;
    a->saw_center = false;
}

static AvoidanceCommand enter(ObstacleAvoidance *avoidance, AvoidancePhase phase, uint32_t now,
                              int32_t left_mm, int32_t right_mm)
{
    avoidance->phase = phase;
    reset_capture(avoidance);
    avoidance->phase_ms = now;
    avoidance->entry_left_mm = left_mm;
    avoidance->entry_right_mm = right_mm;
    if (phase == AVOID_FOLLOW) {
        for (unsigned i = 0; i < 3; ++i) {
            avoidance->ranges[i].near_count = 0u;
            avoidance->ranges[i].clear_count = 0u;
        }
    }
    return brake;
}

static AvoidanceCommand stop(ObstacleAvoidance *avoidance, AvoidanceFault fault)
{
    avoidance->phase = AVOID_STOPPED;
    avoidance->fault = fault;
    return brake;
}

static AvoidanceCommand drive(int16_t left_pwm, int16_t right_pwm)
{
    return (AvoidanceCommand){ .action = AVOID_DRIVE, .left_pwm = left_pwm, .right_pwm = right_pwm };
}

static int16_t clamp_pwm(int32_t value)
{
    if (value > AVOID_PWM_MAX) {
        return AVOID_PWM_MAX;
    }
    if (value < 0) {
        return 0;
    }
    return (int16_t)value;
}

static AvoidanceCommand hold_heading(int16_t pwm, int64_t error_mm, int16_t correction_limit)
{
    int64_t correction = HEADING_GAIN * error_mm;
    if (correction > correction_limit) {
        correction = correction_limit;
    } else if (correction < -correction_limit) {
        correction = -correction_limit;
    }
    return drive(clamp_pwm((int32_t)pwm + (int32_t)correction),
                 clamp_pwm((int32_t)pwm - (int32_t)correction));
}

static AvoidanceCommand pivot(int side)
{
    return side < 0 ? drive(0, PIVOT_PWM) : drive(PIVOT_PWM, 0);
}

/* The inner wheel remains forward on arcs. Correct the wheel-speed split with
 * encoder distance so that a faster motor cannot flatten or tighten the arc. */
static AvoidanceCommand arc(int side, int radius, int64_t travel_twice, int64_t yaw)
{
    const int64_t target = travel_twice * WHEEL_TRACK_MM / (2 * radius);
    int64_t split = PASS_PWM * WHEEL_TRACK_MM / (2 * radius) +
                    (target - side * yaw) * HEADING_GAIN;
    if (split < 25) split = 25;
    if (split > AVOID_PWM_MAX - PASS_PWM) split = AVOID_PWM_MAX - PASS_PWM;
    const int16_t delta = (int16_t)(side * split);
    return drive((int16_t)(PASS_PWM + delta), (int16_t)(PASS_PWM - delta));
}

/* Twice the axle distance preserves half-millimetre encoder steps. */
static int64_t travel_twice(const ObstacleAvoidance *a, int32_t left, int32_t right)
{
    return (int64_t)left - a->entry_left_mm + (int64_t)right - a->entry_right_mm;
}

static int64_t turn(const ObstacleAvoidance *a, int32_t left, int32_t right)
{
    return (int64_t)left - a->entry_left_mm - ((int64_t)right - a->entry_right_mm);
}

static AvoidanceCommand wait_for_space(ObstacleAvoidance *a, uint32_t now)
{
    if (!a->blocked_wait) {
        a->blocked_wait = true;
        a->blocked_ms = now;
    }
    if (now - a->blocked_ms >= NO_SPACE_MS) return stop(a, AVOID_NO_SPACE);
    reset_capture(a);
    return brake;
}

/* Only fresh echoes vote. Median/short-term holds are for protection, never
 * extra votes for the same object. */
static bool near_obstacle(const AvoidanceRange *r, unsigned sensor)
{
    const unsigned urgent = sensor == PA6_SONAR_FRONT ? FRONT_IMMEDIATE_MM : SIDE_IMMEDIATE_MM;
    return r->near_count >= CONFIRM_READINGS || r->raw_mm <= urgent;
}

static int8_t select_side(const ObstacleAvoidance *a)
{
    const AvoidanceRange *r = a->ranges;
    const bool left = near_obstacle(&r[PA6_SONAR_LEFT], PA6_SONAR_LEFT);
    const bool front = near_obstacle(&r[PA6_SONAR_FRONT], PA6_SONAR_FRONT);
    const bool right = near_obstacle(&r[PA6_SONAR_RIGHT], PA6_SONAR_RIGHT);
    if (!left && !front && !right) return 0;
    if (a->obstacle_count == 0u) return -1;
    if (a->obstacle_count == 2u) return 1;
    if (front) return -1;
    if (left && right) return r[PA6_SONAR_LEFT].raw_mm <= r[PA6_SONAR_RIGHT].raw_mm ? 1 : -1;
    return left ? 1 : -1;
}

static void begin_avoid(ObstacleAvoidance *a, int8_t side, uint32_t now, int32_t left, int32_t right)
{
    if (a->obstacle_count < UINT16_MAX) ++a->obstacle_count;
    a->side = side;
    a->bypass_ms = now;
    a->entry_yaw_mm = (int64_t)left - right;
    a->guard_ms = 0u;
    a->guard_twice = 0;
    a->guarding = false;
    a->attempts = 0u;
    a->left_line = false;
    a->blocked_wait = false;
    a->white_frames = 0u;
    a->check = (RejoinCheck){0};
    reset_range_filters(a);
    (void)enter(a, AVOID_TURN_OUT, now, left, right);
}

/* Require two new clear readings on all three channels after successful
 * verification. A lingering side echo or an interrupted search is not #N+1. */
static bool rearmed(const ObstacleAvoidance *a, uint32_t now, int32_t left, int32_t right)
{
    if (now - a->phase_ms < COOLDOWN_MS || travel_twice(a, left, right) < 2 * REARM_MM)
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (a->ranges[i].clear_count < CONFIRM_READINGS) return false;
    return true;
}

static unsigned count_black_channels(uint8_t mask)
{
    unsigned count = 0u;
    for (unsigned ch = 0u; ch < 8u; ++ch) {
        if ((mask & (1u << ch)) != 0u) {
            ++count;
        }
    }
    return count;
}

/* Split characters blank all locks for 45 ms. A single internal probe is
 * possible on this bar, so require time as well as three distinct frames. */
static bool stripe_lock(ObstacleAvoidance *a, const LineFollowResult *line, uint32_t now)
{
    const float change = line->error_mm - a->check.previous_mm;
    if (a->check.blanked || line->status != LINE_FOLLOW_TRACKING ||
        count_black_channels(line->black_mask) > 3u || !(line->black_mask & 0x3cu) ||
        line->error_mm < -18.0f || line->error_mm > 18.0f) {
        a->centered_frames = 0u;
        return false;
    }
    if (!a->centered_frames || change < -VERIFY_JUMP_MM || change > VERIFY_JUMP_MM) {
        a->centered_frames = 0u;
        a->check.center_ms = now;
    }
    a->check.previous_mm = line->error_mm;
    if (a->centered_frames < REJOIN_FRAMES) ++a->centered_frames;
    return now - a->check.center_ms >= CENTER_MIN_MS && a->centered_frames >= REJOIN_FRAMES;
}

static bool perpendicular(ObstacleAvoidance *a, unsigned count)
{
    if (a->check.blanked || count < 4u) {
        a->wide_frames = 0u;
        return false;
    }
    return count >= 6u || ++a->wide_frames >= 2u;
}

static void remember_search(ObstacleAvoidance *a)
{
    a->check.search = a->phase;
    a->check.search_ms = a->phase_ms;
    a->check.search_left = a->entry_left_mm;
    a->check.search_right = a->entry_right_mm;
}

static AvoidanceCommand resume_search(ObstacleAvoidance *a, uint32_t now)
{
    /* Do not reset the search clock, distance budget, bypass side or target yaw. */
    a->phase = a->check.search;
    a->phase_ms = a->check.search_ms;
    a->entry_left_mm = a->check.search_left;
    a->entry_right_mm = a->check.search_right;
    reset_capture(a);
    a->check.blanked = true;
    a->check.noise_ms = now;
    return brake;
}

static AvoidanceCommand begin_verify(ObstacleAvoidance *a, const LineFollowResult *line,
                                     uint32_t now, int32_t left, int32_t right)
{
    if (a->phase != AVOID_ALIGN && a->phase != AVOID_BEND) remember_search(a);
    RejoinCheck *c = &a->check;
    c->gap = false;
    c->gap_twice = c->missed_twice = c->travel_twice = 0u;
    c->start_left = left;
    c->start_right = right;
    c->previous_mm = line->error_mm;
    return enter(a, AVOID_VERIFY, now, left, right);
}

/* A continuous stripe moving from the middle to an edge can be the next
 * bend. Do not let the old bypass yaw decide which way to steer here. */
static int8_t bend_hint(const LineFollowResult *line)
{
    const uint8_t mask = line->black_mask;
    if (!mask || line_mask_split(mask)) return 0;
    if (mask == 0x1fu || mask == 0x3fu) return -1;
    if (mask == 0xf8u || mask == 0xfcu) return 1;
    if (line->status != LINE_FOLLOW_TRACKING) return 0;
    return line->error_mm <= -24.0f ? -1 : line->error_mm >= 24.0f ? 1 : 0;
}

static bool bend_confirmed(ObstacleAvoidance *a, const LineFollowResult *line)
{
    int8_t dir = bend_hint(line);
    if (a->phase == AVOID_VERIFY) {
        /* A four-probe stripe sliding back towards the middle should
         * continue across the bar before we commit to the next turn. */
        if (line->black_mask == 0x1eu && a->check.previous_mm >= -12.0f) dir = -1;
        if (line->black_mask == 0x78u && a->check.previous_mm <= 12.0f) dir = 1;
    }
    if (!dir || dir != a->bend_dir) a->bend_frames = 0u;
    a->bend_dir = dir;
    return dir && ++a->bend_frames >= BEND_CONFIRM_FRAMES;
}

static bool bend_blocked(const ObstacleAvoidance *a, uint32_t now)
{
    const unsigned sensor = a->bend_dir < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    return effective_range_mm(&a->ranges[sensor]) <= DRIVE_OUTER_CLEARANCE_MM ||
           recent_close_mm(&a->ranges[sensor], now) <= EMERGENCY_MM;
}

static AvoidanceCommand begin_bend(ObstacleAvoidance *a, uint32_t now, int32_t left, int32_t right)
{
    if (a->phase != AVOID_VERIFY && a->phase != AVOID_ALIGN) remember_search(a);
    (void)enter(a, AVOID_BEND, now, left, right);
    if (bend_blocked(a, now)) return wait_for_space(a, now);
    return pivot(a->bend_dir);
}

static AvoidanceCommand bend_step(ObstacleAvoidance *a, const LineFollowResult *line, uint32_t now,
                                  int32_t left, int32_t right)
{
    if (now - a->phase_ms >= BEND_TIMEOUT_MS || now - a->check.search_ms >= TRAVEL_TIMEOUT_MS ||
        a->bend_dir * turn(a, left, right) >= BEND_MAX_YAW_MM)
        return stop(a, AVOID_LINE_TIMEOUT);
    if (line->error_mm < -12.0f || line->error_mm > 12.0f)
        a->centered_frames = 0u;
    else if (stripe_lock(a, line, now))
        return begin_verify(a, line, now, left, right);
    return pivot(a->bend_dir);
}

/* Measure twice the signed forward distance so half-mm steps survive rounding.
 * A short gap is charged by distance. A pivot, rewind or telemetry discontinuity
 * must never contribute a successful observation. */
static AvoidanceCommand verify_stripe(ObstacleAvoidance *a, const LineFollowResult *line,
                                      uint32_t now, int32_t left, int32_t right)
{
    RejoinCheck *c = &a->check;
    const int64_t dl = (int64_t)left - a->pose_left_mm;
    const int64_t dr = (int64_t)right - a->pose_right_mm;
    a->pose_left_mm = left;
    a->pose_right_mm = right;
    const unsigned outer = a->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    const unsigned inner = a->side < 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
    if (now - a->phase_ms >= VERIFY_TIMEOUT_MS || now - c->search_ms >= TRAVEL_TIMEOUT_MS)
        return stop(a, AVOID_LINE_TIMEOUT);
    if (effective_range_mm(&a->ranges[PA6_SONAR_FRONT]) <= DRIVE_FRONT_CLEARANCE_MM ||
        effective_range_mm(&a->ranges[outer]) <= DRIVE_OUTER_CLEARANCE_MM ||
        effective_range_mm(&a->ranges[inner]) <= HARD_CONTACT_MM ||
        dl < 0 || dr < 0 || dl > VERIFY_STEP_MAX_MM || dr > VERIFY_STEP_MAX_MM)
        return resume_search(a, now);

    const uint16_t step = (uint16_t)(dl + dr);
    c->travel_twice = (uint16_t)(c->travel_twice + step);
    const float change = line->error_mm - c->previous_mm;
    if (line_mask_split(line->black_mask) || (line->status == LINE_FOLLOW_TRACKING &&
        (change < -VERIFY_JUMP_MM || change > VERIFY_JUMP_MM)))
        return resume_search(a, now);
    if (bend_confirmed(a, line)) return begin_bend(a, now, left, right);
    if (a->bend_frames) {
        /* Pause while the edge is unconfirmed. Do not credit a wide mark
         * or coasting during this pause as verified narrow-line travel. */
        c->missed_twice = (uint16_t)(c->missed_twice + step);
        if (line->status == LINE_FOLLOW_TRACKING) c->previous_mm = line->error_mm;
        return brake;
    }
    /* Crossing a bend obliquely may cover four or five central probes for a
     * few frames. Charge it to the same gap budget and never lock on it. */
    if (!line->black_mask || count_black_channels(line->black_mask) == 4u ||
        line->black_mask == 0x3eu || line->black_mask == 0x7cu) {
        if (!c->gap) {
            c->gap = true;
            c->gap_ms = now;
        }
        c->gap_twice = (uint16_t)(c->gap_twice + step);
        c->missed_twice = (uint16_t)(c->missed_twice + step);
        if (c->gap_twice > 2 * VERIFY_GAP_MM || now - c->gap_ms >= VERIFY_GAP_MS)
            return resume_search(a, now);
        return drive(VERIFY_PWM, VERIFY_PWM);
    }
    c->gap = false;
    c->gap_twice = 0u;
    if (line->status != LINE_FOLLOW_TRACKING || count_black_channels(line->black_mask) > 3u)
        return resume_search(a, now);
    c->previous_mm = line->error_mm;
    if (c->travel_twice >= 2 * VERIFY_DISTANCE_MM) {
        if ((c->travel_twice - c->missed_twice) * 100 < c->travel_twice * VERIFY_COVERAGE_PERCENT ||
            (int64_t)left - c->start_left < VERIFY_DISTANCE_MM / 2 ||
            (int64_t)right - c->start_right < VERIFY_DISTANCE_MM / 2 ||
            line->error_mm < -18.0f || line->error_mm > 18.0f)
            return resume_search(a, now);
        (void)enter(a, AVOID_FOLLOW, now, left, right);
        a->post_bypass = true;
        return (AvoidanceCommand){ .action = AVOID_RESUME_TRACK, .track_pwm_limit = FOLLOW_LIMIT_PWM };
    }
    const int16_t turn = (int16_t)(line->error_mm * 4.0f);
    return drive((int16_t)(VERIFY_PWM + (turn < 0 ? turn : 0)),
                 (int16_t)(VERIFY_PWM - (turn > 0 ? turn : 0)));
}

/* PERP_RETRY turns in the original bypass direction. Never lock on a
 * wide band. A failed VERIFY returns to the remaining part of this sweep. */
static AvoidanceCommand retry_step(ObstacleAvoidance *a, const LineFollowResult *line,
                                    uint32_t now, int32_t left, int32_t right)
{
    const int64_t yaw = turn(a, left, right);
    const int64_t distance = travel_twice(a, left, right);
    if (a->phase == AVOID_CREEP) {
        if (distance < 2 * CREEP_MM)
            return hold_heading(SEEK_PWM, -yaw, HEADING_LIMIT);
        (void)enter(a, AVOID_PERP_RETRY, now, left, right);
        return pivot(a->side);
    }
    const int64_t inward = -a->side * ((int64_t)left - right - a->entry_yaw_mm);
    /* On a bend the original track heading no longer estimates the tangent.
     * Permit a narrow lock earlier in the pivot there. */
    const int lock_turn = inward > IN_YAW_MM ? PERP_BEND_LOCK_MM : PERP_LOCK_MM;
    if (a->check.blanked || !line->black_mask || line->black_mask == 0xffu) a->saw_center = false;
    else if (line->status == LINE_FOLLOW_TRACKING &&
        line->error_mm >= -18.0f && line->error_mm <= 18.0f)
        a->saw_center = true;
    if (!a->saw_center) a->bend_frames = 0u;
    if (a->saw_center && bend_confirmed(a, line))
        return begin_bend(a, now, left, right);
    if (now - a->phase_ms >= PERP_MIN_MS &&
        (inward <= LOCK_YAW_MM || a->side * yaw >= lock_turn) &&
        stripe_lock(a, line, now))
        return begin_verify(a, line, now, left, right);
    if (a->side * yaw >= PERP_CIRCLE_MM) {
        if (++a->attempts >= PERP_ATTEMPTS) return stop(a, AVOID_LINE_TIMEOUT);
        (void)enter(a, AVOID_CREEP, now, left, right);
        return drive(SEEK_PWM, SEEK_PWM);
    }
    if (a->side * yaw < PERP_PIVOT_MM) return pivot(a->side);
    return arc(a->side, PERP_RADIUS_MM, distance - PERP_PIVOT_MM,
               yaw - a->side * PERP_PIVOT_MM);
}

static AvoidanceCommand start_retry(ObstacleAvoidance *a, uint32_t now, int32_t left, int32_t right)
{
    (void)enter(a, AVOID_PERP_RETRY, now, left, right);
    return pivot(a->side);
}

static AvoidanceCommand align_on_line(ObstacleAvoidance *a, const LineFollowResult *line,
                                      uint32_t now, int32_t left, int32_t right)
{
    const int64_t distance = travel_twice(a, left, right);
    const int64_t yaw = turn(a, left, right);
    const unsigned count = count_black_channels(line->black_mask);
    if (now - a->check.search_ms >= TRAVEL_TIMEOUT_MS) return stop(a, AVOID_LINE_TIMEOUT);
    if (a->check.blanked) return resume_search(a, now);
    const int64_t inward = -a->side * ((int64_t)left - right - a->entry_yaw_mm);
    /* Advance from an edge touch toward the middle before the single-wheel
     * pivot. The R08 bar sits about 71 mm ahead of the axle. */
    const bool wide = perpendicular(a, count);
    const bool locked = !wide && stripe_lock(a, line, now);
    /* The track itself may have turned. A long narrow contact during the
     * straight alignment is stronger evidence than the pre-obstacle yaw. */
    if (locked && (inward <= OBLIQUE_YAW_MM || distance >= 2 * SHALLOW_CONTACT_MM))
        return begin_verify(a, line, now, left, right);
    if (count > 3u) a->bend_frames = 0u;
    if (distance >= 2 * SHALLOW_CONTACT_MM && count <= 3u && bend_confirmed(a, line))
        return begin_bend(a, now, left, right);
    if (wide || locked) {
        const bool at_center = a->side * line->error_mm >= 0.0f;
        const bool advanced = wide || inward <= IN_YAW_MM + 20 || distance >= 2 * ALIGN_BEND_ADVANCE_MM;
        if (count >= 6u || (at_center && advanced) || distance >= 2 * ALIGN_PIVOT_AFTER_MM)
            return start_retry(a, now, left, right);
    }
    if ((!count && distance >= 2 * ALIGN_LOST_AFTER_MM) || distance >= 2 * ALIGN_ADVANCE_MM)
        return resume_search(a, now);
    return hold_heading(SEEK_PWM, -yaw, HEADING_LIMIT);
}

/* Look for a stripe on the track side first. Let the far half participate
 * near the end of the return arc. One grazing edge is not enough to lock. */
static bool capture(ObstacleAvoidance *a, const LineFollowResult *line, uint32_t now,
                    int32_t left, int32_t right, int64_t yaw, AvoidanceCommand *cmd)
{
    const unsigned count = count_black_channels(line->black_mask);
    if (perpendicular(a, count)) {
        *cmd = start_retry(a, now, left, right);
        return true;
    }
    const float limit = a->phase == AVOID_REJOIN || -a->side * yaw >= IN_YAW_MM * 3 / 4
                        ? 18.0f : 6.0f;
    if (a->check.blanked || !count || count > 3u || line->status != LINE_FOLLOW_TRACKING ||
        (!a->contact_frames && !a->centered_frames && a->side * line->error_mm > limit)) {
        a->centered_frames = a->contact_frames = 0u;
        return false;
    }
    const float jump = line->error_mm - a->check.previous_mm;
    if (jump < -VERIFY_JUMP_MM || jump > VERIFY_JUMP_MM) a->contact_frames = 0u;
    if (stripe_lock(a, line, now)) {
        if (-a->side * yaw > OBLIQUE_YAW_MM) {
            remember_search(a);
            *cmd = enter(a, AVOID_ALIGN, now, left, right);
        } else {
            *cmd = begin_verify(a, line, now, left, right);
        }
        return true;
    }
    a->check.previous_mm = line->error_mm;
    if (a->centered_frames) {
        a->contact_frames = 0u;
        return false;
    }
    if (++a->contact_frames < REJOIN_FRAMES) return false;
    remember_search(a);
    *cmd = enter(a, AVOID_ALIGN, now, left, right);
    return true;
}

static AvoidanceCommand traverse(ObstacleAvoidance *a, const LineFollowResult *line,
                                 uint32_t now, int32_t left, int32_t right, uint32_t dt)
{
    const uint32_t elapsed = now - a->phase_ms;
    const int64_t yaw = (int64_t)left - right - a->entry_yaw_mm;
    const int64_t distance = travel_twice(a, left, right);
    const int64_t delta_yaw = turn(a, left, right);
    const unsigned outer = a->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    const unsigned inner = a->side < 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
    const uint16_t front = effective_range_mm(&a->ranges[PA6_SONAR_FRONT]);
    const uint16_t outside = effective_range_mm(&a->ranges[outer]);
    const uint16_t inside = effective_range_mm(&a->ranges[inner]);
    if (now - a->bypass_ms >= BYPASS_TIMEOUT_MS) return stop(a, AVOID_LINE_TIMEOUT);
    if (a->phase == AVOID_VERIFY) return verify_stripe(a, line, now, left, right);
    if (elapsed >= TRAVEL_TIMEOUT_MS) return stop(a, AVOID_LINE_TIMEOUT);

    if (a->guarding) {
        a->guard_twice += (int64_t)left - a->pose_left_mm + (int64_t)right - a->pose_right_mm;
        a->guard_ms += dt;
        a->guarding = false;
    }
    a->pose_left_mm = left;
    a->pose_right_mm = right;
    const bool pivoting = a->phase == AVOID_TURN_OUT;
    const uint16_t outer_limit = pivoting ? EMERGENCY_MM : DRIVE_OUTER_CLEARANCE_MM;
    if ((a->phase == AVOID_BEND && bend_blocked(a, now)) ||
        front <= HARD_CONTACT_MM || outside <= outer_limit ||
        recent_close_mm(&a->ranges[PA6_SONAR_FRONT], now) <= HARD_CONTACT_MM ||
        recent_close_mm(&a->ranges[outer], now) <= EMERGENCY_MM ||
        (!pivoting && (front <= DRIVE_FRONT_CLEARANCE_MM || inside <= HARD_CONTACT_MM)))
        return wait_for_space(a, now);
    a->blocked_wait = false;

    if (!line->black_mask) {
        if (a->white_frames < LEAVE_FRAMES && ++a->white_frames == LEAVE_FRAMES)
            a->left_line = true;
    } else {
        a->white_frames = 0u;
    }

    if (pivoting) {
        if (elapsed >= TURN_TIMEOUT_MS) return stop(a, AVOID_PHASE_TIMEOUT);
        if (a->side * yaw < OUT_YAW_MM ||
            (a->side * yaw < MAX_OUT_YAW_MM && (front < TURN_OUT_CLEAR_MM || inside < TURN_OUT_CLEAR_MM)))
            return pivot(a->side);
        if (front <= DRIVE_FRONT_CLEARANCE_MM || outside <= DRIVE_OUTER_CLEARANCE_MM ||
            inside <= HARD_CONTACT_MM)
            return brake;
        (void)enter(a, AVOID_PASS, now, left, right);
        return drive(PASS_PWM, PASS_PWM);
    }
    if (a->phase == AVOID_BEND) return bend_step(a, line, now, left, right);
    if (a->phase == AVOID_PERP_RETRY || a->phase == AVOID_CREEP)
        return retry_step(a, line, now, left, right);
    if (a->phase == AVOID_ALIGN) return align_on_line(a, line, now, left, right);

    const bool armed = a->phase == AVOID_REJOIN ||
        (a->phase == AVOID_PASS && a->left_line && distance >= 2 * MIN_PASS_MM) ||
        (a->phase == AVOID_TURN_IN && (a->left_line || elapsed >= REJOIN_ARM_MS));
    AvoidanceCommand cmd;
    if (armed && capture(a, line, now, left, right, yaw, &cmd)) return cmd;

    if (a->phase == AVOID_PASS) {
        if (distance < 2 * PASS_MM)
            return hold_heading(PASS_PWM, -delta_yaw, HEADING_LIMIT);
        (void)enter(a, AVOID_TURN_IN, now, left, right);
    }
    if (a->phase == AVOID_TURN_IN) {
        if (-a->side * yaw >= IN_YAW_MM) {
            (void)enter(a, AVOID_REJOIN, now, left, right);
            return drive(SEEK_PWM, SEEK_PWM);
        }
        /* Brief straightening near the corner must not consume return angle. */
        if (inside < ARC_GUARD_MM && a->guard_ms < ARC_GUARD_MAX_MS) {
            a->guarding = true;
            return drive(PASS_PWM, PASS_PWM);
        }
        return arc(-a->side, ARC_RADIUS_MM, travel_twice(a, left, right) - a->guard_twice,
                   turn(a, left, right));
    }
    if (a->phase == AVOID_REJOIN) {
        if (elapsed >= SEEK_TIMEOUT_MS || distance >= 2 * SEEK_LIMIT_MM)
            return stop(a, AVOID_LINE_TIMEOUT);
        /* If the straight seek misses a bend, retain astra's bounded inward
         * extension. Include the extra straight travel from the arc guard. */
        if (distance >= 2 * BEND_AFTER_MM + a->guard_twice) {
            if (a->contact_frames || a->centered_frames)
                return drive(SEEK_PWM, SEEK_PWM);
            const int64_t error = -a->side * BEND_YAW_MM - yaw;
            if (-a->side * error > 5) return pivot(-a->side);
            return hold_heading(SEEK_PWM, error, HEADING_LIMIT);
        }
        return hold_heading(SEEK_PWM, -delta_yaw, HEADING_LIMIT);
    }
    return stop(a, AVOID_PHASE_TIMEOUT);
}

AvoidanceCommand obstacle_avoidance_step(ObstacleAvoidance *avoidance, uint32_t now,
                                        int32_t left_mm, int32_t right_mm,
                                        const LineFollowResult *line)
{
    if (avoidance->phase == AVOID_STOPPED) {
        return brake;
    }
    const uint32_t sample_gap = now - avoidance->last_step_ms;
    const bool repeat = avoidance->stepped && sample_gap == 0u;
    const bool ready = ranges_ready(avoidance, now);
    if (sample_gap > SAMPLE_GAP_MS || !ready) {
        reset_capture(avoidance);
        avoidance->white_frames = 0;
    }
    avoidance->last_step_ms = now;
    avoidance->stepped = true;

    if (!ready) {
        if (!avoidance->missing) {
            avoidance->missing = true;
            avoidance->missing_since_ms = now;
        }
        if (now - avoidance->missing_since_ms >= SENSOR_TIMEOUT_MS) {
            return stop(avoidance, AVOID_SONAR_FAULT);
        }
        return brake;
    }
    const bool interrupted = avoidance->missing || sample_gap > SAMPLE_GAP_MS;
    avoidance->missing = false;
    if (interrupted && avoidance->phase == AVOID_VERIFY)
        return resume_search(avoidance, now);

    if (avoidance->phase == AVOID_FOLLOW) {
        const uint16_t front = effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]);
        const uint16_t side_mm = min_u16(effective_range_mm(&avoidance->ranges[PA6_SONAR_LEFT]),
                                         effective_range_mm(&avoidance->ranges[PA6_SONAR_RIGHT]));
        if (avoidance->post_bypass) {
            if (!rearmed(avoidance, now, left_mm, right_mm)) {
                if (front <= DRIVE_FRONT_CLEARANCE_MM || side_mm <= EMERGENCY_MM)
                    return wait_for_space(avoidance, now);
                avoidance->blocked_wait = false;
                return slow;
            }
            avoidance->post_bypass = false;
            avoidance->blocked_wait = false;
        }
        const int8_t side = select_side(avoidance);
        if (!side) return front <= FRONT_SLOW_MM || side_mm <= SIDE_SLOW_MM ? slow : follow;
        begin_avoid(avoidance, side, now, left_mm, right_mm);
    }
    if (repeat) return brake;
    if (line_mask_split(line->black_mask)) {
        avoidance->check.blanked = true;
        avoidance->check.noise_ms = now;
        reset_capture(avoidance);
    } else if (avoidance->check.blanked && now - avoidance->check.noise_ms >= TEXT_BLANK_MS) {
        avoidance->check.blanked = false;
    }
    return traverse(avoidance, line, now, left_mm, right_mm, sample_gap);
}
