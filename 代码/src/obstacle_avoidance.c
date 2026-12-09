#include "obstacle_avoidance.h"

enum {
    FRONT_TRIGGER_MM = 280,
    SIDE_TRIGGER_MM = 230,
    FRONT_SLOW_MM = 380,
    SIDE_SLOW_MM = 300,
    RELEASE_MARGIN_MM = 45,
    HARD_CONTACT_MM = 50,
    EMERGENCY_MM = 95,
    IMMEDIATE_TRIGGER_MM = 200,
    TURN_CLEARANCE_MM = 110,
    FREE_SIDE_MM = 260,
    DRIVE_FRONT_CLEARANCE_MM = 150,
    DRIVE_OUTER_CLEARANCE_MM = 130,
    OBSTACLE_HUG_MIN_MM = 150,
    OBSTACLE_HUG_CLEAR_MM = 230,
    SENSOR_TIMEOUT_MS = 1500,
    SETTLE_MS = 120,
    CHECK_TIMEOUT_MS = 2100,
    SCAN_TIMEOUT_MS = 3500,
    TURN_TIMEOUT_MS = 2500,
    TRAVEL_TIMEOUT_MS = 9000,
    SAMPLE_GAP_MS = 10,
    BIAS_WINDOW_MS = 20,
    CURVE_BIAS_THRESHOLD = 180,
    CURVE_BIAS_LIMIT = 4000,
    LINE_BIAS_THRESHOLD = 96,
    SCAN_DWELL_MS = 130,
    SCAN_PWM = 240,
    SCAN_MIN_FRONT_MM = 150,
    SCAN_CURVE_OBSTACLE_MIN_MM = 180,
    SCAN_CURVE_OBSTACLE_MAX_MM = 420,
    SCAN_ASYMMETRY_MM = 120,
    SCAN_INSIDE_CLEAR_MM = 400,
    CONFIRM_READINGS = 2,
    LEAVE_FRAMES = 3,
    REJOIN_FRAMES = 2,
    FOLLOW_LIMIT_PWM = 220,
    TURN_PWM = 280,
    PIVOT_MIN_PWM = 195,
    PIVOT_SLOW_ERR_MM = 38,
    DRIVE_PWM = 235,
    OPEN_PASS_PWM = 230,
    OPEN_PASS_FRONT_MM = 400,
    OPEN_PASS_OUTER_MM = 350,
    REJOIN_PWM = 195,
    HEADING_PWM_LIMIT = 85,
    HEADING_GAIN = 6,
    AVOID_PWM_MAX = 340,

    /* V18 dimensions & RoboCup-style curve-safe arc-orbit bypass parameters. */
    WHEEL_TRACK_MM = 147,
    YAW_SCALE = 1000,
    SCAN_YAW_MM = WHEEL_TRACK_MM * 314 / 1000,         /* ~18 degrees in-place scan. */
    OUT_YAW_MM = WHEEL_TRACK_MM * 960 / 1000,        /* 55 degrees outward pivot. */
    MAX_OUTWARD_YAW_MM = WHEEL_TRACK_MM * 1400 / 1000, /* 80 degrees safety cap. */
    MAX_INWARD_YAW_MM = WHEEL_TRACK_MM * 1134 / 1000,  /* 65 degrees max inward approach (prevents U-turn). */
    REJOIN_FORWARD_YAW_MM = WHEEL_TRACK_MM * 350 / 1000, /* ~20 degrees max yaw for instant track resume. */
    ALIGN_LOCK_YAW_MM = WHEEL_TRACK_MM * 1222 / 1000,  /* 70 degrees max yaw for align lock (blocks reverse). */
    YAW_TOLERANCE_MM = 6,
    SHIFT_OUT_CLEAR_MM = 110,                        /* Short clearance tangent past front corner. */
    ORBIT_RADIUS_MM = 280,                           /* Controlled inward arc around obstacle. */
    HUG_OUT_RADIUS_MM = 360,                         /* Gentle outward push if too close to obstacle. */
    REJOIN_ARC_RADIUS_MM = 330,                      /* Gentler inward arc back to curved track. */
    MIN_REACQUIRE_ARC_MM = 160,                      /* Minimum orbit arc before re-accepting black line. */
    PASS_MIN_ARC_MM = 180,                           /* Guard 30-deg side sonar from leaving PASS too early. */
    PASS_MAX_ARC_MM = 900,
    REJOIN_LIMIT_MM = 900,
    POST_BYPASS_MIN_MM = 250,                        /* Soft-handoff slow tracking & side-sonar ignore for first 25 cm. */
    POST_BYPASS_MAX_MM = 600,                        /* Force full side-sonar re-arm after 60 cm. */
    ALIGN_TIMEOUT_MS = 4000,
    ALIGN_FAST_LOCK_MM = 45,
    ALIGN_ADVANCE_MM = 55,
    ALIGN_ADVANCE_PWM = 195,
    ALIGN_TURN_PWM = 235,
    ALIGN_CONFIRM_FRAMES = 2,
    ALIGN_LOCK_FRAMES = 2,
    MAX_DARK_FLOOR_RETRIES = 2,
    ALIGN_SWEEP1_MM = WHEEL_TRACK_MM * 1350 / 1000,  /* ~77 deg in-place alignment toward track. */
    ALIGN_SWEEP2_MM = WHEEL_TRACK_MM * 2100 / 1000,  /* ~120 deg reverse sweep for sharp reverse bends. */

    ARC_OUTER_PWM = 320,
    SINGLE_WHEEL_RADIUS_MM = (WHEEL_TRACK_MM + 1) / 2,
    MIN_TWO_WHEEL_RADIUS_MM = 250,
    MAX_ARC_RADIUS_MM = 320,
    ARC_FRONT_RESERVE_MM = 170,
    ARC_FRONT_MIN_MM = 215,
    ARC_SIDE_RESERVE_MM = 100,
    ARC_SIDE_MIN_MM = 225,
    SIDE_COS_PER_MILLE = 866                         /* cos(30 degrees). */
};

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
        range->near_count = 0;
        range->clear_count = 0;
        range->history_count = 0;
        range->history_idx = 0;
        return;
    }

    range->history[range->history_idx] = raw_mm;
    range->history_idx = (uint8_t)((range->history_idx + 1u) % 3u);
    if (range->history_count < 3u) {
        ++range->history_count;
        range->mm = raw_mm;
    } else {
        range->mm = median3_u16(range->history[0], range->history[1], range->history[2]);
    }

    if (range->mm <= trigger) {
        range->clear_count = 0;
        if (range->near_count < CONFIRM_READINGS && ++range->near_count == CONFIRM_READINGS) {
            range->blocked = true;
        }
    } else {
        range->near_count = 0;
        if (range->mm <= trigger + RELEASE_MARGIN_MM) {
            range->clear_count = 0;
        } else if (range->clear_count < CONFIRM_READINGS && ++range->clear_count == CONFIRM_READINGS) {
            range->blocked = false;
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

static bool within(const ObstacleAvoidance *avoidance, uint16_t mm)
{
    return avoidance->ranges[PA6_SONAR_LEFT].mm <= mm ||
           avoidance->ranges[PA6_SONAR_FRONT].mm <= mm ||
           avoidance->ranges[PA6_SONAR_RIGHT].mm <= mm;
}

static bool blocked(const ObstacleAvoidance *avoidance)
{
    return avoidance->ranges[PA6_SONAR_LEFT].blocked ||
           avoidance->ranges[PA6_SONAR_FRONT].blocked ||
           avoidance->ranges[PA6_SONAR_RIGHT].blocked;
}

static void clear_blocked_states(ObstacleAvoidance *avoidance)
{
    for (unsigned i = 0u; i < sizeof avoidance->ranges / sizeof avoidance->ranges[0]; ++i) {
        avoidance->ranges[i].blocked = false;
        avoidance->ranges[i].near_count = 0u;
        avoidance->ranges[i].clear_count = 0u;
    }
}

static AvoidanceCommand enter(ObstacleAvoidance *avoidance, AvoidancePhase phase, uint32_t now,
                              int32_t left_mm, int32_t right_mm)
{
    avoidance->phase = phase;
    avoidance->phase_ms = now;
    avoidance->entry_left_mm = left_mm;
    avoidance->entry_right_mm = right_mm;
    avoidance->radius_mm = 0u;
    if (phase == AVOID_FOLLOW) {
        avoidance->has_follow_pose = false;
        avoidance->curve_bias = 0;
        avoidance->line_bias = 0;
        clear_blocked_states(avoidance);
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
    if (value < -AVOID_PWM_MAX) {
        return -AVOID_PWM_MAX;
    }
    return (int16_t)value;
}

static AvoidanceCommand hold_heading(int16_t pwm, int64_t error_mm)
{
    int64_t correction = HEADING_GAIN * error_mm;
    if (correction > HEADING_PWM_LIMIT) {
        correction = HEADING_PWM_LIMIT;
    } else if (correction < -HEADING_PWM_LIMIT) {
        correction = -HEADING_PWM_LIMIT;
    }
    return drive(clamp_pwm((int32_t)pwm + (int32_t)correction),
                 clamp_pwm((int32_t)pwm - (int32_t)correction));
}

static void update_curve_bias(ObstacleAvoidance *avoidance, uint32_t now,
                              int32_t left_mm, int32_t right_mm, const LineFollowResult *line)
{
    if (line->status == LINE_FOLLOW_TRACKING) {
        avoidance->line_bias = (avoidance->line_bias * 15 + (int32_t)(line->error_mm * 16.0f)) / 16;
    }
    if (!avoidance->has_follow_pose) {
        avoidance->follow_left_mm = left_mm;
        avoidance->follow_right_mm = right_mm;
        avoidance->last_bias_ms = now;
        avoidance->has_follow_pose = true;
        return;
    }
    if (now - avoidance->last_bias_ms < BIAS_WINDOW_MS) {
        return;
    }
    const int64_t d_left = (int64_t)left_mm - avoidance->follow_left_mm;
    const int64_t d_right = (int64_t)right_mm - avoidance->follow_right_mm;
    avoidance->follow_left_mm = left_mm;
    avoidance->follow_right_mm = right_mm;
    avoidance->last_bias_ms = now;
    if (d_left + d_right <= 0) {
        return;
    }
    int64_t bias = (int64_t)avoidance->curve_bias * 31 / 32 + (d_left - d_right) * 16;
    if (bias > CURVE_BIAS_LIMIT) {
        bias = CURVE_BIAS_LIMIT;
    } else if (bias < -CURVE_BIAS_LIMIT) {
        bias = -CURVE_BIAS_LIMIT;
    }
    avoidance->curve_bias = (int32_t)bias;
}

static bool sampled_after_brake(const ObstacleAvoidance *avoidance, uint32_t now)
{
    for (unsigned i = 0; i < sizeof avoidance->ranges / sizeof avoidance->ranges[0]; ++i) {
        /* Every sensor must ping after braking, including across tick rollover. */
        if (now - avoidance->ranges[i].sample_ms >= now - avoidance->phase_ms) {
            return false;
        }
    }
    return true;
}

static AvoidanceCommand check_obstacle(ObstacleAvoidance *avoidance, uint32_t now,
                                       int32_t left_mm, int32_t right_mm)
{
    const uint32_t elapsed = now - avoidance->phase_ms;
    if (elapsed >= CHECK_TIMEOUT_MS) {
        return stop(avoidance, AVOID_NO_SPACE);
    }
    if (elapsed < SETTLE_MS || !sampled_after_brake(avoidance, now)) {
        return brake;
    }
    if (avoidance->ranges[PA6_SONAR_FRONT].mm > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
        avoidance->ranges[PA6_SONAR_LEFT].mm > SIDE_TRIGGER_MM + RELEASE_MARGIN_MM &&
        avoidance->ranges[PA6_SONAR_RIGHT].mm > SIDE_TRIGGER_MM + RELEASE_MARGIN_MM) {
        if (blocked(avoidance)) {
            return brake;
        }
        return enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
    }
    const uint16_t left = avoidance->ranges[PA6_SONAR_LEFT].mm;
    const uint16_t right = avoidance->ranges[PA6_SONAR_RIGHT].mm;
    const bool left_free = left >= FREE_SIDE_MM;
    const bool right_free = right >= FREE_SIDE_MM;
    if (avoidance->ranges[PA6_SONAR_FRONT].mm <= HARD_CONTACT_MM || (!left_free && !right_free)) {
        return brake;
    }

    avoidance->entry_yaw_mm = (int64_t)left_mm - right_mm;
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;
    avoidance->target_yaw_scaled = 0;
    avoidance->orbit_arc_twice_mm = 0;
    avoidance->forward_scaled = 0;
    avoidance->lateral_scaled = 0;
    avoidance->pass_mm = 0;
    avoidance->white_frames = 0;
    avoidance->left_line = false;
    avoidance->centered_frames = 0;
    avoidance->align_start_yaw_mm = 0;
    avoidance->align_stage = 0u;
    avoidance->dark_floor_retries = 0u;

    /* Curvature-biased side selection: turn away from blocked/close obstacle side first, else prefer inside of active curve. */
    if (left_free && !right_free) {
        avoidance->side = -1;
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }
    if (right_free && !left_free) {
        avoidance->side = 1;
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }
    if (left < SIDE_SLOW_MM && right > (uint32_t)left + 150u) {
        avoidance->side = 1;
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }
    if (right < SIDE_SLOW_MM && left > (uint32_t)right + 150u) {
        avoidance->side = -1;
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }
    if (avoidance->ranges[PA6_SONAR_FRONT].mm < SCAN_MIN_FRONT_MM ||
        left < SIDE_SLOW_MM || right < SIDE_SLOW_MM) {
        if (left != right) {
            avoidance->side = left > right ? -1 : 1;
        } else if (avoidance->curve_bias <= -CURVE_BIAS_THRESHOLD || avoidance->line_bias <= -LINE_BIAS_THRESHOLD) {
            avoidance->side = -1;
        } else if (avoidance->curve_bias >= CURVE_BIAS_THRESHOLD || avoidance->line_bias >= LINE_BIAS_THRESHOLD) {
            avoidance->side = 1;
        } else {
            avoidance->side = -1;
        }
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }

    /* Curve direction uncertain: run an in-place +-18 deg scan and return to exact 0 deg. */
    avoidance->scan_stage = 0u;
    avoidance->scan_line_hint = 0;
    avoidance->scan_dwell_ms = now;
    avoidance->scan_left_front_mm = avoidance->ranges[PA6_SONAR_FRONT].mm;
    avoidance->scan_right_front_mm = avoidance->ranges[PA6_SONAR_FRONT].mm;
    avoidance->scan_left_side_mm = left;
    avoidance->scan_right_side_mm = right;
    return enter(avoidance, AVOID_SCAN, now, left_mm, right_mm);
}

static uint16_t radius_limit(const ObstacleAvoidance *avoidance, int8_t direction,
                             uint32_t yaw_remaining_mm)
{
    const uint16_t front = avoidance->ranges[PA6_SONAR_FRONT].mm;
    const uint16_t side = avoidance->ranges[direction < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT].mm;
    const uint16_t opposite = avoidance->ranges[direction < 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT].mm;
    const uint32_t opposite_forward = opposite == UINT16_MAX ? UINT32_MAX :
                                      (uint32_t)opposite * SIDE_COS_PER_MILLE / 1000u;
    const uint32_t effective_front = (uint32_t)front < opposite_forward ? front : opposite_forward;
    if (effective_front < ARC_FRONT_MIN_MM || side < ARC_SIDE_MIN_MM) {
        return 0u;
    }
    const uint32_t forward_limit = (effective_front - ARC_FRONT_RESERVE_MM) *
                                   WHEEL_TRACK_MM / yaw_remaining_mm;
    const uint32_t side_limit = (uint32_t)side - ARC_SIDE_RESERVE_MM;
    uint32_t limit = forward_limit < side_limit ? forward_limit : side_limit;
    if (limit > MAX_ARC_RADIUS_MM) {
        limit = MAX_ARC_RADIUS_MM;
    }
    if (limit >= MIN_TWO_WHEEL_RADIUS_MM) {
        return (uint16_t)limit;
    }
    return limit >= SINGLE_WHEEL_RADIUS_MM ? SINGLE_WHEEL_RADIUS_MM : 0u;
}

static int16_t pivot_pwm(int32_t error_mm, int16_t max_pwm)
{
    const int32_t abs_err = error_mm < 0 ? -error_mm : error_mm;
    if (abs_err >= PIVOT_SLOW_ERR_MM || max_pwm <= PIVOT_MIN_PWM) {
        return max_pwm;
    }
    const int32_t span = (int32_t)max_pwm - PIVOT_MIN_PWM;
    return (int16_t)(PIVOT_MIN_PWM + span * abs_err / PIVOT_SLOW_ERR_MM);
}

static AvoidanceCommand turn_out(ObstacleAvoidance *avoidance, int32_t error_mm,
                                 uint32_t now, int32_t left_mm, int32_t right_mm)
{
    const unsigned outer = avoidance->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    if (avoidance->ranges[outer].mm <= EMERGENCY_MM ||
        (avoidance->radius_mm != 0u && avoidance->ranges[PA6_SONAR_FRONT].mm <= HARD_CONTACT_MM)) {
        return brake;
    }
    if (error_mm >= -YAW_TOLERANCE_MM && error_mm <= YAW_TOLERANCE_MM) {
        return enter(avoidance, AVOID_SHIFT_OUT, now, left_mm, right_mm);
    }
    const int8_t direction = error_mm > 0 ? 1 : -1;
    if (direction == avoidance->side && avoidance->radius_mm != 0u) {
        const uint32_t remaining = (uint32_t)(direction * error_mm);
        const uint16_t limit = radius_limit(avoidance, direction, remaining);
        if (limit < avoidance->radius_mm) {
            avoidance->radius_mm = limit;
        }
        if (avoidance->radius_mm != 0u) {
            const int32_t diameter = 2 * avoidance->radius_mm;
            const int16_t inner = avoidance->radius_mm == SINGLE_WHEEL_RADIUS_MM ? 0 :
                (int16_t)(ARC_OUTER_PWM * (diameter - WHEEL_TRACK_MM) / (diameter + WHEEL_TRACK_MM));
            return direction < 0 ? drive(inner, ARC_OUTER_PWM) : drive(ARC_OUTER_PWM, inner);
        }
    }
    avoidance->radius_mm = 0u;
    const int16_t pwm = (int16_t)(direction * pivot_pwm(error_mm, TURN_PWM));
    return drive(pwm, (int16_t)-pwm);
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

static bool line_recaptured(const LineFollowResult *line)
{
    const unsigned black_count = count_black_channels(line->black_mask);
    return black_count >= 1u && black_count <= 5u;
}

static bool line_contact(const LineFollowResult *line)
{
    /* Catch 1..7 black sensors (including steep broadside tape crossings), excluding 0xff all-black. */
    return line->black_mask != 0u && line->black_mask != 0xffu;
}

static bool line_confirmed_centered(const LineFollowResult *line)
{
    /* Accept any valid tracked single line within +-30 mm so 200 Hz line_follow can smoothly pull it in. */
    return line->status == LINE_FOLLOW_TRACKING &&
           line->error_mm >= -30.0f && line->error_mm <= 30.0f;
}

static bool pivot_to(int32_t yaw_mm, int32_t target_mm, AvoidanceCommand *cmd)
{
    const int32_t err = target_mm - yaw_mm;
    if (err >= -YAW_TOLERANCE_MM && err <= YAW_TOLERANCE_MM) {
        return true;
    }
    const int8_t dir = err > 0 ? 1 : -1;
    const int16_t mag = pivot_pwm(err, SCAN_PWM);
    *cmd = drive((int16_t)(dir * mag), (int16_t)(-dir * mag));
    return false;
}

static AvoidanceCommand scan_in_place(ObstacleAvoidance *avoidance, const LineFollowResult *line,
                                      uint32_t now, int32_t left_mm, int32_t right_mm)
{
    if (now - avoidance->phase_ms >= SCAN_TIMEOUT_MS) {
        return stop(avoidance, AVOID_PHASE_TIMEOUT);
    }
    if (avoidance->ranges[PA6_SONAR_FRONT].mm <= HARD_CONTACT_MM) {
        return brake;
    }
    if (avoidance->ranges[PA6_SONAR_LEFT].mm <= EMERGENCY_MM &&
        avoidance->ranges[PA6_SONAR_RIGHT].mm >= FREE_SIDE_MM) {
        avoidance->side = 1;
        avoidance->pose_left_mm = left_mm;
        avoidance->pose_right_mm = right_mm;
        avoidance->white_frames = 0u;
        avoidance->left_line = false;
        avoidance->centered_frames = 0u;
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }
    if (avoidance->ranges[PA6_SONAR_RIGHT].mm <= EMERGENCY_MM &&
        avoidance->ranges[PA6_SONAR_LEFT].mm >= FREE_SIDE_MM) {
        avoidance->side = -1;
        avoidance->pose_left_mm = left_mm;
        avoidance->pose_right_mm = right_mm;
        avoidance->white_frames = 0u;
        avoidance->left_line = false;
        avoidance->centered_frames = 0u;
        return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
    }
    if (avoidance->ranges[PA6_SONAR_LEFT].mm <= EMERGENCY_MM ||
        avoidance->ranges[PA6_SONAR_RIGHT].mm <= EMERGENCY_MM) {
        return brake;
    }
    const int32_t yaw_mm = (int32_t)((int64_t)left_mm - right_mm - avoidance->entry_yaw_mm);
    AvoidanceCommand cmd;

    switch (avoidance->scan_stage) {
    case 0u:
        if (yaw_mm < -15 && line_recaptured(line) && (line->black_mask & 0x0Fu) != 0u) {
            avoidance->scan_line_hint = -1;
        }
        if (!pivot_to(yaw_mm, -SCAN_YAW_MM, &cmd)) {
            return cmd;
        }
        avoidance->scan_stage = 1u;
        avoidance->scan_dwell_ms = now;
        return brake;

    case 1u:
        if (line_recaptured(line) && (line->black_mask & 0x0Fu) != 0u) {
            avoidance->scan_line_hint = -1;
        }
        if (now - avoidance->scan_dwell_ms >= SCAN_DWELL_MS) {
            avoidance->scan_left_front_mm = avoidance->ranges[PA6_SONAR_FRONT].mm;
            avoidance->scan_left_side_mm = avoidance->ranges[PA6_SONAR_LEFT].mm;
            avoidance->scan_stage = 2u;
        }
        return brake;

    case 2u:
        if (yaw_mm > 15 && line_recaptured(line) && (line->black_mask & 0xF0u) != 0u) {
            avoidance->scan_line_hint = avoidance->scan_line_hint < 0 ? 0 : 1;
        }
        if (!pivot_to(yaw_mm, SCAN_YAW_MM, &cmd)) {
            return cmd;
        }
        avoidance->scan_stage = 3u;
        avoidance->scan_dwell_ms = now;
        return brake;

    case 3u:
        if (line_recaptured(line) && (line->black_mask & 0xF0u) != 0u) {
            avoidance->scan_line_hint = avoidance->scan_line_hint < 0 ? 0 : 1;
        }
        if (now - avoidance->scan_dwell_ms >= SCAN_DWELL_MS) {
            avoidance->scan_right_front_mm = avoidance->ranges[PA6_SONAR_FRONT].mm;
            avoidance->scan_right_side_mm = avoidance->ranges[PA6_SONAR_RIGHT].mm;
            avoidance->scan_stage = 4u;
        }
        return brake;

    default:
        if (!pivot_to(yaw_mm, 0, &cmd)) {
            return cmd;
        }
        {
            const bool l_ok = avoidance->scan_left_side_mm >= FREE_SIDE_MM &&
                              avoidance->ranges[PA6_SONAR_LEFT].mm >= TURN_CLEARANCE_MM;
            const bool r_ok = avoidance->scan_right_side_mm >= FREE_SIDE_MM &&
                              avoidance->ranges[PA6_SONAR_RIGHT].mm >= TURN_CLEARANCE_MM;
            if (!l_ok && !r_ok) {
                return stop(avoidance, AVOID_NO_SPACE);
            }
            if (l_ok && !r_ok) {
                avoidance->side = -1;
            } else if (r_ok && !l_ok) {
                avoidance->side = 1;
            } else {
                const uint32_t lf = avoidance->scan_left_front_mm;
                const uint32_t rf = avoidance->scan_right_front_mm;
                if (rf > lf + 80u) {
                    /* Left peek saw the obstacle closer than right peek: bypass to the open right side. */
                    avoidance->side = 1;
                } else if (lf > rf + 80u) {
                    /* Right peek saw the obstacle closer than left peek: bypass to the open left side. */
                    avoidance->side = -1;
                } else if (avoidance->scan_line_hint != 0) {
                    avoidance->side = avoidance->scan_line_hint;
                } else {
                    const uint32_t l_score =
                        (uint32_t)avoidance->scan_left_side_mm + (lf > 2000u ? 1000u : lf / 2u);
                    const uint32_t r_score =
                        (uint32_t)avoidance->scan_right_side_mm + (rf > 2000u ? 1000u : rf / 2u);
                    avoidance->side = l_score >= r_score ? -1 : 1;
                }
            }
            avoidance->pose_left_mm = left_mm;
            avoidance->pose_right_mm = right_mm;
            avoidance->white_frames = 0u;
            avoidance->left_line = false;
            avoidance->centered_frames = 0u;
            return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
        }
    }
}

static AvoidanceCommand align_on_line(ObstacleAvoidance *avoidance, const LineFollowResult *line,
                                      uint32_t now, int32_t left_mm, int32_t right_mm)
{
    if (now - avoidance->phase_ms >= ALIGN_TIMEOUT_MS) {
        return stop(avoidance, AVOID_LINE_TIMEOUT);
    }
    if (avoidance->ranges[PA6_SONAR_FRONT].mm <= HARD_CONTACT_MM) {
        return brake;
    }
    const int64_t measured_yaw = (int64_t)left_mm - right_mm - avoidance->entry_yaw_mm;
    const int64_t forward_twice_mm = ((int64_t)left_mm - avoidance->entry_left_mm) +
                                     ((int64_t)right_mm - avoidance->entry_right_mm);
    const unsigned outer = avoidance->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    const unsigned black_count = count_black_channels(line->black_mask);
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;

    if (avoidance->align_stage == 0u) {
        if (avoidance->ranges[PA6_SONAR_FRONT].mm <= EMERGENCY_MM ||
            avoidance->ranges[outer].mm <= EMERGENCY_MM) {
            avoidance->align_stage = 1u;
            avoidance->align_start_yaw_mm = measured_yaw;
            avoidance->centered_frames = 0u;
            return brake;
        }
        if (forward_twice_mm >= 2 * ALIGN_FAST_LOCK_MM && line_confirmed_centered(line) &&
            measured_yaw >= -REJOIN_FORWARD_YAW_MM && measured_yaw <= REJOIN_FORWARD_YAW_MM) {
            if (++avoidance->centered_frames >= ALIGN_CONFIRM_FRAMES) {
                (void)enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
                avoidance->post_bypass = true;
                avoidance->post_bypass_side_clear = false;
                return (AvoidanceCommand){ .action = AVOID_RESUME_TRACK };
            }
        } else {
            avoidance->centered_frames = 0u;
        }
        if (forward_twice_mm >= 2 * ALIGN_ADVANCE_MM) {
            if (black_count >= 6u && avoidance->dark_floor_retries < MAX_DARK_FLOOR_RETRIES) {
                /* Crossed off a white track mat onto a wide dark floor (>60 mm), not a 20 mm tape:
                 * stay in avoidance and curve sharper inward back onto the mat! */
                ++avoidance->dark_floor_retries;
                avoidance->target_yaw_scaled -= (int64_t)avoidance->side * 50 * YAW_SCALE;
                avoidance->phase = AVOID_REJOIN;
                avoidance->phase_ms = now;
                avoidance->entry_left_mm = left_mm;
                avoidance->entry_right_mm = right_mm;
                avoidance->centered_frames = 0u;
                return brake;
            }
            avoidance->align_stage = 1u;
            avoidance->align_start_yaw_mm = measured_yaw;
            avoidance->centered_frames = 0u;
            return brake;
        }
        return hold_heading(ALIGN_ADVANCE_PWM, avoidance->align_start_yaw_mm - measured_yaw);
    }

    if (line_confirmed_centered(line) &&
        measured_yaw >= -ALIGN_LOCK_YAW_MM && measured_yaw <= ALIGN_LOCK_YAW_MM) {
        if (++avoidance->centered_frames >= ALIGN_LOCK_FRAMES) {
            (void)enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
            avoidance->post_bypass = true;
            avoidance->post_bypass_side_clear = false;
            return (AvoidanceCommand){ .action = AVOID_RESUME_TRACK };
        }
    } else {
        avoidance->centered_frames = 0u;
    }

    if (avoidance->align_stage == 1u) {
        if ((int64_t)avoidance->side * (measured_yaw - avoidance->align_start_yaw_mm) >= ALIGN_SWEEP1_MM) {
            avoidance->align_stage = 2u;
            avoidance->align_start_yaw_mm = measured_yaw;
            avoidance->centered_frames = 0u;
            return brake;
        }
        const int16_t pwm = (int16_t)(avoidance->side * ALIGN_TURN_PWM);
        return drive(pwm, (int16_t)-pwm);
    }

    if (-(int64_t)avoidance->side * (measured_yaw - avoidance->align_start_yaw_mm) >= ALIGN_SWEEP2_MM) {
        return stop(avoidance, AVOID_LINE_TIMEOUT);
    }
    {
        const int16_t pwm = (int16_t)(-avoidance->side * ALIGN_TURN_PWM);
        return drive(pwm, (int16_t)-pwm);
    }
}

static AvoidanceCommand traverse(ObstacleAvoidance *avoidance, const LineFollowResult *line,
                                 uint32_t now, int32_t left_mm, int32_t right_mm)
{
    if (avoidance->phase == AVOID_SCAN) {
        return scan_in_place(avoidance, line, now, left_mm, right_mm);
    }
    if (avoidance->phase == AVOID_ALIGN) {
        return align_on_line(avoidance, line, now, left_mm, right_mm);
    }
    const uint32_t elapsed = now - avoidance->phase_ms;
    const AvoidancePhase phase = avoidance->phase;
    if (elapsed >= (phase == AVOID_TURN_OUT ? TURN_TIMEOUT_MS : TRAVEL_TIMEOUT_MS)) {
        return stop(avoidance, phase == AVOID_REJOIN ? AVOID_LINE_TIMEOUT : AVOID_PHASE_TIMEOUT);
    }

    const int64_t measured_yaw = (int64_t)left_mm - right_mm - avoidance->entry_yaw_mm;
    const int64_t delta_twice = ((int64_t)left_mm - avoidance->pose_left_mm) +
                                ((int64_t)right_mm - avoidance->pose_right_mm);
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;

    const int64_t forward_twice_mm = ((int64_t)left_mm - avoidance->entry_left_mm) +
                                     ((int64_t)right_mm - avoidance->entry_right_mm);
    const unsigned outer = avoidance->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    const unsigned inner = avoidance->side < 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
    const uint16_t front_mm = avoidance->ranges[PA6_SONAR_FRONT].mm;
    const uint16_t outer_mm = avoidance->ranges[outer].mm;
    const uint16_t inner_mm = avoidance->ranges[inner].mm;

    if (phase != AVOID_TURN_OUT &&
        (front_mm <= EMERGENCY_MM || outer_mm <= EMERGENCY_MM || inner_mm <= HARD_CONTACT_MM)) {
        avoidance->centered_frames = 0;
        return brake;
    }

    if (phase == AVOID_TURN_OUT || phase == AVOID_SHIFT_OUT || phase == AVOID_PASS) {
        if (line->black_mask != 0u) {
            avoidance->white_frames = 0;
        } else if (avoidance->white_frames < LEAVE_FRAMES && ++avoidance->white_frames == LEAVE_FRAMES) {
            avoidance->left_line = true;
        }
    }

    if (phase == AVOID_TURN_OUT) {
        const int32_t outward = avoidance->side * OUT_YAW_MM;
        return turn_out(avoidance, outward - (int32_t)measured_yaw, now, left_mm, right_mm);
    }

    if (phase == AVOID_SHIFT_OUT) {
        if (forward_twice_mm >= 2 * SHIFT_OUT_CLEAR_MM) {
            avoidance->target_yaw_scaled = measured_yaw * YAW_SCALE;
            avoidance->orbit_arc_twice_mm = 0;
            avoidance->centered_frames = 0;
            return enter(avoidance, AVOID_PASS, now, left_mm, right_mm);
        }
        if (front_mm <= DRIVE_FRONT_CLEARANCE_MM || outer_mm <= DRIVE_OUTER_CLEARANCE_MM) {
            return brake;
        }
        return hold_heading(DRIVE_PWM, (int64_t)(avoidance->side * OUT_YAW_MM) - measured_yaw);
    }

    if (phase == AVOID_PASS || phase == AVOID_REJOIN) {
        if (delta_twice > 0) {
            avoidance->orbit_arc_twice_mm += delta_twice;
        }

        if (phase == AVOID_REJOIN && forward_twice_mm >= 2 * REJOIN_LIMIT_MM) {
            return stop(avoidance, AVOID_LINE_TIMEOUT);
        }

        if (front_mm <= DRIVE_FRONT_CLEARANCE_MM ||
            (phase == AVOID_PASS && outer_mm <= DRIVE_OUTER_CLEARANCE_MM)) {
            avoidance->centered_frames = 0;
            return brake;
        }

        /* Allow seamless line recapture during orbit (after clearing front) and unconditionally during rejoin. */
        const bool can_reacquire =
            phase == AVOID_REJOIN ||
            (avoidance->left_line && avoidance->orbit_arc_twice_mm >= 2 * MIN_REACQUIRE_ARC_MM);
        if (can_reacquire) {
            if (!line_contact(line)) {
                avoidance->centered_frames = 0;
            } else if (++avoidance->centered_frames >= REJOIN_FRAMES) {
                if (line_confirmed_centered(line) &&
                    measured_yaw >= -REJOIN_FORWARD_YAW_MM && measured_yaw <= REJOIN_FORWARD_YAW_MM) {
                    (void)enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
                    avoidance->post_bypass = true;
                    avoidance->post_bypass_side_clear = false;
                    return (AvoidanceCommand){ .action = AVOID_RESUME_TRACK };
                }
                avoidance->align_stage = 0u;
                avoidance->align_start_yaw_mm = measured_yaw;
                avoidance->centered_frames = 0u;
                return enter(avoidance, AVOID_ALIGN, now, left_mm, right_mm);
            }
        }

        /* Update continuous arc target heading based on inner (obstacle-facing) sonar. */
        if (delta_twice > 0) {
            if (phase == AVOID_PASS) {
                if (inner_mm < OBSTACLE_HUG_MIN_MM) {
                    avoidance->target_yaw_scaled +=
                        (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / HUG_OUT_RADIUS_MM;
                } else if (inner_mm >= OBSTACLE_HUG_CLEAR_MM) {
                    avoidance->target_yaw_scaled -=
                        (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / ORBIT_RADIUS_MM;
                }
            } else {
                if (inner_mm >= OBSTACLE_HUG_MIN_MM) {
                    avoidance->target_yaw_scaled -=
                        (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / REJOIN_ARC_RADIUS_MM;
                }
            }

            /* Clamp target yaw within outward/inward sweep envelope. */
            const int64_t signed_target = avoidance->side * avoidance->target_yaw_scaled;
            if (signed_target > (int64_t)MAX_OUTWARD_YAW_MM * YAW_SCALE) {
                avoidance->target_yaw_scaled = (int64_t)avoidance->side * MAX_OUTWARD_YAW_MM * YAW_SCALE;
            } else if (signed_target < -(int64_t)MAX_INWARD_YAW_MM * YAW_SCALE) {
                avoidance->target_yaw_scaled = -(int64_t)avoidance->side * MAX_INWARD_YAW_MM * YAW_SCALE;
            }
        }

        if (phase == AVOID_PASS &&
            ((avoidance->side * measured_yaw <= 0 && inner_mm >= OBSTACLE_HUG_CLEAR_MM &&
              avoidance->orbit_arc_twice_mm >= 2 * PASS_MIN_ARC_MM) ||
             avoidance->orbit_arc_twice_mm >= 2 * PASS_MAX_ARC_MM)) {
            /* Transition smoothly into continuous inward arc search without braking jerk. */
            avoidance->phase = AVOID_REJOIN;
            avoidance->phase_ms = now;
            avoidance->entry_left_mm = left_mm;
            avoidance->entry_right_mm = right_mm;
        }

        const int64_t target_yaw_mm = avoidance->target_yaw_scaled / YAW_SCALE;
        const bool open_pass = avoidance->phase == AVOID_PASS &&
                               front_mm >= OPEN_PASS_FRONT_MM &&
                               outer_mm >= OPEN_PASS_OUTER_MM &&
                               inner_mm >= OBSTACLE_HUG_CLEAR_MM;
        const int16_t pwm = avoidance->phase == AVOID_REJOIN ? REJOIN_PWM :
                            (open_pass ? OPEN_PASS_PWM : DRIVE_PWM);
        return hold_heading(pwm, target_yaw_mm - measured_yaw);
    }

    return stop(avoidance, AVOID_PHASE_TIMEOUT);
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
    if (sample_gap > SAMPLE_GAP_MS) {
        avoidance->white_frames = 0;
        avoidance->centered_frames = 0;
    }
    avoidance->last_step_ms = now;
    avoidance->stepped = true;

    if (!ranges_ready(avoidance, now)) {
        avoidance->white_frames = 0;
        avoidance->centered_frames = 0;
        if (!avoidance->missing) {
            avoidance->missing = true;
            avoidance->missing_since_ms = now;
        }
        if (now - avoidance->missing_since_ms >= SENSOR_TIMEOUT_MS) {
            return stop(avoidance, AVOID_SONAR_FAULT);
        }
        return brake;
    }
    avoidance->missing = false;

    if (avoidance->phase == AVOID_FOLLOW) {
        update_curve_bias(avoidance, now, left_mm, right_mm, line);
        if (avoidance->post_bypass) {
            const int64_t rejoin_twice_mm =
                ((int64_t)left_mm - avoidance->entry_left_mm) +
                ((int64_t)right_mm - avoidance->entry_right_mm);
            if (rejoin_twice_mm < 2 * POST_BYPASS_MIN_MM) {
                avoidance->ranges[PA6_SONAR_LEFT].blocked = false;
                avoidance->ranges[PA6_SONAR_LEFT].near_count = 0u;
                avoidance->ranges[PA6_SONAR_RIGHT].blocked = false;
                avoidance->ranges[PA6_SONAR_RIGHT].near_count = 0u;
                if (avoidance->ranges[PA6_SONAR_FRONT].blocked ||
                    avoidance->ranges[PA6_SONAR_FRONT].mm <= IMMEDIATE_TRIGGER_MM) {
                    avoidance->post_bypass = false;
                    return enter(avoidance, AVOID_CHECK, now, left_mm, right_mm);
                }
                return slow;
            }
            const uint16_t side_clear_mm = (uint16_t)(SIDE_TRIGGER_MM + RELEASE_MARGIN_MM);
            if (avoidance->ranges[PA6_SONAR_LEFT].mm > side_clear_mm &&
                avoidance->ranges[PA6_SONAR_RIGHT].mm > side_clear_mm) {
                avoidance->post_bypass_side_clear = true;
            }
            if (avoidance->post_bypass_side_clear || rejoin_twice_mm >= 2 * POST_BYPASS_MAX_MM) {
                avoidance->post_bypass = false;
            } else {
                avoidance->ranges[PA6_SONAR_LEFT].blocked = false;
                avoidance->ranges[PA6_SONAR_LEFT].near_count = 0u;
                avoidance->ranges[PA6_SONAR_RIGHT].blocked = false;
                avoidance->ranges[PA6_SONAR_RIGHT].near_count = 0u;
                if (avoidance->ranges[PA6_SONAR_FRONT].blocked ||
                    avoidance->ranges[PA6_SONAR_FRONT].mm <= IMMEDIATE_TRIGGER_MM) {
                    avoidance->post_bypass = false;
                    return enter(avoidance, AVOID_CHECK, now, left_mm, right_mm);
                }
                return avoidance->ranges[PA6_SONAR_FRONT].mm <= FRONT_SLOW_MM ? slow : follow;
            }
        }
        if (blocked(avoidance) || within(avoidance, IMMEDIATE_TRIGGER_MM)) {
            return enter(avoidance, AVOID_CHECK, now, left_mm, right_mm);
        }
        return avoidance->ranges[PA6_SONAR_FRONT].mm <= FRONT_SLOW_MM ||
               avoidance->ranges[PA6_SONAR_LEFT].mm <= SIDE_SLOW_MM ||
               avoidance->ranges[PA6_SONAR_RIGHT].mm <= SIDE_SLOW_MM ? slow : follow;
    }
    if (avoidance->phase == AVOID_CHECK) {
        return check_obstacle(avoidance, now, left_mm, right_mm);
    }
    if (repeat) {
        return brake;
    }
    return traverse(avoidance, line, now, left_mm, right_mm);
}
