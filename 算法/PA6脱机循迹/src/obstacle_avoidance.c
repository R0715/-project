#include "obstacle_avoidance.h"

enum {
    FRONT_TRIGGER_MM = 350,
    SIDE_TRIGGER_MM = 230,
    FRONT_SLOW_MM = 500,
    SIDE_SLOW_MM = 320,
    RELEASE_MARGIN_MM = 55,
    EMERGENCY_MM = 95,
    TURN_CLEARANCE_MM = 120,
    FREE_SIDE_MM = 320,
    DRIVE_FRONT_CLEARANCE_MM = 150,
    DRIVE_OUTER_CLEARANCE_MM = 130,
    SENSOR_TIMEOUT_MS = 700,
    SETTLE_MS = 120,
    CHECK_TIMEOUT_MS = 2100,
    TURN_TIMEOUT_MS = 2100,
    TRAVEL_TIMEOUT_MS = 7000,
    SAMPLE_GAP_MS = 10,
    CONFIRM_READINGS = 2,
    LEAVE_FRAMES = 3,
    REJOIN_FRAMES = 5,
    FOLLOW_LIMIT_PWM = 200,
    TURN_PWM = 220,
    DRIVE_PWM = 215,
    OPEN_PASS_PWM = 260,
    OPEN_PASS_FRONT_MM = 400,
    OPEN_PASS_OUTER_MM = 350,
    REJOIN_PWM = 180,
    HEADING_PWM_LIMIT = 40,

    /* V18 dimensions and initial settings for low-speed on-car calibration. */
    WHEEL_TRACK_MM = 147,
    OUT_YAW_MM = WHEEL_TRACK_MM * 733 / 1000, /* 42 degrees. */
    IN_YAW_MM = WHEEL_TRACK_MM * 471 / 1000,  /* 27 degrees. */
    YAW_TOLERANCE_MM = 5,
    OUTWARD_OFFSET_MM = 180,
    POSE_SCALE = 2000,       /* Two times mm, multiplied by 1000 for trig. */
    ARC_OUTER_PWM = 320,
    SINGLE_WHEEL_RADIUS_MM = (WHEEL_TRACK_MM + 1) / 2,
    MIN_TWO_WHEEL_RADIUS_MM = 250,
    MAX_ARC_RADIUS_MM = 320,
    ARC_FRONT_RESERVE_MM = 170,
    ARC_FRONT_MIN_MM = 215,
    ARC_SIDE_RESERVE_MM = 100,
    ARC_SIDE_MIN_MM = 225,
    FRONT_PROBE_X_MM = 44,
    SIDE_PROBE_X_MM = 35,
    SIDE_COS_PER_MILLE = 866,                 /* cos(30 degrees). */
    OBSTACLE_DEPTH_MM = 180,
    REAR_SWEEP_MM = 120,
    PASS_MARGIN_MM = 40,
    REJOIN_LIMIT_MM = 430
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
    }
    range->sample_ms = reading->sample_ms;
    range->seen = true;
    range->valid = reading->status == PA6_SONAR_CLEAR ||
                   (reading->status == PA6_SONAR_ECHO && reading->mm != 0u);
    range->mm = reading->status == PA6_SONAR_CLEAR ? UINT16_MAX : reading->mm;

    const uint16_t trigger = trigger_distance(sensor);
    if (!range->valid) {
        range->near_count = 0;
        range->clear_count = 0;
    } else if (range->mm <= trigger) {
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

static AvoidanceCommand enter(ObstacleAvoidance *avoidance, AvoidancePhase phase, uint32_t now,
                              int32_t left_mm, int32_t right_mm)
{
    avoidance->phase = phase;
    avoidance->phase_ms = now;
    avoidance->entry_left_mm = left_mm;
    avoidance->entry_right_mm = right_mm;
    avoidance->radius_mm = (phase == AVOID_TURN_OUT || phase == AVOID_TURN_IN) ?
                           MAX_ARC_RADIUS_MM : 0u;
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

static AvoidanceCommand hold_heading(int16_t pwm, int64_t error_mm)
{
    if (error_mm > HEADING_PWM_LIMIT / 4) {
        error_mm = HEADING_PWM_LIMIT / 4;
    } else if (error_mm < -HEADING_PWM_LIMIT / 4) {
        error_mm = -HEADING_PWM_LIMIT / 4;
    }
    const int16_t correction = (int16_t)(4 * error_mm);
    return drive((int16_t)(pwm + correction), (int16_t)(pwm - correction));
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

static uint16_t estimate_pass_mm(const ObstacleAvoidance *avoidance)
{
    /* From the front axle to the nearest observed surface, projected onto original heading. */
    uint32_t furthest_face_mm = 0;
    for (unsigned i = 0; i < sizeof avoidance->ranges / sizeof avoidance->ranges[0]; ++i) {
        const uint32_t mm = avoidance->ranges[i].mm;
        uint32_t projected;
        if (mm > (uint32_t)trigger_distance(i) + RELEASE_MARGIN_MM) {
            continue;
        }
        if (i == PA6_SONAR_FRONT) {
            projected = FRONT_PROBE_X_MM + mm;
        } else {
            projected = SIDE_PROBE_X_MM + mm * SIDE_COS_PER_MILLE / 1000u;
        }
        if (projected > furthest_face_mm) {
            furthest_face_mm = projected;
        }
    }
    if (furthest_face_mm == 0u) {
        furthest_face_mm = FRONT_PROBE_X_MM + FRONT_TRIGGER_MM;
    }
    return (uint16_t)(furthest_face_mm + OBSTACLE_DEPTH_MM + REAR_SWEEP_MM + PASS_MARGIN_MM);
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
    if (!blocked(avoidance) &&
        avoidance->ranges[PA6_SONAR_FRONT].mm > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
        avoidance->ranges[PA6_SONAR_LEFT].mm > SIDE_TRIGGER_MM + RELEASE_MARGIN_MM &&
        avoidance->ranges[PA6_SONAR_RIGHT].mm > SIDE_TRIGGER_MM + RELEASE_MARGIN_MM) {
        return enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
    }
    const uint16_t left = avoidance->ranges[PA6_SONAR_LEFT].mm;
    const uint16_t right = avoidance->ranges[PA6_SONAR_RIGHT].mm;
    if (within(avoidance, TURN_CLEARANCE_MM) || (left < FREE_SIDE_MM && right < FREE_SIDE_MM)) {
        return brake;
    }
    avoidance->side = left >= right ? -1 : 1;
    avoidance->entry_yaw_mm = (int64_t)left_mm - right_mm;
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;
    avoidance->forward_scaled = 0;
    avoidance->lateral_scaled = 0;
    avoidance->pass_mm = estimate_pass_mm(avoidance);
    avoidance->white_frames = 0;
    avoidance->left_line = false;
    avoidance->centered_frames = 0;
    return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
}

static uint16_t radius_limit(const ObstacleAvoidance *avoidance, int8_t direction,
                             uint32_t yaw_remaining_mm)
{
    const uint16_t front = avoidance->ranges[PA6_SONAR_FRONT].mm;
    const uint16_t side = avoidance->ranges[direction < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT].mm;
    if (front < ARC_FRONT_MIN_MM || side < ARC_SIDE_MIN_MM) {
        return 0u;
    }
    /* Arc length R * remaining_angle bounds the added forward displacement. */
    const uint32_t forward_limit = ((uint32_t)front - ARC_FRONT_RESERVE_MM) *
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

static AvoidanceCommand turn(ObstacleAvoidance *avoidance, int32_t error_mm, int8_t arc_direction,
                             AvoidancePhase next, uint32_t now, int32_t left_mm, int32_t right_mm)
{
    if (within(avoidance, TURN_CLEARANCE_MM)) {
        return brake;
    }
    if (error_mm >= -YAW_TOLERANCE_MM && error_mm <= YAW_TOLERANCE_MM) {
        return enter(avoidance, next, now, left_mm, right_mm);
    }
    const int8_t direction = error_mm > 0 ? 1 : -1;
    if (direction == arc_direction && avoidance->radius_mm != 0u) {
        const uint32_t remaining = (uint32_t)(direction * error_mm);
        const uint16_t limit = radius_limit(avoidance, direction, remaining);
        /* After the car yaws, a longer echo can mean the sensor has turned away. */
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
    const int16_t pwm = (int16_t)(direction * TURN_PWM);
    return drive(pwm, (int16_t)-pwm);
}

static bool update_pose(ObstacleAvoidance *avoidance, int32_t left_mm, int32_t right_mm,
                        int64_t yaw_mm)
{
    const int64_t last_yaw = (int64_t)avoidance->pose_left_mm - avoidance->pose_right_mm -
                             avoidance->entry_yaw_mm;
    if (yaw_mm < -WHEEL_TRACK_MM || yaw_mm > WHEEL_TRACK_MM) {
        return false;
    }
    const int64_t twice_delta_mm = (int64_t)left_mm - avoidance->pose_left_mm +
                                   (int64_t)right_mm - avoidance->pose_right_mm;
    /* Midpoint heading in milliradians. The polynomial is bounded to ±1 radian. */
    const int32_t angle = (int32_t)((yaw_mm + last_yaw) * 500 / WHEEL_TRACK_MM);
    const int32_t square = angle * angle / 1000;
    const int32_t cosine = 1000 - square / 2 + square * square / 24000;
    const int32_t sine = angle * (1000 - square / 6) / 1000;
    avoidance->forward_scaled += twice_delta_mm * cosine;
    avoidance->lateral_scaled += twice_delta_mm * sine;
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;
    return true;
}

static AvoidanceCommand traverse(ObstacleAvoidance *avoidance, const LineFollowResult *line,
                                 uint32_t now, int32_t left_mm, int32_t right_mm)
{
    const uint32_t elapsed = now - avoidance->phase_ms;
    const AvoidancePhase phase = avoidance->phase;
    const bool turning = phase == AVOID_TURN_OUT || phase == AVOID_ALIGN || phase == AVOID_TURN_IN;
    if (elapsed >= (turning ? TURN_TIMEOUT_MS : TRAVEL_TIMEOUT_MS)) {
        return stop(avoidance, phase == AVOID_REJOIN ? AVOID_LINE_TIMEOUT : AVOID_PHASE_TIMEOUT);
    }
    const int64_t measured_yaw = (int64_t)left_mm - right_mm - avoidance->entry_yaw_mm;
    if (!update_pose(avoidance, left_mm, right_mm, measured_yaw)) {
        return stop(avoidance, AVOID_PHASE_TIMEOUT);
    }
    const int32_t yaw_mm = (int32_t)measured_yaw;
    const int32_t outward = avoidance->side * OUT_YAW_MM;
    const int32_t inward = -avoidance->side * IN_YAW_MM;
    const int64_t forward_twice_mm = (int64_t)left_mm - avoidance->entry_left_mm +
                                     (int64_t)right_mm - avoidance->entry_right_mm;
    const unsigned outer = avoidance->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    if (within(avoidance, EMERGENCY_MM)) {
        avoidance->centered_frames = 0;
        return brake;
    }

    if (phase == AVOID_SHIFT_OUT || phase == AVOID_PASS) {
        if (line->black_mask != 0u) {
            avoidance->white_frames = 0;
        } else if (avoidance->white_frames < LEAVE_FRAMES && ++avoidance->white_frames == LEAVE_FRAMES) {
            avoidance->left_line = true;
        }
    }

    switch (phase) {
    case AVOID_TURN_OUT:
        return turn(avoidance, outward - yaw_mm, avoidance->side, AVOID_SHIFT_OUT, now, left_mm, right_mm);
    case AVOID_SHIFT_OUT:
        if (avoidance->side * avoidance->lateral_scaled >= OUTWARD_OFFSET_MM * POSE_SCALE) {
            return enter(avoidance, AVOID_ALIGN, now, left_mm, right_mm);
        }
        break;
    case AVOID_ALIGN:
        return turn(avoidance, -yaw_mm, 0, AVOID_PASS, now, left_mm, right_mm);
    case AVOID_PASS:
        if (avoidance->forward_scaled >= (int64_t)avoidance->pass_mm * POSE_SCALE) {
            return enter(avoidance, AVOID_TURN_IN, now, left_mm, right_mm);
        }
        break;
    case AVOID_TURN_IN:
        return turn(avoidance, inward - yaw_mm, (int8_t)-avoidance->side, AVOID_REJOIN,
                    now, left_mm, right_mm);
    case AVOID_REJOIN:
        if (forward_twice_mm >= 2 * REJOIN_LIMIT_MM || !avoidance->left_line) {
            return stop(avoidance, AVOID_LINE_TIMEOUT);
        }
        break;
    default:
        return stop(avoidance, AVOID_PHASE_TIMEOUT);
    }

    if (avoidance->ranges[PA6_SONAR_FRONT].mm <= DRIVE_FRONT_CLEARANCE_MM ||
        (phase != AVOID_REJOIN && avoidance->ranges[outer].mm <= DRIVE_OUTER_CLEARANCE_MM)) {
        avoidance->centered_frames = 0;
        return brake;
    }
    if (phase == AVOID_REJOIN) {
        const bool centered = line->status == LINE_FOLLOW_TRACKING &&
                              (line->black_mask & 0x18u) != 0u &&
                              line->error_mm >= -12.0f && line->error_mm <= 12.0f;
        if (!centered) {
            avoidance->centered_frames = 0;
        } else if (++avoidance->centered_frames >= REJOIN_FRAMES) {
            (void)enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
            return (AvoidanceCommand){ .action = AVOID_RESUME_TRACK };
        }
        return hold_heading(REJOIN_PWM, inward - yaw_mm);
    }
    const bool open_pass = phase == AVOID_PASS &&
                           avoidance->ranges[PA6_SONAR_FRONT].mm >= OPEN_PASS_FRONT_MM &&
                           avoidance->ranges[outer].mm >= OPEN_PASS_OUTER_MM;
    return hold_heading(open_pass ? OPEN_PASS_PWM : DRIVE_PWM,
                        (phase == AVOID_SHIFT_OUT ? outward : 0) - yaw_mm);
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
        if (blocked(avoidance) || within(avoidance, EMERGENCY_MM)) {
            return enter(avoidance, AVOID_CHECK, now, left_mm, right_mm);
        }
        return avoidance->ranges[PA6_SONAR_FRONT].mm <= FRONT_SLOW_MM ||
               avoidance->ranges[PA6_SONAR_LEFT].mm <= SIDE_SLOW_MM ||
               avoidance->ranges[PA6_SONAR_RIGHT].mm <= SIDE_SLOW_MM ? slow : follow;
    }
    if (avoidance->phase == AVOID_CHECK) {
        return check_obstacle(avoidance, now, left_mm, right_mm);
    }
    /* The caller supplies one gray frame per step. Duplicates cannot confirm a line. */
    if (repeat) {
        return brake;
    }
    return traverse(avoidance, line, now, left_mm, right_mm);
}
