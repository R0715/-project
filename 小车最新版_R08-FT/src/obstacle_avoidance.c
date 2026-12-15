#include "obstacle_avoidance.h"
#include "speed_profile.h"

#ifndef EARLY_PASS_LOCK
#define EARLY_PASS_LOCK 1
#endif

enum {
    FRONT_TRIGGER_MM = 230,
    SIDE_TRIGGER_MM = 160,
    FRONT_SLOW_MM = 380,
    APPROACH_MM = 550,
    APPROACH_HOLD_MS = 1100,
    APPROACH_SIDE_MM = 200,
    APPROACH_RECHECK_MM = 180,
    APPROACH_YAW_MM = 45, /* ~18 degrees maximum change since the echo. */
    SIDE_SLOW_MM = 300,
    RELEASE_MARGIN_MM = 45,
    HARD_CONTACT_MM = 50,
    EMERGENCY_MM = 95,
    FRONT_IMMEDIATE_MM = 200,
    SIDE_IMMEDIATE_MM = 145,
    CLOSE_HOLD_MM = 140,
    CLOSE_HOLD_MS = 450,
    SIDE_NEAR_MEM_MM = 240,
    SIDE_MEMORY_MS = 450,
    SCAN_SIDE_SKIP_MM = 220,
    SIDE_PREFERENCE_MARGIN_MM = 150,
    FREE_SIDE_MM = 250,
    DRIVE_FRONT_CLEARANCE_MM = 160,
    DRIVE_OUTER_CLEARANCE_MM = 130,
    DYNAMIC_OUT_FRONT_MM = 240,
    OBSTACLE_HUG_MIN_MM = 185,
    OBSTACLE_HUG_CLEAR_MM = 240,
    SENSOR_TIMEOUT_MS = 1500,
    SETTLE_MS = 120,
    CHECK_TIMEOUT_MS = 2100,
    SCAN_TIMEOUT_MS = 5000,
    TURN_TIMEOUT_MS = 2500,
    TRAVEL_TIMEOUT_MS = 9000,
    SAMPLE_GAP_MS = 10,
    BIAS_WINDOW_MS = 20,
    CURVE_BIAS_THRESHOLD = 180,
    CURVE_BIAS_LIMIT = 4000,
    LINE_BIAS_THRESHOLD = 96,
    SCAN_DWELL_MS = 185,
    SCAN_SETTLE_MS = 75,
    SCAN_CENTER_TOL_MM = 18, /* ~7 degrees on the 147 mm track. */
    SCAN_TRIM_MS = 70,
    SCAN_TRIM_PWM = 190,
    SCAN_NEAR_DELTA_MM = 25,
    SCAN_PWM = 240,
    SCAN_MIN_FRONT_MM = 115,
    CONFIRM_READINGS = 2,
    LEAVE_FRAMES = 3,
    REJOIN_FRAMES = 2,
    CENTER_MIN_MS = 20,
    SWEEP_CENTER_MS = 35, /* Let the bar rotate past first contact before probing. */
    TEXT_BLANK_MS = 45,
    VERIFY_SETTLE_MS = 45, /* Minimum brake settle time before verify counts forward motion. */
    VERIFY_SETTLE_MAX_MS = 100, /* Wait up to 100 ms for a -215 PWM wheel to stop before failing. */
    VERIFY_WIDE_WINDOW_MS = 260, /* Brief post-brake window to recover from a 4-bit oblique coast shift. */
    VERIFY_WIDE_WINDOW_MM = 24,
    VERIFY_WIDE_MAX_MS = 140, /* Maximum continuous 4-bit duration before rejecting as wide dark/calligraphy. */
    VERIFY_WIDE_MAX_MM = 18,
    VERIFY_PWM = 220, /* Match the stable alignment speed so real mat rolling does not stall during 30 mm verify. */
    VERIFY_DISTANCE_MM = 30,
    PASS_STRIPE_MM = 56, /* Early PASS can cross printed artwork before the track. */
    VERIFY_EXTRA_MM = 20,
    VERIFY_EXTRA_MS = 200,
    VERIFY_TURN_YAW_MM = 8, /* ~3 degrees of measured steering in the stripe direction. */
    VERIFY_TURN_MIN_MM = 48, /* Confirm 18 mm more after a substantial turn. */
    VERIFY_TURN_TOTAL_MM = 80,
    VERIFY_TURN_MS = 450,
    VERIFY_EDGE_MIN_MM = 8,
    EDGE_OUTER_PWM = 220,
    VERIFY_GAP_MM = 5,
    VERIFY_GAP_MS = 80,
    VERIFY_COVERAGE_PERCENT = 85,
    VERIFY_TIMEOUT_MS = 2000,
    VERIFY_STEP_MAX_MM = 10,
    BAND_MIN_MM = 12,
    BAND_MAX_MM = 36,
    FOLLOW_LIMIT_PWM = 220,
    TURN_PWM = 255,
    PIVOT_MIN_PWM = 215,
    PIVOT_SLOW_ERR_MM = 38,
    DYNAMIC_PIVOT_PWM = 225,
    DYNAMIC_PIVOT_STEP_MM = 8,
    OPEN_PASS_FRONT_MM = 400,
    OPEN_PASS_OUTER_MM = 350,
    CONTACT_PWM = 190,
    HEADING_PWM_LIMIT = 95,
    REJOIN_HEADING_PWM_LIMIT = 95,
    HEADING_GAIN = 8,
    AVOID_PWM_MAX = 480,

    /* V18 dimensions & progressive curve-safe dynamic arc-orbit parameters. */
    WHEEL_TRACK_MM = 147,
    YAW_SCALE = 1000,
    SCAN_YAW_MM = WHEEL_TRACK_MM * 838 / 1000,            /* ~48 degrees in-place scan. */
    OUT_YAW_SMALL_MM = WHEEL_TRACK_MM * 489 / 1000,       /* ~28 degrees gentle initial pivot. */
    OUT_YAW_MED_MM = WHEEL_TRACK_MM * 733 / 1000,         /* ~42 degrees medium initial pivot. */
    OUT_YAW_CLOSE_MM = WHEEL_TRACK_MM * 1222 / 1000,      /* ~70 degrees close face-hug pivot (no reverse). */
    MAX_OUTWARD_YAW_MM = WHEEL_TRACK_MM * 1350 / 1000,    /* ~77 degrees outward safety cap. */
    MAX_INWARD_YAW_MM = WHEEL_TRACK_MM * 1200 / 1000,     /* ~69 degrees inward cap on straight tracks. */
    MAX_INWARD_CURVE_YAW_MM = WHEEL_TRACK_MM * 2400 / 1000, /* ~137 degrees cap after curving past 140 mm in REJOIN. */
    CURVE_EXPAND_START_MM = 140,
    CURVE_EXPAND_SPAN_MM = 160,
    REJOIN_FORWARD_YAW_MM = WHEEL_TRACK_MM * 350 / 1000,  /* ~20 degrees max yaw for instant track resume. */
    ALIGN_LOCK_YAW_MM = WHEEL_TRACK_MM * 1222 / 1000,     /* 70 degrees max yaw for straight-track align lock. */
    ALIGN_CURVE_LOCK_YAW_MM = WHEEL_TRACK_MM * 2500 / 1000, /* ~143 degrees max yaw after curved rejoin (>137 deg curve orbit). */
    YAW_TOLERANCE_MM = 6,
    SHIFT_OUT_CLEAR_MM = 80,                              /* Short slow creep past front before dynamic PASS. */
    SHIFT_OUT_CLOSE_CLEAR_MM = 115,                       /* Longer initial creep after emergency close pivot. */
    DYNAMIC_OUT_RADIUS_MM = 215,                          /* Responsive outward steering when front/inner tight. */
    ORBIT_RADIUS_MM = 230,                                /* Controlled inward arc around obstacle. */
    HUG_OUT_RADIUS_MM = 340,                              /* Gentle outward push if inner sonar too close. */
    REJOIN_ARC_RADIUS_MM = 245,                           /* Continuous inward arc back to track. */
    MIN_CLEAR_LATERAL_MM = 120,                           /* Minimum lateral clearance before curving inward. */
    PASS_INWARD_FALLBACK_ARC_MM = 190,
    MIN_REACQUIRE_ARC_MM = 150,                           /* Minimum orbit arc before re-accepting black line. */
    PASS_MIN_ARC_MM = 130,                                /* Guard 30-deg side sonar from leaving PASS too early. */
    PASS_MAX_ARC_MM = 900,
    REJOIN_LIMIT_MM = 1500,
    RECENT_STRIPE_MS = 250,
    REJOIN_GRACE_MS = 1800,
    REJOIN_GRACE_MM = 250,
    RESCUE_LIMIT_MS = 5000,
    RESCUE_LIMIT_MM = 500,

    POST_BYPASS_MIN_MM = 250,                             /* Soft-handoff slow tracking for first 25 cm. */
    POST_BYPASS_REARM_MIN_MM = 120,                       /* Minimum travel before early old-side clear re-arms. */
    POST_BYPASS_MAX_MM = 600,                             /* Force full old-side re-arm after 60 cm. */
    ALIGN_TIMEOUT_MS = 4000,
    ALIGN_FAST_LOCK_MM = 50,
    ALIGN_ADVANCE_MM = 76,
    ALIGN_ENTRY_LIMIT_MM = 130,
    LATE_ALIGN_LIMIT_MM = ALIGN_ADVANCE_MM + 20,
    LATE_ALIGN_LIMIT_MS = 1500,
    ALIGN_LOST_AFTER_MM = 12,
    ALIGN_TURN_PWM = 215,
    ALIGN_TRIM_PWM = 190,
    MAX_DARK_FLOOR_RETRIES = 2,
    ALIGN_SWEEP1_MM = WHEEL_TRACK_MM * 1350 / 1000,        /* ~77 deg in-place alignment toward track. */
    ALIGN_TRIM_MM = WHEEL_TRACK_MM * 350 / 1000,          /* ~20 deg maximum backtrack to a known stripe. */
    ALIGN_TRIM_MARGIN_MM = 10                            /* ~4 degrees beyond the last centered reading. */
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

static uint16_t recent_near_mm(const AvoidanceRange *range, uint32_t now)
{
    return range->near_mm != 0u && now - range->near_sample_ms < SIDE_MEMORY_MS
               ? range->near_mm : UINT16_MAX;
}

static void reset_range_filters(ObstacleAvoidance *avoidance)
{
    for (unsigned i = 0u; i < sizeof avoidance->ranges / sizeof avoidance->ranges[0]; ++i) {
        avoidance->ranges[i].history_count = 0u;
        avoidance->ranges[i].history_idx = 0u;
        avoidance->ranges[i].near_mm = 0u;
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
    if (raw_mm <= SIDE_NEAR_MEM_MM) {
        range->near_mm = raw_mm;
        range->near_sample_ms = reading->sample_ms;
    }
    range->history[range->history_idx] = raw_mm;
    range->history_idx = (uint8_t)((range->history_idx + 1u) % 3u);
    if (range->history_count < 3u) {
        ++range->history_count;
        range->mm = raw_mm;
    } else {
        range->mm = median3_u16(range->history[0], range->history[1], range->history[2]);
    }

    /* Update confirmation hysteresis from the fresh echo so 2nd echo confirms without median lag. */
    if (raw_mm <= trigger) {
        range->clear_count = 0;
        if (range->near_count < CONFIRM_READINGS && ++range->near_count == CONFIRM_READINGS) {
            range->blocked = true;
        }
    } else {
        range->near_count = 0;
        if (raw_mm <= trigger + RELEASE_MARGIN_MM) {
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

static const char *direct_trigger(const ObstacleAvoidance *a)
{
    /* Log the first satisfied criterion, including a latched hysteresis hit
     * whose current raw distance may have moved outside the trigger range. */
    if (a->ranges[PA6_SONAR_FRONT].blocked) return "BLOCK_F";
    if (a->ranges[PA6_SONAR_LEFT].blocked) return "BLOCK_L";
    if (a->ranges[PA6_SONAR_RIGHT].blocked) return "BLOCK_R";
    if (effective_range_mm(&a->ranges[PA6_SONAR_FRONT]) <= FRONT_IMMEDIATE_MM) return "NEAR_F";
    if (effective_range_mm(&a->ranges[PA6_SONAR_LEFT]) <= SIDE_IMMEDIATE_MM) return "NEAR_L";
    if (effective_range_mm(&a->ranges[PA6_SONAR_RIGHT]) <= SIDE_IMMEDIATE_MM) return "NEAR_R";
    return 0;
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
        avoidance->ranges[i].near_mm = 0u;
    }
}

static AvoidanceCommand enter(ObstacleAvoidance *avoidance, AvoidancePhase phase, uint32_t now,
                              int32_t left_mm, int32_t right_mm)
{
    if (phase == AVOID_CHECK) {
        avoidance->route_pin = avoidance->preset_pin = 0;
        const int64_t travel = ((int64_t)left_mm - avoidance->handoff_left) +
                               ((int64_t)right_mm - avoidance->handoff_right);
        avoidance->repeat_check = avoidance->last_side && now - avoidance->handoff_ms <= 1100u &&
                                  travel >= 0 && travel <= 700;
        avoidance->visual_used = false;
        avoidance->preset_confirmed = avoidance->preset_used = false;
        avoidance->visual_bypass = 0;
    }
    if (phase == AVOID_RESCUE) {
        avoidance->edge_dir = 0;
        avoidance->contact = (RescueContact){0};
        avoidance->cross.active = avoidance->cross.advancing = false;
        avoidance->cross.dark_samples = 0;
        avoidance->rescue_twice = avoidance->retries = 0;
        avoidance->rescue_start = now;
        avoidance->rescue_turn = avoidance->attempts = 0;
        avoidance->rescue_left = left_mm;
        avoidance->rescue_right = right_mm;
    }
    avoidance->phase = phase;
    if (phase != AVOID_FOLLOW) avoidance->approach_seen = false;
    avoidance->phase_ms = now;
    avoidance->entry_left_mm = left_mm;
    avoidance->entry_right_mm = right_mm;
    avoidance->radius_mm = 0u;
    if (phase == AVOID_FOLLOW) {
        avoidance->check_trigger = 0;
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

static AvoidanceCommand hold_heading(int16_t pwm, int64_t error_mm, int16_t correction_limit)
{
    int32_t eff_limit = correction_limit;
    if (pwm > 295 && eff_limit > 0) {
        eff_limit = (eff_limit * (int32_t)pwm + 147) / 295;
        if (eff_limit > 145) eff_limit = 145;
    }
    int64_t correction = HEADING_GAIN * error_mm;
    if (correction > eff_limit) {
        correction = eff_limit;
    } else if (correction < -eff_limit) {
        correction = -eff_limit;
    }
    int32_t left = (int32_t)pwm + (int32_t)correction;
    int32_t right = (int32_t)pwm - (int32_t)correction;
    if (left >= 0 && right >= 0) {
        const int32_t peak = left > right ? left : right;
        if (peak > AVOID_PWM_MAX) {
            /* Scale both wheels proportionally so outer saturation preserves the arc radius. */
            left = left * AVOID_PWM_MAX / peak;
            right = right * AVOID_PWM_MAX / peak;
        }
    }
    return drive(clamp_pwm(left), clamp_pwm(right));
}

static int32_t initial_out_yaw_mm(uint16_t front_mm, uint16_t inner_mm)
{
    if (front_mm < 115u || inner_mm < 95u) {
        return OUT_YAW_CLOSE_MM;
    }
    if (front_mm < 185u || inner_mm < 130u) {
        return OUT_YAW_MED_MM;
    }
    return OUT_YAW_SMALL_MM;
}

static bool is_approach_trigger(const ObstacleAvoidance *avoidance)
{
    const char *trigger = avoidance->check_trigger;
    return trigger != 0 && trigger[0] == 'A' && trigger[1] == 'P';
}

static uint16_t min_recorded_u16(uint16_t recorded, uint16_t candidate)
{
    return (recorded == 0u || candidate < recorded) ? candidate : recorded;
}

static uint16_t sensor_peek_mm(const ObstacleAvoidance *avoidance, unsigned sensor,
                               uint32_t now, uint32_t since_ms)
{
    const AvoidanceRange *range = &avoidance->ranges[sensor];
    if (!range->valid || now - range->sample_ms > AVOIDANCE_RANGE_MAX_AGE_MS ||
        now - range->sample_ms >= now - since_ms) {
        return UINT16_MAX;
    }
    return min_u16(range->mm, range->raw_mm);
}

static void record_scan_echoes(ObstacleAvoidance *avoidance, int32_t yaw_mm,
                               uint32_t now, uint32_t since_ms)
{
    const int32_t wing_yaw = (int32_t)(SCAN_YAW_MM / 2);
    const uint16_t front = sensor_peek_mm(avoidance, PA6_SONAR_FRONT, now, since_ms);
    if (yaw_mm < -wing_yaw) {
        const uint16_t right = sensor_peek_mm(avoidance, PA6_SONAR_RIGHT, now, since_ms);
        const uint16_t sweep = min_u16(front, right);
        if (sweep < UINT16_MAX) {
            avoidance->scan_left_front_mm =
                min_recorded_u16(avoidance->scan_left_front_mm, sweep);
        }
    } else if (yaw_mm > wing_yaw) {
        const uint16_t left = sensor_peek_mm(avoidance, PA6_SONAR_LEFT, now, since_ms);
        const uint16_t sweep = min_u16(front, left);
        if (sweep < UINT16_MAX) {
            avoidance->scan_right_front_mm =
                min_recorded_u16(avoidance->scan_right_front_mm, sweep);
        }
    } else if (front < UINT16_MAX) {
        avoidance->scan_center_front_mm =
            min_recorded_u16(avoidance->scan_center_front_mm, front);
    }
}

static AvoidanceCommand enter_scan(ObstacleAvoidance *avoidance, uint32_t now,
                                   int32_t left_mm, int32_t right_mm,
                                   uint16_t front_hint, uint16_t left, uint16_t right)
{
    avoidance->pass_mm = front_hint > 400u ? 400u : front_hint;
    /* An approach-only recheck branches before normal CHECK selection.
     * Never pivot about the previous obstacle's wheel differential. */
    avoidance->entry_yaw_mm = (int64_t)left_mm - right_mm;
    avoidance->scan_stage = 0u;
    avoidance->scan_trims = 0u;
    avoidance->scan_line_hint = 0;
    avoidance->scan_dwell_ms = now;
    avoidance->scan_left_front_mm = UINT16_MAX;
    avoidance->scan_right_front_mm = UINT16_MAX;
    avoidance->scan_center_front_mm = UINT16_MAX;
    avoidance->scan_left_side_mm = left;
    avoidance->scan_right_side_mm = right;
    return enter(avoidance, AVOID_SCAN, now, left_mm, right_mm);
}

/* Index zero is ordinary sonar / live vision / legacy unnumbered PRESET.
 * Retain the baseline for pins without evidence of a trajectory mismatch. */
typedef struct { uint16_t pass_radius, rejoin_radius; int16_t pass_cap, rejoin_cap; } PinPath;
static const PinPath paths[] = {
    {ORBIT_RADIUS_MM, REJOIN_ARC_RADIUS_MM, 415, 355},
    {250, 270, 275, 235}, /* Pin 1: gentler inward arc, slower crossing. */
    {ORBIT_RADIUS_MM, REJOIN_ARC_RADIUS_MM, 415, 355},
    {ORBIT_RADIUS_MM, REJOIN_ARC_RADIUS_MM, 415, 355},
    {ORBIT_RADIUS_MM, REJOIN_ARC_RADIUS_MM, 415, 355}
};

static AvoidanceCommand enter_turn_out(ObstacleAvoidance *avoidance, int8_t side, uint16_t front_mm,
                                       uint32_t now, int32_t left_mm, int32_t right_mm)
{
    const unsigned inner_sensor = side < 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
    const uint16_t inner_mm = min_u16(
        recent_close_mm(&avoidance->ranges[inner_sensor], now),
        effective_range_mm(&avoidance->ranges[inner_sensor]));
    const uint16_t clamped_front = front_mm > 400u ? 400u : front_mm;
    avoidance->route_pin = avoidance->preset_used ? avoidance->preset_pin : 0;
    avoidance->edge_tried = false;
    avoidance->edge_dir = avoidance->last_side = 0;
    avoidance->side = side;
    avoidance->rescue_exit = 0;
    avoidance->failed_align = 0;
    avoidance->steep_miss = false;
    avoidance->outward_start = 0;
    avoidance->check = (RejoinCheck){0};
    avoidance->pass_mm = min_u16(clamped_front, inner_mm);
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;
    avoidance->target_yaw_scaled = (int64_t)side * initial_out_yaw_mm(front_mm, inner_mm) * YAW_SCALE;
    avoidance->orbit_arc_twice_mm = 0;
    avoidance->forward_scaled = 0;
    avoidance->lateral_scaled = 0;
    avoidance->rejoin_travel_mm = 0u;
    avoidance->white_frames = 0u;
    avoidance->left_line = false;
    avoidance->centered_frames = 0u;
    avoidance->contact_frames = 0u;
    avoidance->align_start_yaw_mm = 0;
    avoidance->align_stage = 0u;
    avoidance->dark_floor_retries = 0u;
    reset_range_filters(avoidance);
    return enter(avoidance, AVOID_TURN_OUT, now, left_mm, right_mm);
}

static int64_t sin_per_mille(int64_t angle_mrad)
{
    const int64_t pi_mrad = 3142;
    const int64_t two_pi_mrad = 6283;
    while (angle_mrad > pi_mrad) {
        angle_mrad -= two_pi_mrad;
    }
    while (angle_mrad < -pi_mrad) {
        angle_mrad += two_pi_mrad;
    }
    int64_t sign = 1;
    if (angle_mrad < 0) {
        sign = -1;
        angle_mrad = -angle_mrad;
    }
    const int64_t q = angle_mrad * (pi_mrad - angle_mrad);
    const int64_t den = 5 * pi_mrad * pi_mrad - 4 * q;
    return sign * (1000 * 16 * q) / den;
}

static int64_t cos_per_mille(int64_t angle_mrad)
{
    return sin_per_mille(angle_mrad + 1571);
}

static void update_dead_reckoning(ObstacleAvoidance *avoidance, int64_t delta_twice, int64_t measured_yaw)
{
    if (delta_twice == 0) {
        return;
    }
    const int64_t theta_mrad = measured_yaw * 1000 / WHEEL_TRACK_MM;
    avoidance->forward_scaled += delta_twice * cos_per_mille(theta_mrad) / 2;
    avoidance->lateral_scaled += delta_twice * sin_per_mille(theta_mrad) / 2;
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
    /* Always brake immediately. Recheck a lone echo from the previous
     * obstacle only while stationary. Never suppress a persistent return. */
    if (avoidance->repeat_check) {
        const unsigned old = avoidance->last_side > 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
        const unsigned other = avoidance->last_side > 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
        const AvoidanceRange *r = &avoidance->ranges[old];
        if (effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]) > FRONT_TRIGGER_MM &&
            effective_range_mm(&avoidance->ranges[other]) >= FREE_SIDE_MM &&
            effective_range_mm(r) > EMERGENCY_MM && effective_range_mm(r) <= SIDE_TRIGGER_MM &&
            (elapsed < 240u || now - r->sample_ms >= elapsed - 180u)) return brake;
    }
    const uint16_t recent_left = recent_close_mm(&avoidance->ranges[PA6_SONAR_LEFT], now);
    const uint16_t recent_front = recent_close_mm(&avoidance->ranges[PA6_SONAR_FRONT], now);
    const uint16_t recent_right = recent_close_mm(&avoidance->ranges[PA6_SONAR_RIGHT], now);
    if (avoidance->ranges[PA6_SONAR_FRONT].raw_mm > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
        avoidance->ranges[PA6_SONAR_LEFT].raw_mm > SIDE_TRIGGER_MM + RELEASE_MARGIN_MM &&
        avoidance->ranges[PA6_SONAR_RIGHT].raw_mm > SIDE_TRIGGER_MM + RELEASE_MARGIN_MM) {
        if (recent_left != UINT16_MAX || recent_front != UINT16_MAX ||
            recent_right != UINT16_MAX || blocked(avoidance) ||
            avoidance->ranges[PA6_SONAR_FRONT].mm <= FRONT_TRIGGER_MM + RELEASE_MARGIN_MM ||
            avoidance->ranges[PA6_SONAR_LEFT].mm <= SIDE_TRIGGER_MM + RELEASE_MARGIN_MM ||
            avoidance->ranges[PA6_SONAR_RIGHT].mm <= SIDE_TRIGGER_MM + RELEASE_MARGIN_MM) {
            return brake;
        }
        if (is_approach_trigger(avoidance) && avoidance->approach_range_mm <= 320u) {
            const uint16_t left = effective_range_mm(&avoidance->ranges[PA6_SONAR_LEFT]);
            const uint16_t right = effective_range_mm(&avoidance->ranges[PA6_SONAR_RIGHT]);
            /* A mapped obstacle can replace the sweep, never CHECK or clearance.
             * Only a recent approach that would otherwise trigger a scan qualifies. */
            if (avoidance->preset_confirmed && avoidance->visual_bypass &&
                avoidance->approach_range_mm > 0u &&
                now - avoidance->approach_ms < APPROACH_HOLD_MS) {
                const unsigned outer = avoidance->visual_bypass < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
                const AvoidanceRange *lane = &avoidance->ranges[outer];
                if (min_u16(effective_range_mm(lane), recent_near_mm(lane, now)) < FREE_SIDE_MM)
                    return brake;
                avoidance->entry_yaw_mm = (int64_t)left_mm - right_mm;
                avoidance->preset_used = avoidance->visual_used = true;
                return enter_turn_out(avoidance, avoidance->visual_bypass,
                                      avoidance->approach_range_mm, now, left_mm, right_mm);
            }
            return enter_scan(avoidance, now, left_mm, right_mm,
                              avoidance->approach_range_mm, left, right);
        }
        return enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
    }
    const uint16_t front_now = effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]);
    const uint16_t left = min_u16(
        min_u16(recent_left, recent_near_mm(&avoidance->ranges[PA6_SONAR_LEFT], now)),
        effective_range_mm(&avoidance->ranges[PA6_SONAR_LEFT]));
    const uint16_t right = min_u16(
        min_u16(recent_right, recent_near_mm(&avoidance->ranges[PA6_SONAR_RIGHT], now)),
        effective_range_mm(&avoidance->ranges[PA6_SONAR_RIGHT]));
    const bool left_free = left >= FREE_SIDE_MM;
    const bool right_free = right >= FREE_SIDE_MM;
    /* Reversing is forbidden by rule: only hold in brake if both sides lack space. */
    if (!left_free && !right_free) {
        return brake;
    }

    avoidance->entry_yaw_mm = (int64_t)left_mm - right_mm;

    /* Never promote an approach-memory or transient echo into a bypass.
     * Side is relative to the stripe. Sonar retains the clearance veto. */
    if (avoidance->visual_bypass &&
        (front_now <= FRONT_TRIGGER_MM || effective_range_mm(&avoidance->ranges[PA6_SONAR_LEFT]) <= SIDE_TRIGGER_MM ||
         effective_range_mm(&avoidance->ranges[PA6_SONAR_RIGHT]) <= SIDE_TRIGGER_MM)) {
        if (!(avoidance->visual_bypass < 0 ? left_free : right_free)) return brake;
        avoidance->preset_used = avoidance->preset_confirmed;
        avoidance->visual_used = true;
        return enter_turn_out(avoidance, avoidance->visual_bypass, front_now, now, left_mm, right_mm);
    }
    /* Turn away from blocked/close obstacle side first; when both sides clear, prefer curve inside on ties. */
    if (left_free && !right_free) {
        return enter_turn_out(avoidance, -1, front_now, now, left_mm, right_mm);
    }
    if (right_free && !left_free) {
        return enter_turn_out(avoidance, 1, front_now, now, left_mm, right_mm);
    }
    if (left < SCAN_SIDE_SKIP_MM && (uint32_t)right > (uint32_t)left + 150u) {
        return enter_turn_out(avoidance, 1, front_now, now, left_mm, right_mm);
    }
    if (right < SCAN_SIDE_SKIP_MM && (uint32_t)left > (uint32_t)right + 150u) {
        return enter_turn_out(avoidance, -1, front_now, now, left_mm, right_mm);
    }
    if (front_now < SCAN_MIN_FRONT_MM || left < SCAN_SIDE_SKIP_MM || right < SCAN_SIDE_SKIP_MM) {
        const uint16_t l_local = left > 500u ? 500u : left;
        const uint16_t r_local = right > 500u ? 500u : right;
        int8_t chosen_side;
        if (l_local >= (uint32_t)r_local + 70u) {
            chosen_side = -1;
        } else if (r_local >= (uint32_t)l_local + 70u) {
            chosen_side = 1;
        } else if (avoidance->curve_bias <= -CURVE_BIAS_THRESHOLD &&
                   avoidance->line_bias <= LINE_BIAS_THRESHOLD / 2) {
            chosen_side = -1;
        } else if (avoidance->curve_bias >= CURVE_BIAS_THRESHOLD &&
                   avoidance->line_bias >= -LINE_BIAS_THRESHOLD / 2) {
            chosen_side = 1;
        } else {
            chosen_side = left >= right ? -1 : 1;
        }
        return enter_turn_out(avoidance, chosen_side, front_now, now, left_mm, right_mm);
    }

    if (front_now > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
        left >= FREE_SIDE_MM && right >= FREE_SIDE_MM) {
        /* Transient raw echo or recent close hold while median readings are clear: keep braking
         * rather than launching a blind in-place scan on an empty corridor. */
        return brake;
    }

    /* No clear bypass side: scan both directions and return to the starting heading. */
    return enter_scan(avoidance, now, left_mm, right_mm, front_now, left, right);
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
    if (effective_range_mm(&avoidance->ranges[outer]) <= EMERGENCY_MM) {
        return brake;
    }
    if (error_mm >= -YAW_TOLERANCE_MM && error_mm <= YAW_TOLERANCE_MM) {
        reset_range_filters(avoidance);
        return enter(avoidance, AVOID_SHIFT_OUT, now, left_mm, right_mm);
    }
    const int8_t direction = error_mm > 0 ? 1 : -1;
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
    return !line_mask_split(line->black_mask) && black_count >= 1u && black_count <= 5u;
}

/* Contact, centered acquisition and rolling verification are separate decisions.
 * Unfiltered CH1..CH8 stay authoritative even if normal tracking selected a run. */
static bool centered_long_enough(ObstacleAvoidance *a, const LineFollowResult *line,
                                  uint32_t now, bool heading_ok)
{
    const float change = line->error_mm - a->check.previous_mm;
    if (!heading_ok || a->check.blanked || line->status != LINE_FOLLOW_TRACKING ||
        line_mask_split(line->black_mask) || count_black_channels(line->black_mask) > 3u ||
        !(line->black_mask & 0x3cu) || (line->black_mask & 0x81u) ||
        line->error_mm < -18.0f || line->error_mm > 18.0f) {
        a->centered_frames = 0u;
        return false;
    }
    if (!a->centered_frames || change < -VERIFY_JUMP_MM || change > VERIFY_JUMP_MM) {
        a->centered_frames = 0u;
        a->check.center_ms = now;
    }
    a->check.previous_mm = line->error_mm;
    ++a->centered_frames;
    const unsigned dwell = a->phase == AVOID_ALIGN && a->align_stage != 0u
                             ? SWEEP_CENTER_MS : CENTER_MIN_MS;
    return now - a->check.center_ms >= dwell && a->centered_frames >= 3u;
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
    /* A failed pivot must not immediately steer back to its pre-pivot yaw.
     * Preserve the original distance, clock and bypass side. */
    if ((a->phase == AVOID_ALIGN || a->phase == AVOID_VERIFY) && a->align_stage != 0u) {
        a->target_yaw_scaled =
            ((int64_t)a->pose_left_mm - a->pose_right_mm - a->entry_yaw_mm) * YAW_SCALE;
    }
    if (EARLY_PASS_LOCK && a->check.search == AVOID_PASS && a->phase == AVOID_VERIFY) {
        /* Keep the pre-contact arc and its clock. Do not relock on the
         * same stroke while the bar is still sweeping across it. */
        a->check.suppress = true;
        a->check.reject_ms = now;
        a->check.reject_left = a->pose_left_mm;
        a->check.reject_right = a->pose_right_mm;
    }
    if (a->check.search == AVOID_REJOIN && (a->check.broad || a->phase == AVOID_VERIFY)) {
        if (a->failed_align < 255) ++a->failed_align;
        if (a->phase == AVOID_ALIGN && a->align_stage &&
            -a->side * a->align_start_yaw_mm > 260) a->steep_miss = true;
    }
    a->phase = a->check.search;
    a->phase_ms = a->check.search_ms;
    a->entry_left_mm = a->check.search_left;
    a->entry_right_mm = a->check.search_right;
    a->contact_frames = a->centered_frames = 0u;
    a->check.blanked = true;
    a->check.noise_ms = now;
    a->check.band = a->check.broad = false;
    a->align_stage = 0u;
    return brake;
}

static AvoidanceCommand begin_verify(ObstacleAvoidance *a, const LineFollowResult *line,
                                     uint32_t now, int32_t left, int32_t right)
{
    if (a->phase != AVOID_ALIGN && a->phase != AVOID_VERIFY) remember_search(a);
    RejoinCheck *c = &a->check;
    c->correcting = c->turned = false;
    c->early = EARLY_PASS_LOCK && c->search == AVOID_PASS && a->left_line &&
               a->orbit_arc_twice_mm >= 2 * (MIN_REACQUIRE_ARC_MM + 40);
    c->converged = false;
    c->best_offset = 0;
    c->saw_gap = false;
    c->verify_exit = "STOP";
    c->gap = false;
    c->gap_twice = c->missed_twice = c->travel_twice = 0u;
    c->wide_shift = false;
    c->wide_ms = 0u;
    c->wide_travel = 0u;
    c->start_left = left;
    c->start_right = right;
    c->previous_mm = line->error_mm;
    a->centered_frames = a->contact_frames = 0u;
    return enter(a, AVOID_VERIFY, now, left, right);
}

static AvoidanceCommand reject_verify(ObstacleAvoidance *a, uint32_t now, const char *reason)
{
    a->edge_dir = 0;
    a->check.verify_exit = reason;
    if (a->check.search == AVOID_RESCUE && a->retries < UINT8_MAX) ++a->retries;
    return resume_search(a, now);
}

/* Steer by measured stripe position, independently of the bypass side. */
static AvoidanceCommand edge_drive(float error)
{
    return error < 0.0f ? drive(0, EDGE_OUTER_PWM) : drive(EDGE_OUTER_PWM, 0);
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
    if (now - a->phase_ms >= VERIFY_TIMEOUT_MS ||
        (c->search == AVOID_PASS && now - c->search_ms >= TRAVEL_TIMEOUT_MS)) {
        c->verify_exit = "TIMEOUT";
        if (c->search == AVOID_RESCUE) return reject_verify(a, now, "TIMEOUT");
        return stop(a, AVOID_LINE_TIMEOUT);
    }
    if (c->search != AVOID_RESCUE &&
        (effective_range_mm(&a->ranges[PA6_SONAR_FRONT]) <= DRIVE_FRONT_CLEARANCE_MM ||
         effective_range_mm(&a->ranges[outer]) <= DRIVE_OUTER_CLEARANCE_MM ||
         effective_range_mm(&a->ranges[inner]) <= HARD_CONTACT_MM))
        return reject_verify(a, now, "RANGE");
    if (line_mask_split(line->black_mask))
        return reject_verify(a, now, "SPLIT");

    /* Wait for reversing/braking wheels from ALIGN or REJOIN to stop before measuring 30 mm roll. */
    const uint32_t settle_elapsed = now - a->phase_ms;
    const unsigned black_count = count_black_channels(line->black_mask);
    if (c->travel_twice == 0u &&
        (settle_elapsed < VERIFY_SETTLE_MS ||
         (settle_elapsed < VERIFY_SETTLE_MAX_MS && (dl < 0 || dr < 0)))) {
        c->start_left = left;
        c->start_right = right;
        if (line->black_mask != 0u && black_count <= 4u &&
            line->status == LINE_FOLLOW_TRACKING) {
            c->previous_mm = line->error_mm;
        }
        return brake;
    }

    if (dl < -1 || dr < -1 ||
        (int64_t)left - c->start_left < -2 || (int64_t)right - c->start_right < -2 ||
        dl > VERIFY_STEP_MAX_MM || dr > VERIFY_STEP_MAX_MM)
    {
        return reject_verify(a, now, "STEP");
    }

    const uint16_t step = (uint16_t)((dl > 0 ? dl : 0) + (dr > 0 ? dr : 0));
    update_dead_reckoning(a, step, (int64_t)left - right - a->entry_yaw_mm);
    a->orbit_arc_twice_mm += step;
    c->travel_twice = (uint16_t)(c->travel_twice + step);
    if (a->edge_dir) {
        /* Recenter once, with the original search deadline. The pivot and
         * the preceding partial crossing earn no rolling verification credit. */
        const unsigned lane = a->edge_dir < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
        a->edge_twice += step;
        const float delta = line->error_mm - c->previous_mm;
        if (now - a->edge_ms >= 150u || a->edge_twice > 60u || black_count > 3u ||
            !black_count || line->status != LINE_FOLLOW_TRACKING ||
            delta > VERIFY_JUMP_MM || delta < -VERIFY_JUMP_MM ||
            a->edge_dir * line->error_mm < -18.f ||
            effective_range_mm(&a->ranges[lane]) <= DRIVE_OUTER_CLEARANCE_MM)
            return reject_verify(a, now, "EDGE");
        if (centered_long_enough(a, line, now, true)) {
            a->edge_dir = 0;
            /* begin_verify must retain the original PASS/REJOIN snapshot. */
            return begin_verify(a, line, now, left, right);
        }
        c->previous_mm = line->error_mm;
        if (a->centered_frames || now - a->edge_ms < 25u) return brake;
        return a->edge_dir < 0 ? drive(0, 170) : drive(170, 0);
    }
    if (!line->black_mask) {
        if (c->correcting || c->wide_shift) return reject_verify(a, now, "LOST");
        c->saw_gap = true;
        if (!c->gap) {
            c->gap = true;
            c->gap_ms = now;
        }
        c->gap_twice = (uint16_t)(c->gap_twice + step);
        c->missed_twice = (uint16_t)(c->missed_twice + step);
        if (c->gap_twice > 2 * VERIFY_GAP_MM || now - c->gap_ms >= VERIFY_GAP_MS)
            return reject_verify(a, now, "GAP");
        return drive(VERIFY_PWM, VERIFY_PWM);
    }
    c->gap = false;
    c->gap_twice = 0u;
    const float change = line->error_mm - c->previous_mm;
    if (line->status != LINE_FOLLOW_TRACKING || black_count > 4u)
        return reject_verify(a, now, "MASK");
    if (change < -VERIFY_JUMP_MM || change > VERIFY_JUMP_MM)
        return reject_verify(a, now, "JUMP");
    const bool post_brake_window =
        (c->search == AVOID_REJOIN || c->search == AVOID_RESCUE) &&
        !c->saw_gap && settle_elapsed <= VERIFY_WIDE_WINDOW_MS &&
        c->travel_twice <= 2u * VERIFY_WIDE_WINDOW_MM;
    if (black_count == 4u) {
        /* Allow a brief contiguous 4-bit oblique shift right after braking on
         * REJOIN/RESCUE, but never allow persistent wide dark/calligraphy. */
        if (!post_brake_window) return reject_verify(a, now, "MASK");
        if (!c->wide_shift) {
            c->wide_shift = true;
            if (!c->wide_ms) c->wide_ms = now;
        }
        c->wide_travel = (uint16_t)(c->wide_travel + step);
        if (now - c->wide_ms > VERIFY_WIDE_MAX_MS || c->wide_travel > 2u * VERIFY_WIDE_MAX_MM)
            return reject_verify(a, now, "MASK");
    } else {
        c->wide_shift = false;
    }
    const float offset = line->error_mm < 0 ? -line->error_mm : line->error_mm;
    /* Early PASS must have cleared both sides and made a continuous
     * approach. A single lateral sweep is not a confirmed curve. */
    const bool clear_pass = c->early && c->travel_twice >= 24 &&
        effective_range_mm(&a->ranges[inner]) > DRIVE_OUTER_CLEARANCE_MM &&
        !a->ranges[inner].blocked && !a->ranges[outer].blocked;
    if (c->early && c->correcting && !clear_pass) return reject_verify(a, now, "RANGE");
    const bool can_correct =
        ((c->search == AVOID_REJOIN || c->search == AVOID_RESCUE || clear_pass) &&
         !c->saw_gap && c->travel_twice >= 2 * VERIFY_EDGE_MIN_MM) ||
        (post_brake_window && (c->wide_shift || offset > 18.0f));
    if (offset > 30.0f) {
        /* A lone extreme sensor needs a preceding hit at the same edge. */
        const bool from_edge = line->error_mm < 0 ? c->previous_mm <= -30.0f : c->previous_mm >= 30.0f;
        if (!can_correct || (offset > 36.0f && !from_edge)) {
            const int8_t side = line->error_mm < 0 ? -1 : 1;
            const unsigned lane = side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
            if (!a->edge_tried && (c->search == AVOID_PASS || c->search == AVOID_REJOIN) &&
                !c->saw_gap && !c->wide_shift && !c->correcting && a->left_line &&
                c->travel_twice >= 2 * VERIFY_EDGE_MIN_MM && black_count <= 3u &&
                side * c->previous_mm >= 18.f &&
                effective_range_mm(&a->ranges[lane]) > DRIVE_OUTER_CLEARANCE_MM &&
                effective_range_mm(&a->ranges[inner]) > DRIVE_OUTER_CLEARANCE_MM) {
                a->edge_tried = true;
                a->edge_dir = side;
                a->edge_ms = now;
                a->edge_twice = a->centered_frames = 0;
                c->previous_mm = line->error_mm;
                return brake;
            }
            return reject_verify(a, now, "EDGE");
        }
    }
    const int8_t dir = line->error_mm < 0 ? -1 : 1;
    const bool approaching_edge = can_correct && dir * c->previous_mm >= 18.0f;
    c->previous_mm = line->error_mm;
    const int32_t yaw = (int32_t)(((int64_t)left - c->start_left) -
                                  ((int64_t)right - c->start_right));
    if (offset > 18.0f && (c->correcting || c->wide_shift || approaching_edge ||
                           offset > 30.0f || c->travel_twice >= 2 * VERIFY_DISTANCE_MM)) {
        if (!can_correct) return reject_verify(a, now, "OFFSET");
        if (!c->correcting || c->correction_side != dir) {
            if (c->early && c->correcting) return reject_verify(a, now, "OFFSET");
            c->best_offset = (uint16_t)offset;
            c->correction_side = dir;
            c->correction_yaw_mm = yaw;
        }
        if (!c->correcting) {
            c->correcting = true;
            c->correction_ms = now;
        }
        a->centered_frames = 0u;
    }
    unsigned required_mm = c->early ? PASS_STRIPE_MM : VERIFY_DISTANCE_MM;
    if (c->correcting) {
        /* A continuously visible stripe and actual yaw toward it may justify
         * finishing a bend. No movement, wrong yaw or switching sides cannot
         * restart either budget. Always require the usual centered handoff. */
        const bool turning = c->correction_side * (yaw - c->correction_yaw_mm) >= VERIFY_TURN_YAW_MM;
        /* A turn can sweep across a long isolated stroke. Demand more
         * continuous tape before declaring a successful rolling lock. */
        if (turning) c->turned = true;
        if (c->early) {
            if (turning && offset + 6.0f <= (float)c->best_offset) c->converged = true;
            if (!c->converged && (offset > (float)c->best_offset + 6.0f ||
                                  now - c->correction_ms >= 160u))
                return reject_verify(a, now, "OFFSET");
        }
        if (c->turned && !c->early) required_mm = VERIFY_TURN_MIN_MM;
        const unsigned limit_mm = turning && (!c->early || c->converged) ? VERIFY_TURN_TOTAL_MM :
            (c->early ? PASS_STRIPE_MM : VERIFY_DISTANCE_MM) + VERIFY_EXTRA_MM;
        const unsigned limit_ms = turning && (!c->early || c->converged) ? VERIFY_TURN_MS : VERIFY_EXTRA_MS;
        if (c->travel_twice >= 2 * limit_mm || now - c->correction_ms >= limit_ms)
            return reject_verify(a, now, "LIMIT");
    }
    if (c->travel_twice >= 2 * VERIFY_DISTANCE_MM) {
        if ((c->travel_twice - c->missed_twice) * 100 < c->travel_twice * VERIFY_COVERAGE_PERCENT)
            return reject_verify(a, now, "COVER");
        const bool both_rolled = (int64_t)left - c->start_left >= VERIFY_DISTANCE_MM / 2 &&
                                 (int64_t)right - c->start_right >= VERIFY_DISTANCE_MM / 2;
        if (!both_rolled && (!c->correcting || left <= c->start_left || right <= c->start_right))
            return reject_verify(a, now, "WHEEL");
        if (both_rolled && black_count <= 3u && (!c->early || !c->correcting || c->converged) &&
            offset <= 18.0f && (!c->correcting || ++a->centered_frames >= 2u) &&
            c->travel_twice >= 2u * required_mm) {
            c->verify_exit = "OK";
            (void)enter(a, AVOID_FOLLOW, now, left, right);
            a->handoff_ms = now;
            a->handoff_left = left;
            a->handoff_right = right;
            a->last_side = a->side;
            a->post_bypass = true;
            a->post_bypass_side_clear = false;
            return (AvoidanceCommand){ .action = AVOID_RESUME_TRACK };
        }
    }
    if (c->correcting && offset > 18.0f) {
        const unsigned turn_side = dir < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
        if (c->search != AVOID_RESCUE &&
            effective_range_mm(&a->ranges[turn_side]) <= DRIVE_OUTER_CLEARANCE_MM)
            return reject_verify(a, now, "RANGE");
        return edge_drive(line->error_mm);
    }
    int32_t turn = (int32_t)(line->error_mm * 4.0f);
    if (turn > 100) {
        turn = 100;
    } else if (turn < -100) {
        turn = -100;
    }
    return drive(clamp_pwm((int32_t)VERIFY_PWM + turn),
                 clamp_pwm((int32_t)VERIFY_PWM - turn));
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
    const uint16_t front_now = effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]);
    const uint16_t left_now = effective_range_mm(&avoidance->ranges[PA6_SONAR_LEFT]);
    const uint16_t right_now = effective_range_mm(&avoidance->ranges[PA6_SONAR_RIGHT]);
    if (left_now <= EMERGENCY_MM && right_now >= FREE_SIDE_MM) {
        return enter_turn_out(avoidance, 1, front_now, now, left_mm, right_mm);
    }
    if (right_now <= EMERGENCY_MM && left_now >= FREE_SIDE_MM) {
        return enter_turn_out(avoidance, -1, front_now, now, left_mm, right_mm);
    }
    if (left_now <= EMERGENCY_MM || right_now <= EMERGENCY_MM) {
        return brake;
    }
    const int32_t yaw_mm = (int32_t)((int64_t)left_mm - right_mm - avoidance->entry_yaw_mm);
    AvoidanceCommand cmd;

    switch (avoidance->scan_stage) {
    case 0u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->phase_ms);
        if (yaw_mm < -15 && line_recaptured(line) && (line->black_mask & 0x0Fu) != 0u) {
            avoidance->scan_line_hint = -1;
        }
        if (!pivot_to(yaw_mm, -SCAN_YAW_MM, &cmd)) {
            return cmd;
        }
        reset_range_filters(avoidance);
        avoidance->scan_stage = 1u;
        avoidance->scan_dwell_ms = now;
        return brake;

    case 1u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        if (line_recaptured(line) && (line->black_mask & 0x0Fu) != 0u) {
            avoidance->scan_line_hint = -1;
        }
        if (now - avoidance->scan_dwell_ms >= SCAN_DWELL_MS) {
            /* At -48 deg left scan, right (+30 deg) sonar points -18 deg forward-left,
             * whereas left (-30 deg) sonar points -78 deg off-track and must not pollute side clearance. */
            if (avoidance->scan_left_front_mm == 0u || avoidance->scan_left_front_mm == UINT16_MAX) {
                avoidance->scan_left_front_mm = min_u16(front_now, right_now);
            }
            avoidance->scan_stage = 2u;
            avoidance->scan_dwell_ms = now;
        }
        return brake;

    case 2u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        if (yaw_mm > 15 && line_recaptured(line) && (line->black_mask & 0xF0u) != 0u) {
            avoidance->scan_line_hint = avoidance->scan_line_hint < 0 ? 0 : 1;
        }
        if (!pivot_to(yaw_mm, SCAN_YAW_MM, &cmd)) {
            return cmd;
        }
        reset_range_filters(avoidance);
        avoidance->scan_stage = 3u;
        avoidance->scan_dwell_ms = now;
        return brake;

    case 3u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        if (line_recaptured(line) && (line->black_mask & 0xF0u) != 0u) {
            avoidance->scan_line_hint = avoidance->scan_line_hint < 0 ? 0 : 1;
        }
        if (now - avoidance->scan_dwell_ms >= SCAN_DWELL_MS) {
            /* At +48 deg right scan, left (-30 deg) sonar points +18 deg forward-right. */
            if (avoidance->scan_right_front_mm == 0u || avoidance->scan_right_front_mm == UINT16_MAX) {
                avoidance->scan_right_front_mm = min_u16(front_now, left_now);
            }
            avoidance->scan_stage = 4u;
            avoidance->scan_dwell_ms = now;
        }
        return brake;

    case 4u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        if (!pivot_to(yaw_mm, 0, &cmd)) {
            return cmd;
        }
        reset_range_filters(avoidance);
        avoidance->scan_stage = 5u;
        avoidance->scan_dwell_ms = now;
        return brake;

    case 5u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        /* Wheel inertia can carry the chassis past zero after braking.
         * A side reading at that heading is not a centered clearance. */
        if (now - avoidance->scan_dwell_ms < SCAN_SETTLE_MS) return brake;
        if ((yaw_mm < -SCAN_CENTER_TOL_MM || yaw_mm > SCAN_CENTER_TOL_MM) &&
            avoidance->scan_trims < 2u) {
            ++avoidance->scan_trims;
            avoidance->scan_stage = 6u;
            avoidance->scan_dwell_ms = now;
            return brake;
        }
        reset_range_filters(avoidance);
        avoidance->scan_stage = 7u;
        avoidance->scan_dwell_ms = now;
        return brake;

    case 6u:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        if (now - avoidance->scan_dwell_ms >= SCAN_TRIM_MS ||
            (yaw_mm >= -SCAN_CENTER_TOL_MM && yaw_mm <= SCAN_CENTER_TOL_MM)) {
            avoidance->scan_stage = 5u;
            avoidance->scan_dwell_ms = now;
            return brake;
        }
        return yaw_mm < 0 ? drive(SCAN_TRIM_PWM, -SCAN_TRIM_PWM)
                          : drive(-SCAN_TRIM_PWM, SCAN_TRIM_PWM);

    default:
        record_scan_echoes(avoidance, yaw_mm, now, avoidance->scan_dwell_ms);
        if (now - avoidance->ranges[PA6_SONAR_LEFT].sample_ms >= now - avoidance->scan_dwell_ms ||
            now - avoidance->ranges[PA6_SONAR_FRONT].sample_ms >= now - avoidance->scan_dwell_ms ||
            now - avoidance->ranges[PA6_SONAR_RIGHT].sample_ms >= now - avoidance->scan_dwell_ms) {
            return brake;
        }
        {
            const uint16_t left_clearance = min_u16(avoidance->scan_left_side_mm, left_now);
            const uint16_t right_clearance = min_u16(avoidance->scan_right_side_mm, right_now);
            const uint16_t scan_center = avoidance->scan_center_front_mm == 0u
                                             ? UINT16_MAX
                                             : avoidance->scan_center_front_mm;
            if (front_now > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
                avoidance->scan_left_front_mm > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
                avoidance->scan_right_front_mm > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
                scan_center > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM &&
                left_clearance >= FREE_SIDE_MM &&
                right_clearance >= FREE_SIDE_MM &&
                recent_close_mm(&avoidance->ranges[PA6_SONAR_FRONT], now) == UINT16_MAX &&
                recent_close_mm(&avoidance->ranges[PA6_SONAR_LEFT], now) == UINT16_MAX &&
                recent_close_mm(&avoidance->ranges[PA6_SONAR_RIGHT], now) == UINT16_MAX) {
                /* All forward and side sectors are open after scan: false trigger, stay on track. */
                return enter(avoidance, AVOID_FOLLOW, now, left_mm, right_mm);
            }
            const bool l_ok = left_clearance >= FREE_SIDE_MM;
            const bool r_ok = right_clearance >= FREE_SIDE_MM;
            if (!l_ok && !r_ok) {
                return stop(avoidance, AVOID_NO_SPACE);
            }
            int8_t chosen_side;
            /* An approach echo may vanish at rest. A sweep must really
             * see the object again before a CHECK side can guide us. */
            if (avoidance->visual_bypass &&
                (avoidance->visual_bypass < 0 ? l_ok : r_ok) &&
                min_u16(scan_center, min_u16(avoidance->scan_left_front_mm,
                                             avoidance->scan_right_front_mm)) <= FRONT_TRIGGER_MM) {
                chosen_side = avoidance->visual_bypass;
                avoidance->visual_used = true;
            } else if (l_ok && !r_ok) {
                chosen_side = -1;
            } else if (r_ok && !l_ok) {
                chosen_side = 1;
            } else {
                const uint32_t lf = avoidance->scan_left_front_mm;
                const uint32_t rf = avoidance->scan_right_front_mm;
                const unsigned margin = lf <= FREE_SIDE_MM && rf <= FREE_SIDE_MM
                                          ? SCAN_NEAR_DELTA_MM : 80u;
                if (left_clearance < SIDE_SLOW_MM &&
                    (uint32_t)right_clearance >= (uint32_t)left_clearance + SIDE_PREFERENCE_MARGIN_MM) {
                    chosen_side = 1;
                } else if (right_clearance < SIDE_SLOW_MM &&
                           (uint32_t)left_clearance >= (uint32_t)right_clearance + SIDE_PREFERENCE_MARGIN_MM) {
                    chosen_side = -1;
                } else if (rf > lf + margin) {
                    /* Left peek saw the obstacle closer than right peek: bypass to the open right side. */
                    chosen_side = 1;
                } else if (lf > rf + margin) {
                    /* Right peek saw the obstacle closer than left peek: bypass to the open left side. */
                    chosen_side = -1;
                } else if ((uint32_t)left_clearance >= (uint32_t)right_clearance + 150u) {
                    chosen_side = -1;
                } else if ((uint32_t)right_clearance >= (uint32_t)left_clearance + 150u) {
                    chosen_side = 1;
                } else if (avoidance->scan_line_hint != 0) {
                    chosen_side = avoidance->scan_line_hint;
                } else {
                    const uint32_t l_score =
                        (uint32_t)left_clearance + (lf > 2000u ? 1000u : lf / 2u);
                    const uint32_t r_score =
                        (uint32_t)right_clearance + (rf > 2000u ? 1000u : rf / 2u);
                    const uint32_t diff = l_score > r_score ? l_score - r_score : r_score - l_score;
                    if (diff < 120u && avoidance->curve_bias <= -CURVE_BIAS_THRESHOLD) {
                        chosen_side = -1;
                    } else if (diff < 120u && avoidance->curve_bias >= CURVE_BIAS_THRESHOLD) {
                        chosen_side = 1;
                    } else {
                        chosen_side = l_score >= r_score ? -1 : 1;
                    }
                }
            }
            uint16_t pass_front = min_u16(avoidance->pass_mm, min_u16(front_now, scan_center));
            if (pass_front > FRONT_TRIGGER_MM + RELEASE_MARGIN_MM) {
                pass_front = min_u16(pass_front, min_u16(avoidance->scan_left_front_mm,
                                                         avoidance->scan_right_front_mm));
            }
            return enter_turn_out(avoidance, chosen_side, pass_front, now, left_mm, right_mm);
        }
    }
}

static AvoidanceCommand align_on_line(ObstacleAvoidance *avoidance, const LineFollowResult *line,
                                      uint32_t now, int32_t left_mm, int32_t right_mm)
{
    if (now - avoidance->phase_ms >= ALIGN_TIMEOUT_MS ||
        (avoidance->check.search == AVOID_PASS && now - avoidance->check.search_ms >= TRAVEL_TIMEOUT_MS)) {
        return stop(avoidance, AVOID_LINE_TIMEOUT);
    }
    const uint16_t front_safe = effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]);
    if (front_safe <= HARD_CONTACT_MM) {
        return brake;
    }
    const int64_t measured_yaw = (int64_t)left_mm - right_mm - avoidance->entry_yaw_mm;
    const int64_t forward_twice_mm = ((int64_t)left_mm - avoidance->entry_left_mm) +
                                     ((int64_t)right_mm - avoidance->entry_right_mm);
    const unsigned outer = avoidance->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    const uint16_t outer_safe = effective_range_mm(&avoidance->ranges[outer]);
    const unsigned black_count = count_black_channels(line->black_mask);
    const int64_t delta = (int64_t)left_mm - avoidance->pose_left_mm +
                          (int64_t)right_mm - avoidance->pose_right_mm;
    update_dead_reckoning(avoidance, delta, measured_yaw);
    if (delta > 0) avoidance->orbit_arc_twice_mm += delta;
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;
    if (line_mask_split(line->black_mask)) return resume_search(avoidance, now);

    const int64_t lock_limit_mm =
        avoidance->rejoin_travel_mm > CURVE_EXPAND_START_MM ? ALIGN_CURVE_LOCK_YAW_MM : ALIGN_LOCK_YAW_MM;
    if (avoidance->align_stage == 0u) {
        if (front_safe <= EMERGENCY_MM || outer_safe <= EMERGENCY_MM) {
            avoidance->align_stage = 1u;
            avoidance->align_start_yaw_mm = measured_yaw;
            avoidance->centered_frames = 0u;
            return brake;
        }
        /* A persistent near-edge contact can precede the axle reaching
         * the stripe. Finish entry before the normal same-side pivot. */
        if (avoidance->check.search == AVOID_REJOIN && !avoidance->check.broad &&
            !avoidance->check.blanked && black_count && black_count <= 3 &&
            line->status == LINE_FOLLOW_TRACKING &&
            line->error_mm * (float)avoidance->side < -18.0f) {
            if (avoidance->opposite_frames < 6) ++avoidance->opposite_frames;
        } else avoidance->opposite_frames = 0;
        /* A diagonal crossing can stay two sensors wide. A central run still
         * present after 12 mm is stronger evidence than a lone outer hit. */
        if (black_count >= 4u ||
            (forward_twice_mm >= 2 * ALIGN_LOST_AFTER_MM && black_count >= 2u &&
             (line->black_mask & 0x18u) != 0u)) {
            avoidance->check.broad = true;
        }
        const bool forward = forward_twice_mm >= 2 * ALIGN_FAST_LOCK_MM &&
            measured_yaw >= -REJOIN_FORWARD_YAW_MM && measured_yaw <= REJOIN_FORWARD_YAW_MM;
        const bool heading_ok = measured_yaw >= -lock_limit_mm && measured_yaw <= lock_limit_mm;
        if (avoidance->opposite_frames >= 6 && forward_twice_mm >= 2 * ALIGN_FAST_LOCK_MM &&
            heading_ok && -avoidance->side * avoidance->align_start_yaw_mm <= 260)
            avoidance->completing_entry = true;
        if (centered_long_enough(avoidance, line, now,
                                 forward || (avoidance->completing_entry && heading_ok)))
            return begin_verify(avoidance, line, now, left_mm, right_mm);
        if (avoidance->completing_entry) {
            if (avoidance->centered_frames) return brake;
            if (!black_count || black_count > 3 || !heading_ok ||
                line->status != LINE_FOLLOW_TRACKING ||
                forward_twice_mm >= 2 * ALIGN_ENTRY_LIMIT_MM)
                return resume_search(avoidance, now);
            if (line->error_mm * (float)avoidance->side < 0.0f)
                return hold_heading(CONTACT_PWM, avoidance->align_start_yaw_mm - measured_yaw, 30);
            /* The stripe has passed the center. Use the original sweep. */
            avoidance->completing_entry = false;
        }
        /* A grazing stroke on one edge cannot justify a full blind advance.
         * A broad crossing needs the axle near the stripe before the pivot. */
        if (!avoidance->check.broad && !black_count && forward_twice_mm >= 2 * ALIGN_LOST_AFTER_MM)
            return resume_search(avoidance, now);
        /* At >100 degrees inward the sensor can traverse the entire
         * stripe before the old 76 mm advance ends. Keep dark-floor rejection. */
        const bool steep = avoidance->check.search == AVOID_REJOIN &&
                           -avoidance->side * avoidance->align_start_yaw_mm > 260;
        if (steep && now - avoidance->phase_ms < 35) return brake;
        const bool crossed = steep && avoidance->check.broad && black_count < 5;
        if (forward_twice_mm >= 2 * (crossed ? 54 : ALIGN_ADVANCE_MM)) {
            if (black_count >= 6u && avoidance->dark_floor_retries < MAX_DARK_FLOOR_RETRIES) {
                /* Crossed off a white track mat onto a wide dark floor (>60 mm), not a 20 mm tape:
                 * stay in avoidance and curve sharper inward back onto the mat! */
                ++avoidance->dark_floor_retries;
                avoidance->target_yaw_scaled -= (int64_t)avoidance->side * 50 * YAW_SCALE;
                return resume_search(avoidance, now);
            }
            avoidance->align_stage = 1u;
            avoidance->align_start_yaw_mm = measured_yaw;
            avoidance->centered_frames = 0u;
            return brake;
        }
        return hold_heading(steep ? 155 : speed_pwm(avoidance->speed_word, SPD_ALIGN), avoidance->align_start_yaw_mm - measured_yaw, REJOIN_HEADING_PWM_LIMIT);
    }

    if (centered_long_enough(avoidance, line, now,
                             measured_yaw >= -lock_limit_mm && measured_yaw <= lock_limit_mm))
        return begin_verify(avoidance, line, now, left_mm, right_mm);

    /* Slow on contact, then brake when the stripe crosses the center.
     * A trim already has a known target, so hold its first centered hit. */
    const int side = avoidance->side;
    if (avoidance->centered_frames) {
        if (avoidance->align_stage == 1u && avoidance->centered_frames >= 2u) {
            avoidance->align_saw_center = true;
            avoidance->align_line_yaw_mm = measured_yaw;
        }
        if (avoidance->align_stage == 2u || line->error_mm * (float)side < 0.0f)
            return brake;
    }

    const int64_t swept = side * (measured_yaw - avoidance->align_start_yaw_mm);
    const int64_t past_line = side * (measured_yaw - avoidance->align_line_yaw_mm);
    if (avoidance->align_stage == 1u) {
        /* A steep inward crossing can require more than 77 degrees just to
         * face forward. Extend only by the measured heading deficit. */
        const int64_t inward = -side * avoidance->align_start_yaw_mm;
        int64_t limit = inward > ALIGN_SWEEP1_MM ? inward : ALIGN_SWEEP1_MM;
        if (limit > MAX_INWARD_CURVE_YAW_MM) limit = MAX_INWARD_CURVE_YAW_MM;
        if (inward > 260 && swept < 24 && !avoidance->centered_frames)
            avoidance->align_saw_center = false; /* initial overshoot, not a trim target */
        if (avoidance->align_saw_center && !avoidance->centered_frames &&
            past_line > 0 && past_line <= ALIGN_TRIM_MM && black_count <= 3u) {
            avoidance->align_stage = 2u;
            avoidance->align_start_yaw_mm = measured_yaw;
            return brake;
        }
        if (swept >= limit) return resume_search(avoidance, now);
        const int16_t pwm = (int16_t)(side * (black_count ? ALIGN_TRIM_PWM : ALIGN_TURN_PWM));
        return drive(pwm, (int16_t)-pwm);
    }

    if (!avoidance->align_saw_center || -swept >= ALIGN_TRIM_MM ||
        past_line <= -ALIGN_TRIM_MARGIN_MM || past_line > ALIGN_TRIM_MM ||
        -side * measured_yaw > lock_limit_mm)
        return resume_search(avoidance, now);
    const int16_t trim = (int16_t)(-side * ALIGN_TRIM_PWM);
    return drive(trim, (int16_t)-trim);
}

static AvoidanceCommand dynamic_outward_pivot(ObstacleAvoidance *avoidance, int64_t measured_yaw)
{
    const int64_t next_yaw_mm = (int64_t)avoidance->side * measured_yaw + DYNAMIC_PIVOT_STEP_MM;
    const int64_t clamped_mm = next_yaw_mm > MAX_OUTWARD_YAW_MM ? MAX_OUTWARD_YAW_MM : next_yaw_mm;
    const int64_t next_scaled = (int64_t)avoidance->side * clamped_mm * YAW_SCALE;
    if ((int64_t)avoidance->side * next_scaled > (int64_t)avoidance->side * avoidance->target_yaw_scaled) {
        avoidance->target_yaw_scaled = next_scaled;
    }
    avoidance->centered_frames = 0u;
    avoidance->contact_frames = 0u;
    const int16_t pwm = (int16_t)(avoidance->side * DYNAMIC_PIVOT_PWM);
    return drive(pwm, (int16_t)-pwm);
}

static bool narrow_stripe(const LineFollowResult *line)
{
    return line->status == LINE_FOLLOW_TRACKING && line->black_mask &&
           count_black_channels(line->black_mask) <= 3u && !line_mask_split(line->black_mask);
}

static bool obstacle_rescue_clear(const ObstacleAvoidance *a)
{
    for (unsigned i = 0; i < 3; ++i) {
        if (!a->ranges[i].valid || a->ranges[i].blocked ||
            effective_range_mm(&a->ranges[i]) <= trigger_distance(i))
            return false;
    }
    return true;
}

/* Search, alignment and verification share a single late-contact allowance.
 * Both clocks and both odometers survive a failed candidate. */
static bool rejoin_exhausted(ObstacleAvoidance *a, const LineFollowResult *line,
                            uint32_t now, int32_t left, int32_t right)
{
    RejoinCheck *c = &a->check;
    const bool searching = a->phase == AVOID_REJOIN;
    const uint32_t start = searching ? a->phase_ms : c->search_ms;
    const int32_t l0 = searching ? a->entry_left_mm : c->search_left;
    const int32_t r0 = searching ? a->entry_right_mm : c->search_right;
    const int64_t distance = (int64_t)left - l0 + right - r0;
    /* Persistent outward travel after crossing the original track axis.
     * Require a large heading error AND another 80 mm moving away. */
    const int64_t yaw = (int64_t)left - right - a->entry_yaw_mm;
    if (searching && a->failed_align && !line->black_mask && !c->blanked && distance >= 900 &&
        a->side * a->lateral_scaled < -180000 && a->side * yaw < -200) {
        if (!a->outward_start) a->outward_start = (int32_t)distance;
        if (distance - a->outward_start >= 160) return true;
    } else a->outward_start = 0;
    if (searching && a->failed_align && !line->black_mask && !c->blanked && distance >= 900 &&
        (a->steep_miss || a->failed_align >= 2)) return true;
    if (c->grace) {
        /* Latch expiry even if a pivot rolls back a few mm. A committed roll
         * has its own bounds; on failure the next tick sees the same expiry. */
        if (now - c->grace_ms >= REJOIN_GRACE_MS ||
            (int64_t)left - c->grace_left + right - c->grace_right >= 2 * REJOIN_GRACE_MM)
            c->grace_expired = true;
        if (!c->grace_expired || a->phase == AVOID_VERIFY) return false;
        /* Don't interrupt a committed alignment halfway from sensor to axle.
         * A confirmed crossing can go white during the pivot. Measure both
         * bounds from ALIGN entry; no second alignment after the grace limit. */
        if (a->phase == AVOID_ALIGN && !c->blanked && obstacle_rescue_clear(a) &&
            (narrow_stripe(line) || (c->broad && !line->black_mask)) &&
            now - a->phase_ms < LATE_ALIGN_LIMIT_MS &&
            (int64_t)left - a->entry_left_mm + right - a->entry_right_mm < 2 * LATE_ALIGN_LIMIT_MM)
            return false;
        return true;
    }
    if (line_mask_split(line->black_mask)) c->stripe_seen = false;
    if (!c->blanked && narrow_stripe(line) &&
        (a->centered_frames || a->contact_frames || a->phase == AVOID_VERIFY)) {
        c->stripe_seen = true;
        c->stripe_ms = now;
    }
    /* The 900 mm limit historically applies to REJOIN, never in the
     * middle of an existing ALIGN pivot or VERIFY roll. Keep that ordering. */
    if (now - start < TRAVEL_TIMEOUT_MS && (!searching || distance < 2 * REJOIN_LIMIT_MM))
        return false;
    if (!c->stripe_seen || now - c->stripe_ms > RECENT_STRIPE_MS) return true;
    c->grace = true;
    c->grace_ms = now;
    c->grace_left = left;
    c->grace_right = right;
    return false;
}

/* V18: padded half width 90, rear 140, sweep radius 167 mm.
 * RDK also checks rear history and map obstacles. MCU independently
 * requires fresh ranges (ranges_ready), using raw AND filtered minima. */
static bool emergency_range(const ObstacleAvoidance *a)
{
    for (unsigned i = 0; i < 3; ++i)
        if (effective_range_mm(&a->ranges[i]) <= EMERGENCY_MM) return true;
    return false;
}

bool rescue_permitted(const ObstacleAvoidance *a, int direction, bool pivot)
{
    if (a->phase == AVOID_RESCUE ||
        (a->phase == AVOID_VERIFY && a->check.search == AVOID_RESCUE)) {
        return true;
    }
    const uint16_t l = effective_range_mm(&a->ranges[PA6_SONAR_LEFT]);
    const uint16_t f = effective_range_mm(&a->ranges[PA6_SONAR_FRONT]);
    const uint16_t r = effective_range_mm(&a->ranges[PA6_SONAR_RIGHT]);
    if (pivot) return f >= 180 && l >= 200 && r >= 200 && (direction > 0 ? r : l) >= 225;
    return obstacle_rescue_clear(a) && l >= 180 && r >= 180 &&
           (!direction || (direction > 0 ? r : l) >= 205);
}

/* Hold a confirmed edge across a short dropout or a transverse stripe.
 * Only the existing centered dwell + rolling verify can return to FOLLOW. */
static AvoidanceCommand rescue_contact(ObstacleAvoidance *a, const LineFollowResult *line,
                                        uint32_t now, int32_t left, int32_t right)
{
    enum { CONTACT_MS=450, CONTACT_TURN_MM=100, WHITE_MS=90, WIDE_BRAKE_MS=25,
           WIDE_MS=160, EDGE_PWM=170, ALIGN_PWM=150 };
    RescueContact *c = &a->contact;
    const unsigned count = count_black_channels(line->black_mask);
    const AvoidanceCommand vision = { .action = AVOID_REQUEST_VISION };
    const bool narrow = narrow_stripe(line);
    if (a->check.blanked || !narrow) {
        a->centered_frames = a->contact_frames = 0u;
        if (count >= 7u || a->check.blanked) {
            *c = (RescueContact){0};
            return count >= 7u ? brake : vision;
        }
        if (!c->active) {
            /* No recent edge: wait briefly for a narrow sample, never guess a side. */
            if (!count) {
                *c = (RescueContact){0};
                return vision;
            }
            if (!c->wide) {
                c->wide = true;
                c->wide_ms = now;
            }
            return now - c->wide_ms < WIDE_BRAKE_MS ? brake : vision;
        }
        if (now - c->since_ms >= CONTACT_MS ||
            a->rescue_turn - c->start_turn >= CONTACT_TURN_MM ||
            (!count && now - c->last_black_ms >= WHITE_MS)) {
            c->active = false;
            c->wide = count != 0u;
            c->wide_ms = now - WIDE_BRAKE_MS;
            return vision;
        }
        if (count) {
            c->last_black_ms = now;
            if (!c->wide) {
                c->wide = true;
                c->wide_ms = now;
            }
            if (now - c->wide_ms < WIDE_BRAKE_MS) return brake;
            if (now - c->wide_ms >= WIDE_MS) {
                c->active = false;
                return vision;
            }
        }
        /* One wheel only. Never advance both wheels through a broad hit. */
        if (!ranges_ready(a, now) || emergency_range(a)) return brake;
        return c->side < 0 ? drive(0, ALIGN_PWM) : drive(ALIGN_PWM, 0);
    }
    const float change = line->error_mm - a->check.previous_mm;
    if (centered_long_enough(a, line, now, true)) {
        *c = (RescueContact){0};
        return begin_verify(a, line, now, left, right);
    }
    a->check.previous_mm = line->error_mm;
    if (a->centered_frames) {
        *c = (RescueContact){0};
        return brake;
    }
    if (!a->contact_frames || change < -VERIFY_JUMP_MM || change > VERIFY_JUMP_MM) {
        a->contact_frames = 1u;
        return brake;
    }
    const int8_t side = line->error_mm < 0.0f ? -1 : 1;
    if (!c->active || c->side != side) {
        *c = (RescueContact){ .active=true, .side=side, .since_ms=now, .start_turn=a->rescue_turn };
    }
    c->wide = false;
    c->last_black_ms = now;
    if (!ranges_ready(a, now) || emergency_range(a)) return brake;
    return side < 0 ? drive(0, EDGE_PWM) : drive(EDGE_PWM, 0);
}

static AvoidanceCommand rescue_step(ObstacleAvoidance *a, const LineFollowResult *line,
                                    uint32_t now, int32_t left, int32_t right)
{
    /* Gray acquisition has a separate short correction window below. */
    const bool verifying = a->phase == AVOID_VERIFY;
    const uint32_t elapsed = now - (verifying ? a->check.search_ms : a->phase_ms);
    const int64_t dl = (int64_t)left - a->rescue_left, dr = (int64_t)right - a->rescue_right;
    const int64_t step = (dl < 0 ? -dl : dl) + (dr < 0 ? -dr : dr);
    if (step > 0) {
        const uint64_t next_twice = (uint64_t)a->rescue_twice + (uint64_t)step;
        a->rescue_twice = next_twice > UINT16_MAX ? UINT16_MAX : (uint16_t)next_twice;
    }
    a->rescue_left = left;
    a->rescue_right = right;
    const int64_t yaw = dl > dr ? dl - dr : dr - dl;
    if (yaw > 0) {
        const uint64_t next_turn = (uint64_t)a->rescue_turn + (uint64_t)yaw;
        a->rescue_turn = next_turn > UINT16_MAX ? UINT16_MAX : (uint16_t)next_turn;
    }
    if (a->realigning) {
        if (emergency_range(a)) {
            a->rescue_exit = "CLEARANCE";
            return stop(a, AVOID_LINE_TIMEOUT);
        }
        /* The original stripe can only be released by a pivot. A new
         * contact immediately revokes steering and goes to gray verify. */
        if (!line->black_mask) a->left_origin = true;
        if (elapsed >= 5000 || a->rescue_turn >= 560 || a->rescue_twice >= 650 ||
            (!a->left_origin && a->rescue_turn >= 165)) {
            a->rescue_exit = "REALIGN_LIMIT";
            return stop(a, AVOID_LINE_TIMEOUT);
        }
        if (a->left_origin && line->black_mask) {
            if (a->rescue_turn < 280 || !narrow_stripe(line)) return brake;
            a->realigning = false;
            a->centered_frames = a->contact_frames = 0;
            return brake;
        }
        if (line->black_mask && !narrow_stripe(line)) return brake;
        return (AvoidanceCommand){ .action = AVOID_REQUEST_VISION };
    }
    a->cross.active = false;
    a->cross.advancing = false;
    a->cross.dark_samples = 0;
    if (verifying) return verify_stripe(a, line, now, left, right);

    a->pose_left_mm = left;
    a->pose_right_mm = right;
    return rescue_contact(a, line, now, left, right);
}

static AvoidanceCommand traverse(ObstacleAvoidance *avoidance, const LineFollowResult *line,
                                 uint32_t now, int32_t left_mm, int32_t right_mm)
{
    if (avoidance->phase == AVOID_SCAN) {
        return scan_in_place(avoidance, line, now, left_mm, right_mm);
    }
    const bool candidate = avoidance->phase == AVOID_ALIGN || avoidance->phase == AVOID_VERIFY;
    if (avoidance->phase == AVOID_RESCUE ||
        (avoidance->phase == AVOID_VERIFY && avoidance->check.search == AVOID_RESCUE))
        return rescue_step(avoidance, line, now, left_mm, right_mm);
    if (avoidance->phase == AVOID_REJOIN || (candidate && avoidance->check.search == AVOID_REJOIN)) {
        const bool timed_out = candidate && now - avoidance->phase_ms >=
            (avoidance->phase == AVOID_ALIGN ? ALIGN_TIMEOUT_MS : VERIFY_TIMEOUT_MS);
        if (timed_out || rejoin_exhausted(avoidance, line, now, left_mm, right_mm)) {
            if (timed_out && avoidance->phase == AVOID_VERIFY)
                avoidance->check.verify_exit = "TIMEOUT";
            avoidance->centered_frames = avoidance->contact_frames = 0u;
            avoidance->align_stage = 0u;
            avoidance->ordinary_search = avoidance->extended_search = false;
            return enter(avoidance, AVOID_RESCUE, now, left_mm, right_mm);
        }
    }
    if (avoidance->phase == AVOID_VERIFY) {
        return verify_stripe(avoidance, line, now, left_mm, right_mm);
    }
    if (avoidance->phase == AVOID_ALIGN) {
        return align_on_line(avoidance, line, now, left_mm, right_mm);
    }
    const uint32_t elapsed = now - avoidance->phase_ms;
    const AvoidancePhase phase = avoidance->phase;
    if (phase != AVOID_REJOIN && elapsed >= (phase == AVOID_TURN_OUT ? TURN_TIMEOUT_MS : TRAVEL_TIMEOUT_MS)) {
        return stop(avoidance, AVOID_PHASE_TIMEOUT);
    }

    const int64_t measured_yaw = (int64_t)left_mm - right_mm - avoidance->entry_yaw_mm;
    const int64_t delta_twice = ((int64_t)left_mm - avoidance->pose_left_mm) +
                                ((int64_t)right_mm - avoidance->pose_right_mm);
    avoidance->pose_left_mm = left_mm;
    avoidance->pose_right_mm = right_mm;

    if (phase != AVOID_TURN_OUT) {
        update_dead_reckoning(avoidance, delta_twice, measured_yaw);
    }

    const int64_t forward_twice_mm = ((int64_t)left_mm - avoidance->entry_left_mm) +
                                     ((int64_t)right_mm - avoidance->entry_right_mm);
    const unsigned outer = avoidance->side < 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
    const unsigned inner = avoidance->side < 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
    const uint16_t front_safe = effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]);
    const uint16_t outer_safe = effective_range_mm(&avoidance->ranges[outer]);
    const uint16_t inner_safe = effective_range_mm(&avoidance->ranges[inner]);
    const uint16_t inner_clear = avoidance->ranges[inner].mm;

    if (phase != AVOID_TURN_OUT &&
        (front_safe <= HARD_CONTACT_MM || outer_safe <= EMERGENCY_MM)) {
        avoidance->centered_frames = 0u;
        avoidance->contact_frames = 0u;
        return brake;
    }
    if (phase != AVOID_TURN_OUT && inner_safe <= HARD_CONTACT_MM) {
        if (phase == AVOID_SHIFT_OUT || phase == AVOID_PASS) {
            if (outer_safe > DRIVE_OUTER_CLEARANCE_MM &&
                (int64_t)avoidance->side * measured_yaw < MAX_OUTWARD_YAW_MM) {
                return dynamic_outward_pivot(avoidance, measured_yaw);
            }
            if (outer_safe <= DRIVE_OUTER_CLEARANCE_MM || front_safe <= DRIVE_FRONT_CLEARANCE_MM) {
                avoidance->centered_frames = 0u;
                avoidance->contact_frames = 0u;
                return brake;
            }
            /* Already turned to MAX_OUTWARD_YAW_MM with front & outer clear: drive away from inner obstacle. */
        } else {
            avoidance->centered_frames = 0u;
            avoidance->contact_frames = 0u;
            return brake;
        }
    }

    if (phase == AVOID_TURN_OUT || phase == AVOID_SHIFT_OUT || phase == AVOID_PASS) {
        if (line->black_mask != 0u) {
            avoidance->white_frames = 0;
        } else if (avoidance->white_frames < LEAVE_FRAMES && ++avoidance->white_frames == LEAVE_FRAMES) {
            avoidance->left_line = true;
        }
    }

    if (phase == AVOID_TURN_OUT) {
        const int32_t target_mm = (int32_t)(avoidance->target_yaw_scaled / YAW_SCALE);
        return turn_out(avoidance, target_mm - (int32_t)measured_yaw, now, left_mm, right_mm);
    }

    if (phase == AVOID_SHIFT_OUT) {
        const int32_t shift_clear_mm =
            avoidance->pass_mm < 115u ? SHIFT_OUT_CLOSE_CLEAR_MM : SHIFT_OUT_CLEAR_MM;
        if (forward_twice_mm >= 2 * shift_clear_mm) {
            if ((int64_t)avoidance->side * avoidance->target_yaw_scaled <
                (int64_t)avoidance->side * measured_yaw * YAW_SCALE) {
                avoidance->target_yaw_scaled = measured_yaw * YAW_SCALE;
            }
            avoidance->orbit_arc_twice_mm = 0;
            avoidance->centered_frames = 0u;
            avoidance->contact_frames = 0u;
            return enter(avoidance, AVOID_PASS, now, left_mm, right_mm);
        }
        if (outer_safe <= DRIVE_OUTER_CLEARANCE_MM) {
            return brake;
        }
        if (front_safe <= DRIVE_FRONT_CLEARANCE_MM) {
            if ((int64_t)avoidance->side * measured_yaw < MAX_OUTWARD_YAW_MM) {
                return dynamic_outward_pivot(avoidance, measured_yaw);
            }
            return brake;
        }
        if (delta_twice > 0 && (front_safe < DYNAMIC_OUT_FRONT_MM || inner_safe < OBSTACLE_HUG_MIN_MM)) {
            avoidance->target_yaw_scaled +=
                (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / DYNAMIC_OUT_RADIUS_MM;
            if ((int64_t)avoidance->side * avoidance->target_yaw_scaled >
                (int64_t)MAX_OUTWARD_YAW_MM * YAW_SCALE) {
                avoidance->target_yaw_scaled = (int64_t)avoidance->side * MAX_OUTWARD_YAW_MM * YAW_SCALE;
            }
        }
        return hold_heading(speed_pwm(avoidance->speed_word, SPD_SHIFT), avoidance->target_yaw_scaled / YAW_SCALE - measured_yaw, HEADING_PWM_LIMIT);
    }

    if (phase == AVOID_PASS || phase == AVOID_REJOIN) {
        if (delta_twice > 0) {
            avoidance->orbit_arc_twice_mm += delta_twice;
        }

        if (phase == AVOID_PASS && outer_safe <= DRIVE_OUTER_CLEARANCE_MM) {
            avoidance->centered_frames = 0u;
            avoidance->contact_frames = 0u;
            return brake;
        }
        if (front_safe <= DRIVE_FRONT_CLEARANCE_MM) {
            if (phase == AVOID_PASS && (int64_t)avoidance->side * measured_yaw < MAX_OUTWARD_YAW_MM) {
                return dynamic_outward_pivot(avoidance, measured_yaw);
            }
            avoidance->centered_frames = 0u;
            avoidance->contact_frames = 0u;
            return brake;
        }

        /* Separate line contact (enters ALIGN) from sustained strict centering (fast resume). */
        const bool can_reacquire =
            phase == AVOID_REJOIN ||
            (avoidance->left_line && avoidance->orbit_arc_twice_mm >= 2 * MIN_REACQUIRE_ARC_MM);
        RejoinCheck *gate = &avoidance->check;
        if (gate->suppress && (!line->black_mask || now - gate->reject_ms >= 180u ||
            (int64_t)left_mm - gate->reject_left + right_mm - gate->reject_right >= 60))
            gate->suppress = false;
        if (can_reacquire && !gate->suppress) {
            RejoinCheck *c = &avoidance->check;
            const unsigned count = count_black_channels(line->black_mask);
            const bool forward = measured_yaw >= -REJOIN_FORWARD_YAW_MM &&
                                 measured_yaw <= REJOIN_FORWARD_YAW_MM;
            /* Only a short all-black band followed by white at a steep angle
             * is a transverse crossing. Continuous dark floor cannot lock. */
            if (!c->blanked && !forward && count == 8u && !c->band) {
                c->band = true;
                c->band_left = left_mm;
                c->band_right = right_mm;
            }
            const int64_t band_twice = (int64_t)left_mm - c->band_left +
                                       (int64_t)right_mm - c->band_right;
            const bool crossed = c->band && !count && !forward &&
                band_twice >= 2 * BAND_MIN_MM && band_twice <= 2 * BAND_MAX_MM;
            if (count != 8u) c->band = false;
            if (centered_long_enough(avoidance, line, now, forward))
                return begin_verify(avoidance, line, now, left_mm, right_mm);
            if (c->blanked || !count || count == 8u || avoidance->centered_frames) {
                avoidance->contact_frames = 0u;
            } else {
                const float jump = line->error_mm - c->previous_mm;
                if (count <= 3u && (jump > VERIFY_JUMP_MM || jump < -VERIFY_JUMP_MM))
                    avoidance->contact_frames = 0u;
                c->previous_mm = line->error_mm;
                ++avoidance->contact_frames;
            }
            /* A single internal sensor can be real on 21–22 mm tape. Wait
             * for more evidence before leaving the arc for this weak contact. */
            const bool thin = count == 1u && !(line->black_mask & 0x81u);
            if (avoidance->contact_frames == 1u) c->center_ms = now;
            if (crossed || (avoidance->contact_frames >= REJOIN_FRAMES &&
                            (!thin || now - c->center_ms >= CENTER_MIN_MS))) {
                const int64_t rejoin_mm =
                    (phase == AVOID_REJOIN && forward_twice_mm > 0) ? forward_twice_mm / 2 : 0;
                avoidance->rejoin_travel_mm =
                    rejoin_mm > UINT16_MAX ? UINT16_MAX : (uint16_t)rejoin_mm;
                avoidance->align_stage = 0u;
                avoidance->opposite_frames = 0;
                avoidance->completing_entry = false;
                avoidance->align_saw_center = false;
                avoidance->align_start_yaw_mm = measured_yaw;
                avoidance->centered_frames = avoidance->contact_frames = 0u;
                c->broad = crossed || count >= 4u;
                remember_search(avoidance);
                return enter(avoidance, AVOID_ALIGN, now, crossed ? c->band_left : left_mm,
                             crossed ? c->band_right : right_mm);
            }
        }

        const PinPath *path = &paths[avoidance->route_pin <= 4 ? avoidance->route_pin : 0];
        /* Update continuous arc target heading based on front clearance, lateral progress, and inner sonar. */
        if (delta_twice > 0) {
            if (phase == AVOID_PASS) {
                if (front_safe < DYNAMIC_OUT_FRONT_MM) {
                    avoidance->target_yaw_scaled +=
                        (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / DYNAMIC_OUT_RADIUS_MM;
                } else if (inner_safe < OBSTACLE_HUG_MIN_MM) {
                    avoidance->target_yaw_scaled +=
                        (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / HUG_OUT_RADIUS_MM;
                } else if (inner_clear >= OBSTACLE_HUG_CLEAR_MM) {
                    const int64_t fwd_mm = avoidance->forward_scaled / 1000;
                    const int64_t lat_mm = (int64_t)avoidance->side * (avoidance->lateral_scaled / 1000);
                    if ((fwd_mm >= (int64_t)avoidance->pass_mm - 25 && lat_mm >= MIN_CLEAR_LATERAL_MM) ||
                        avoidance->orbit_arc_twice_mm >= 2 * PASS_INWARD_FALLBACK_ARC_MM) {
                        avoidance->target_yaw_scaled -=
                            (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / path->pass_radius;
                    }
                }
            } else {
                if (inner_safe >= OBSTACLE_HUG_MIN_MM - 10) {
                    avoidance->target_yaw_scaled -=
                        (int64_t)avoidance->side * delta_twice * 500 * WHEEL_TRACK_MM / path->rejoin_radius;
                }
            }

            /* Staged inward yaw limit: ~69 deg on straight tracks, expanding to 120 deg if curve bends away. */
            int64_t max_inward_mm = MAX_INWARD_YAW_MM;
            if (phase == AVOID_REJOIN && forward_twice_mm > 2 * CURVE_EXPAND_START_MM) {
                int64_t extra = ((forward_twice_mm / 2 - CURVE_EXPAND_START_MM) *
                                 (MAX_INWARD_CURVE_YAW_MM - MAX_INWARD_YAW_MM)) /
                                CURVE_EXPAND_SPAN_MM;
                if (extra > MAX_INWARD_CURVE_YAW_MM - MAX_INWARD_YAW_MM) {
                    extra = MAX_INWARD_CURVE_YAW_MM - MAX_INWARD_YAW_MM;
                }
                max_inward_mm += extra;
            }

            const int64_t signed_target = (int64_t)avoidance->side * avoidance->target_yaw_scaled;
            if (signed_target > (int64_t)MAX_OUTWARD_YAW_MM * YAW_SCALE) {
                avoidance->target_yaw_scaled = (int64_t)avoidance->side * MAX_OUTWARD_YAW_MM * YAW_SCALE;
            } else if (signed_target < -max_inward_mm * YAW_SCALE) {
                avoidance->target_yaw_scaled = -(int64_t)avoidance->side * max_inward_mm * YAW_SCALE;
            }
        }

        if (phase == AVOID_PASS &&
            ((avoidance->side * measured_yaw <= 0 && inner_clear >= OBSTACLE_HUG_CLEAR_MM &&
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
                               avoidance->ranges[PA6_SONAR_FRONT].mm >= OPEN_PASS_FRONT_MM &&
                               avoidance->ranges[outer].mm >= OPEN_PASS_OUTER_MM &&
                               inner_clear >= OBSTACLE_HUG_CLEAR_MM;
        /* Slow on a plausible edge contact before ALIGN. Preserve the
         * original fast path for an already centered stripe. A split mask cannot hold us here. */
        if ((phase == AVOID_REJOIN || (EARLY_PASS_LOCK && phase == AVOID_PASS)) &&
            avoidance->contact_frames && narrow_stripe(line))
            return hold_heading(CONTACT_PWM, target_yaw_mm - measured_yaw, 30);
        const bool returning = avoidance->phase == AVOID_REJOIN;
        const int16_t cap = returning ? path->rejoin_cap : path->pass_cap;
        const int16_t requested = returning ? speed_pwm(avoidance->speed_word, SPD_REJOIN) :
            (int16_t)(speed_pwm(avoidance->speed_word, SPD_PASS) + (open_pass ? 10 : 0));
        const int16_t pwm = requested < cap ? requested : cap;
        return hold_heading(pwm, target_yaw_mm - measured_yaw,
                            avoidance->phase == AVOID_REJOIN ? REJOIN_HEADING_PWM_LIMIT : HEADING_PWM_LIMIT);
    }

    return stop(avoidance, AVOID_PHASE_TIMEOUT);
}

/* Losing a front echo during a straight approach is reason to remeasure,
 * only a confirmed preset may substitute for the subsequent scan. */
static bool approach_recheck(ObstacleAvoidance *a, uint32_t now, int32_t left, int32_t right)
{
    const AvoidanceRange *front = &a->ranges[PA6_SONAR_FRONT];
    if (front->raw_mm <= APPROACH_MM &&
        (!a->approach_seen || front->sample_ms != a->approach_ms)) {
        a->approach_seen = true;
        a->approach_ms = front->sample_ms;
        a->approach_range_mm = front->raw_mm;
        a->approach_left_mm = left;
        a->approach_right_mm = right;
    }
    if (!a->approach_seen) return false;
    const int64_t dl = (int64_t)left - a->approach_left_mm;
    const int64_t dr = (int64_t)right - a->approach_right_mm;
    if (now - a->approach_ms >= APPROACH_HOLD_MS ||
        (front->raw_mm > APPROACH_MM && front->raw_mm != UINT16_MAX) ||
        dl - dr > APPROACH_YAW_MM || dr - dl > APPROACH_YAW_MM) {
        a->approach_seen = false;
        return false;
    }
    if (front->raw_mm != UINT16_MAX) return false;
    return a->ranges[PA6_SONAR_LEFT].raw_mm <= APPROACH_SIDE_MM ||
           a->ranges[PA6_SONAR_RIGHT].raw_mm <= APPROACH_SIDE_MM ||
           (dl > 0 && dr > 0 && dl + dr >= 2 * (a->approach_range_mm - APPROACH_RECHECK_MM));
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
        avoidance->contact = (RescueContact){0};
        avoidance->check.band = false;
        avoidance->white_frames = 0;
        avoidance->centered_frames = 0;
        avoidance->contact_frames = 0;
    }
    avoidance->last_step_ms = now;
    avoidance->stepped = true;

    const bool in_rescue = avoidance->phase == AVOID_RESCUE ||
        (avoidance->phase == AVOID_VERIFY && avoidance->check.search == AVOID_RESCUE);
    if (!in_rescue && !ranges_ready(avoidance, now)) {
        avoidance->white_frames = 0;
        avoidance->centered_frames = 0;
        avoidance->contact_frames = 0;
        avoidance->check.band = false;
        if (!avoidance->missing) {
            avoidance->missing = true;
            avoidance->missing_since_ms = now;
        }
        if (now - avoidance->missing_since_ms >= SENSOR_TIMEOUT_MS) {
            return stop(avoidance, AVOID_SONAR_FAULT);
        }
        return brake;
    }
    const bool interrupted = !in_rescue && (avoidance->missing || sample_gap > SAMPLE_GAP_MS);
    avoidance->missing = false;
    if (interrupted) {
        avoidance->cross.dark_samples = 0;
        avoidance->cross.active = avoidance->cross.advancing = false;
    }
    if (interrupted && avoidance->phase == AVOID_VERIFY)
        return reject_verify(avoidance, now, "INTERRUPT");

    if (avoidance->phase == AVOID_FOLLOW) {
        update_curve_bias(avoidance, now, left_mm, right_mm, line);
        if (avoidance->post_bypass) {
            if (avoidance->side == 0) {
                avoidance->post_bypass = false;
            } else {
                const int64_t rejoin_twice_mm =
                    ((int64_t)left_mm - avoidance->entry_left_mm) +
                    ((int64_t)right_mm - avoidance->entry_right_mm);
                const unsigned old_side = avoidance->side > 0 ? PA6_SONAR_LEFT : PA6_SONAR_RIGHT;
                const unsigned new_side = avoidance->side > 0 ? PA6_SONAR_RIGHT : PA6_SONAR_LEFT;
                const bool old_side_close =
                    effective_range_mm(&avoidance->ranges[old_side]) <= CLOSE_HOLD_MM;

                if (!old_side_close) {
                    avoidance->ranges[old_side].blocked = false;
                    avoidance->ranges[old_side].near_count = 0u;
                }
                if (rejoin_twice_mm >= 2 * POST_BYPASS_REARM_MIN_MM &&
                    avoidance->ranges[old_side].clear_count >= CONFIRM_READINGS) {
                    avoidance->post_bypass_side_clear = true;
                }
                if (avoidance->post_bypass_side_clear || rejoin_twice_mm >= 2 * POST_BYPASS_MAX_MM) {
                    avoidance->post_bypass = false;
                } else {
                    const bool front_hit = avoidance->ranges[PA6_SONAR_FRONT].blocked ||
                        effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]) <= FRONT_IMMEDIATE_MM;
                    const bool new_hit = avoidance->ranges[new_side].blocked ||
                        effective_range_mm(&avoidance->ranges[new_side]) <= SIDE_IMMEDIATE_MM;
                    if (front_hit || new_hit || old_side_close) {
                        avoidance->check_trigger = front_hit ? "POST_F" : new_hit ? "POST_NEW" : "POST_OLD";
                        avoidance->post_bypass = false;
                        return enter(avoidance, AVOID_CHECK, now, left_mm, right_mm);
                    }
                    if (rejoin_twice_mm < 2 * POST_BYPASS_MIN_MM) {
                        return slow;
                    }
                    return effective_range_mm(&avoidance->ranges[PA6_SONAR_FRONT]) <= FRONT_SLOW_MM ||
                           effective_range_mm(&avoidance->ranges[new_side]) <= SIDE_SLOW_MM
                               ? slow : follow;
                }
            }
        }
        const AvoidanceRange *front = &avoidance->ranges[PA6_SONAR_FRONT];
        const char *trigger = direct_trigger(avoidance);
        if (trigger || approach_recheck(avoidance, now, left_mm, right_mm)) {
            avoidance->check_trigger = trigger ? trigger : "APPROACH";
            return enter(avoidance, AVOID_CHECK, now, left_mm, right_mm);
        }
        return avoidance->approach_seen || effective_range_mm(front) <= APPROACH_MM ||
               effective_range_mm(&avoidance->ranges[PA6_SONAR_LEFT]) <= SIDE_SLOW_MM ||
               effective_range_mm(&avoidance->ranges[PA6_SONAR_RIGHT]) <= SIDE_SLOW_MM
                   ? slow : follow;
    }
    if (avoidance->phase == AVOID_CHECK) {
        return check_obstacle(avoidance, now, left_mm, right_mm);
    }
    if (repeat) {
        return brake;
    }
    /* Remember text even just before the search gate opens, or while braking. */
    if (line_mask_split(line->black_mask)) {
        avoidance->check.blanked = true;
        avoidance->check.noise_ms = now;
        avoidance->check.band = false;
        avoidance->centered_frames = avoidance->contact_frames = 0u;
    } else if (avoidance->check.blanked && now - avoidance->check.noise_ms >= TEXT_BLANK_MS) {
        avoidance->check.blanked = false;
    }
    return traverse(avoidance, line, now, left_mm, right_mm);
}
