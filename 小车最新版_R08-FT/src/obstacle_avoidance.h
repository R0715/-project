#ifndef OBSTACLE_AVOIDANCE_H
#define OBSTACLE_AVOIDANCE_H

#include "line_follow.h"
#include "pa6_sonar.h"

enum { AVOIDANCE_RANGE_MAX_AGE_MS = 260 };

typedef enum {
    AVOID_FOLLOW, AVOID_CHECK, AVOID_SCAN, AVOID_TURN_OUT, AVOID_SHIFT_OUT, AVOID_ALIGN,
    AVOID_PASS, AVOID_TURN_IN, AVOID_REJOIN, AVOID_STOPPED, AVOID_VERIFY, AVOID_RESCUE
} AvoidancePhase;

typedef enum {
    AVOID_NO_FAULT, AVOID_SONAR_FAULT, AVOID_NO_SPACE, AVOID_PHASE_TIMEOUT, AVOID_LINE_TIMEOUT
} AvoidanceFault;

typedef enum {
    AVOID_USE_TRACK, AVOID_LIMIT_TRACK, AVOID_BRAKE, AVOID_DRIVE, AVOID_RESUME_TRACK,
    AVOID_REQUEST_VISION /* Braked unless control has fresh, confirmed steering. */
} AvoidanceAction;

typedef struct {
    AvoidanceAction action;
    int16_t left_pwm;
    int16_t right_pwm;
    uint16_t track_pwm_limit;
} AvoidanceCommand;

typedef struct {
    uint16_t mm;
    uint16_t raw_mm;
    uint16_t history[3];
    uint32_t sample_ms;
    uint32_t close_sample_ms;
    uint32_t near_sample_ms;
    uint16_t close_mm;
    uint16_t near_mm;
    uint8_t history_count;
    uint8_t history_idx;
    uint8_t near_count;
    uint8_t clear_count;
    bool seen;
    bool valid;
    bool blocked;
} AvoidanceRange;

/* Preserve the original avoidance leg and its deadline across tentative locks. */
typedef struct {
    AvoidancePhase search;
    uint32_t search_ms;
    int32_t search_left, search_right;
    uint32_t noise_ms, center_ms, gap_ms;
    uint32_t correction_ms;
    int32_t correction_yaw_mm; /* Wheel difference at start of this steering direction. */
    int8_t correction_side;
    uint32_t stripe_ms, grace_ms;
    int32_t grace_left, grace_right;
    bool stripe_seen, grace, grace_expired;
    bool early, converged, suppress;
    uint16_t best_offset;
    int32_t reject_left, reject_right;
    uint32_t reject_ms;
    const char *verify_exit;
    int32_t start_left, start_right;
    int32_t band_left, band_right;
    uint16_t missed_twice, gap_twice, travel_twice;
    uint32_t wide_ms;
    uint16_t wide_travel;
    float previous_mm;
    bool blanked, gap, band, broad, correcting, turned, saw_gap, wide_shift;
} RejoinCheck;

/* Local gray acquisition only. No new UART mode or vision steering permission. */
typedef struct {
    uint32_t since_ms, last_black_ms, wide_ms;
    uint16_t start_turn;
    int8_t side;
    bool active, wide;
} RescueContact;

typedef struct {
    uint32_t speed_word;
    RescueContact contact;
    /* One bounded pivot per continuous full-black contact in MAP rescue. */
    struct {
        bool enabled, advancing, active;
        uint8_t dark_samples;
        int8_t direction;
        uint32_t start_ms, last_drive_ms;
        uint16_t start_turn;
    } cross;
    RejoinCheck check;
    AvoidanceRange ranges[3]; /* Left, front, right. */
    AvoidancePhase phase;
    AvoidanceFault fault;
    const char *rescue_exit; /* Last terminal rescue limit, if any. */
    const char *check_trigger; /* Why FOLLOW entered CHECK, before the stopped recheck. */
    uint32_t phase_ms;
    uint32_t last_step_ms;
    uint32_t missing_since_ms;
    uint32_t last_bias_ms;
    uint32_t scan_dwell_ms;
    uint32_t approach_ms;
    int32_t approach_left_mm, approach_right_mm;
    uint16_t approach_range_mm;
    int32_t entry_left_mm;
    int32_t entry_right_mm;
    int32_t pose_left_mm;
    int32_t pose_right_mm;
    int32_t follow_left_mm;
    int32_t follow_right_mm;
    int32_t curve_bias; /* < 0: recent left curve, > 0: recent right curve. */
    int32_t line_bias;  /* Filtered gray error_mm * 16 (< 0: left curve, > 0: right curve). */
    int64_t entry_yaw_mm;
    int64_t target_yaw_scaled; /* Desired yaw_mm * 1000 during arc orbit/rejoin. */
    int64_t align_start_yaw_mm;
    int64_t align_line_yaw_mm;
    bool align_saw_center;
    int64_t orbit_arc_twice_mm;
    int64_t forward_scaled;
    int64_t lateral_scaled;
    uint16_t pass_mm;
    uint16_t radius_mm;
    uint16_t rejoin_travel_mm;
    uint16_t scan_left_front_mm;
    uint16_t scan_right_front_mm;
    uint16_t scan_center_front_mm;
    uint16_t scan_left_side_mm;
    uint16_t scan_right_side_mm;
    int8_t side; /* -1 = left, +1 = right. */
    uint8_t scan_stage;
    uint8_t scan_trims;
    bool approach_seen;
    int8_t scan_line_hint; /* -1 = left line seen, +1 = right line seen, 0 = none. */
    uint8_t align_stage;
    uint8_t opposite_frames;
    bool completing_entry;
    uint8_t dark_floor_retries;
    uint8_t white_frames;
    uint8_t centered_frames;
    uint8_t contact_frames;
    bool stepped;
    bool missing;
    bool left_line;
    bool has_follow_pose;
    uint8_t preset_pin, route_pin;
    int8_t last_side, edge_dir;
    uint32_t handoff_ms, edge_ms;
    int32_t handoff_left, handoff_right;
    uint16_t edge_twice;
    bool repeat_check, edge_tried;
    bool post_bypass;
    bool post_bypass_side_clear;
    bool extended_search, ordinary_search, realigning, left_origin;
    int8_t visual_bypass; /* Fresh CHECK or confirmation scan hint. Never triggers CHECK. */
    bool visual_used, preset_confirmed, preset_used;
    uint16_t rescue_twice;
    int32_t rescue_left, rescue_right;
    uint8_t retries, attempts, failed_align;
    uint16_t rescue_turn;
    uint32_t rescue_start;
    int32_t outward_start;
    bool steep_miss;
} ObstacleAvoidance;

enum { MAP_LIMIT_MS = 30000, MAP_LIMIT_MM = 3000, MAP_TURN_MM = 2400 };
bool rescue_permitted(const ObstacleAvoidance *a, int direction, bool pivot);

/* Zero-initialize or reset once before enabling motion. */
void obstacle_avoidance_reset(ObstacleAvoidance *avoidance);
void obstacle_avoidance_record(ObstacleAvoidance *avoidance, const Pa6SonarReading *reading);

/* Call once per gray frame, every 5 or 10 ms. Travel is signed cumulative mm, forward positive.
 * DRIVE outputs signed per-mille PWM. LIMIT_TRACK preserves the follower's wheel ratio.
 * RESUME_TRACK asks the caller to reset follower history before using the current gray frame. */
AvoidanceCommand obstacle_avoidance_step(ObstacleAvoidance *avoidance, uint32_t now_ms,
                                        int32_t left_mm, int32_t right_mm,
                                        const LineFollowResult *line);

#endif
