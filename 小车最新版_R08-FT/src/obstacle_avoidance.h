#ifndef OBSTACLE_AVOIDANCE_H
#define OBSTACLE_AVOIDANCE_H

#include "line_follow.h"
#include "pa6_sonar.h"

enum {
    AVOIDANCE_RANGE_MAX_AGE_MS = 260, FINISH_MIN_OBSTACLES = 4,
    WHEEL_TRACK_MM = 147, FOLLOW_LIMIT_PWM = 220
};

typedef enum {
    /* Preserve the numeric IDs of phases stored in the R08 Flash log. */
    AVOID_FOLLOW = 0, AVOID_TURN_OUT = 3, AVOID_ALIGN = 5, AVOID_PASS = 6,
    AVOID_TURN_IN, AVOID_REJOIN, AVOID_STOPPED, AVOID_VERIFY, AVOID_PERP_RETRY, AVOID_CREEP, AVOID_BEND
} AvoidancePhase;

typedef enum {
    AVOID_NO_FAULT, AVOID_SONAR_FAULT, AVOID_NO_SPACE, AVOID_PHASE_TIMEOUT, AVOID_LINE_TIMEOUT
} AvoidanceFault;

typedef enum {
    AVOID_USE_TRACK, AVOID_LIMIT_TRACK, AVOID_BRAKE, AVOID_DRIVE, AVOID_RESUME_TRACK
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
    uint16_t close_mm;
    uint8_t history_count;
    uint8_t history_idx;
    uint8_t near_count;
    uint8_t clear_count;
    bool seen;
    bool valid;
} AvoidanceRange;

/* Preserve the original avoidance leg and its deadline across tentative locks. */
typedef struct {
    AvoidancePhase search;
    uint32_t search_ms;
    int32_t search_left, search_right;
    uint32_t noise_ms, center_ms, gap_ms;
    int32_t start_left, start_right;
    uint16_t missed_twice, gap_twice, travel_twice;
    float previous_mm;
    bool blanked, gap;
} RejoinCheck;

typedef struct {
    RejoinCheck check;
    AvoidanceRange ranges[3]; /* Left, front, right. */
    AvoidancePhase phase;
    AvoidanceFault fault;
    uint32_t phase_ms;
    uint32_t last_step_ms;
    uint32_t missing_since_ms;
    uint32_t bypass_ms, blocked_ms, guard_ms;
    int32_t entry_left_mm, entry_right_mm;
    int32_t pose_left_mm, pose_right_mm;
    int64_t entry_yaw_mm; /* Left minus right at the start of this obstacle. */
    int64_t guard_twice;
    uint16_t obstacle_count; /* New confirmations since reset, including this bypass. */
    int8_t side; /* -1 = left, +1 = right. */
    int8_t bend_dir; /* Actual stripe direction, independent of bypass side. */
    uint8_t bend_frames;
    bool saw_center;
    uint8_t attempts;
    uint8_t white_frames, centered_frames, contact_frames, wide_frames;
    bool stepped, missing, left_line, blocked_wait;
    bool guarding, post_bypass;
} ObstacleAvoidance;

/* Zero-initialize or reset once before enabling motion. */
void obstacle_avoidance_reset(ObstacleAvoidance *avoidance);
void obstacle_avoidance_record(ObstacleAvoidance *avoidance, const Pa6SonarReading *reading);

/* Call once per gray frame, every 5 or 10 ms. Travel is signed cumulative mm, forward positive.
 * DRIVE outputs 0..340 per-mille PWM. LIMIT_TRACK preserves the follower's wheel ratio.
 * RESUME_TRACK asks the caller to reset follower history before using the current gray frame. */
AvoidanceCommand obstacle_avoidance_step(ObstacleAvoidance *avoidance, uint32_t now_ms,
                                        int32_t left_mm, int32_t right_mm,
                                        const LineFollowResult *line);

#endif
