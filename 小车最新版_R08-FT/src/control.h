#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include "line_follow.h"
#include "vision_recovery.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
#include "obstacle_avoidance.h"
#endif

typedef enum {
    WAITING, DRIVING, FINISHED, LINE_LOST, LINE_AMBIGUOUS, MOTOR_ERROR, ENCODER_RATE, CONTROL_TIMEOUT,
    CORNER_TIMEOUT,
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    AVOIDANCE_ERROR,
    AVOIDANCE_STALL,
#endif
    ESTOP,
    LIFTED
} RunState;

typedef enum { CORNER_NONE, CORNER_LEFT, CORNER_RIGHT } CornerDirection;
typedef enum { RECOVERY_IDLE, RECOVERY_PROBE, RECOVERY_WAIT } RecoveryPhase;


typedef struct {
    uint32_t speed_word;
    RunState state;
    CornerDirection direction;
    RecoveryPhase recovery;
    VisionMode vision;
    uint8_t guide_sources, guide_handoffs; /* Cumulative for this run. */
    uint8_t guide_active, guide_seq;
    int8_t guide_left, guide_right;
    uint16_t scan_mm;
    int16_t pwm_left, pwm_right; /* Signed motor commands, per mille. */
    bool guide_allowed;
    GuideReason guide_reason;
    uint8_t black_mask, stopped_mask;
    LineFollowStatus line_status;
#if PA6_AVOIDANCE
    const ObstacleAvoidance *avoid;
#endif
} ControlStatus;

void Control_Init(void);
void Control_Step(uint32_t now);
ControlStatus Control_Status(void);
#if PA6_AVOIDANCE
void Control_ResetAvoidance(void);
void Control_PollSonar(uint32_t now);
#endif

#endif
