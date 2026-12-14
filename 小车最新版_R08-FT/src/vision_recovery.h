#ifndef CAR_VISION_RECOVERY_H
#define CAR_VISION_RECOVERY_H
#include "vision_uart.h"

typedef enum { VIS_PASSIVE, VIS_STEER } VisionMode;
enum { GUIDE_CAMERA = 1, GUIDE_MEMORY = 2, GUIDE_MAP = 4, GUIDE_SWEEP = 8, GUIDE_SPIN = 16 };
typedef enum {
    GUIDE_IDLE, GUIDE_STALE, GUIDE_INVALID, GUIDE_CONFIRM, GUIDE_DRIVING,
    GUIDE_GRAY, GUIDE_BLOCKED, GUIDE_WAIT, GUIDE_FRONT, GUIDE_LEFT, GUIDE_RIGHT, GUIDE_SETTLE
} GuideReason;
typedef struct {
    VisionMode mode;
    GuideReason reason;
    uint32_t last_new_ms;
    uint8_t seq;
    bool pending, pivot;
    int8_t angle; /* signed units of two degrees */
    int8_t left, right;
    uint8_t source;
} VisionRecovery;

/* Called only during the braked wait. Require frames received after it began. */
void VisionRecovery_Step(VisionRecovery *state, const VisionSnapshot *frame,
                         uint32_t now, uint32_t wait_ms, uint8_t max_percent);
#endif
