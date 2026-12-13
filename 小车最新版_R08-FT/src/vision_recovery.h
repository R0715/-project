#ifndef CAR_VISION_RECOVERY_H
#define CAR_VISION_RECOVERY_H
#include "vision_uart.h"

typedef enum { VIS_PASSIVE, VIS_STEER } VisionMode;
typedef struct {
    VisionMode mode;
    uint32_t last_new_ms;
    uint8_t seq;
    bool pending;
    uint8_t left, right;
} VisionRecovery;

/* Called only during the braked wait. Require frames received after it began. */
void VisionRecovery_Step(VisionRecovery *state, const VisionSnapshot *frame,
                         uint32_t now, uint32_t wait_ms, uint8_t max_percent);
#endif
