#ifndef CAR_VISION_RECOVERY_H
#define CAR_VISION_RECOVERY_H
#include "vision_uart.h"

typedef enum { VIS_PASSIVE, VIS_STEER, VIS_HOLD } VisionMode;
typedef struct {
    VisionMode mode;
    uint32_t last_new_ms;
    uint8_t seq;
    bool pending;
    uint8_t left, right;
} VisionRecovery;

/* Called only during the existing slow probe. Zero state at each new loss. */
void VisionRecovery_Step(VisionRecovery *state, const VisionSnapshot *frame,
                         uint32_t now, uint32_t loss_ms, uint8_t max_percent);
#endif
