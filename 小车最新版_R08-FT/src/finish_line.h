#ifndef FINISH_LINE_H
#define FINISH_LINE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FINISH_NONE, FINISH_FULL, FINISH_WIDE, FINISH_LEFT_FIRST, FINISH_RIGHT_FIRST
} FinishMark;

typedef struct {
    int32_t left_mm, right_mm;
    uint32_t start_ms;
    uint8_t broad_frames;
    bool active, inner, middle;
} FinishSweep;

typedef struct {
    FinishSweep from_left, from_right;
    uint32_t last_ms, last_band_ms;
    uint8_t previous, wide_frames;
} FinishDetector;

/* CH1 is bit 0. Call only during eligible tracking, after the fourth bypass.
 * Both wheel distances are cumulative mm. Clear on any interruption. */
FinishMark finish_line_step(FinishDetector *d, uint8_t mask, uint32_t now,
                            int32_t left_mm, int32_t right_mm);

#endif
