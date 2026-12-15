#ifndef TURN_CAL_H
#define TURN_CAL_H
#include <stdint.h>
#include <stdbool.h>
typedef enum {NONE, PIVOT_L, PIVOT_R, ARC_L, ARC_R} Mode;
typedef enum {WHITE, CONFIRM, RELEASE, COUNTDOWN, RUN, SETTLE, LOCKED} Phase;
typedef struct {
    Phase phase;
    Mode mode;
    const char *reason;
    uint32_t since, held, last, window;
    uint8_t pattern;
    int32_t base_l, base_r, l, r, prev_l, prev_r, win_l, win_r;
    int16_t left, right;
} Cal;
extern const Mode fixed_mode;
void step(Cal *c,uint32_t now,uint8_t mask,bool clear,bool abort_run,int32_t l,int32_t r);
#endif
