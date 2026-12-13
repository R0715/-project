#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

#include "motor_stm32.h"

#define PINOUT_TAG "R08-FT"
#ifndef CH1_IS_LEFT
#define CH1_IS_LEFT 1
#elif CH1_IS_LEFT != 1
#error "R08-FT requires CH1 on the left"
#endif

#ifndef LINE_SAMPLE_MS
#define LINE_SAMPLE_MS 10
#endif

#if LINE_SAMPLE_MS == 5
#define SAMPLE_BANNER " | 200 Hz"
#elif LINE_SAMPLE_MS == 10
#define SAMPLE_BANNER ""
#else
#error "LINE_SAMPLE_MS must be 5 or 10"
#endif

#ifndef LINE_LOSS_CONFIRM_MS
#define LINE_LOSS_CONFIRM_MS 0
#endif

#if LINE_LOSS_CONFIRM_MS == 80
#define LOSS_BANNER " | LOSS CONFIRM 80 ms"
#elif LINE_LOSS_CONFIRM_MS == 40
#define LOSS_BANNER " | LOSS CONFIRM 40 ms"
#elif LINE_LOSS_CONFIRM_MS == 15
#define LOSS_BANNER " | LOSS CONFIRM 15 ms"
#elif LINE_LOSS_CONFIRM_MS == 0
#define LOSS_BANNER ""
#else
#error "LINE_LOSS_CONFIRM_MS must be 0, 15, 40 or 80"
#endif

#ifndef LINE_LOSS_PROBE_MS
#define LINE_LOSS_PROBE_MS 0
#endif

#if LINE_LOSS_PROBE_MS == 100
#define PROBE_BANNER " | PROBE 100 ms"
#elif LINE_LOSS_PROBE_MS == 3000
#define PROBE_BANNER " | PROBE 3 s"
#elif LINE_LOSS_PROBE_MS == 0
#define PROBE_BANNER ""
#else
#error "LINE_LOSS_PROBE_MS must be 0, 100 or 3000"
#endif

#ifndef LINE_LOSS_WAIT_MS
#define LINE_LOSS_WAIT_MS 0
#endif

#if LINE_LOSS_WAIT_MS == 3000 && LINE_LOSS_PROBE_MS != 0
#define WAIT_BANNER " | WAIT 3 s"
#elif LINE_LOSS_WAIT_MS == 0
#define WAIT_BANNER ""
#else
#error "A 3000 ms wait requires a probe interval"
#endif

#endif
