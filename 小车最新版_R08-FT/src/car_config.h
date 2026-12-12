#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

#include "motor_stm32.h"

#if MOTOR_PINOUT != MOTOR_PINOUT_WHEELTEC && MOTOR_PINOUT != MOTOR_PINOUT_R08_FT
#error "This firmware requires the PA6 or R08-FT motor pinout"
#endif

#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
#define PINOUT_TAG "R08-FT"
#else
#define PINOUT_TAG "PA6"
#endif

#if !defined(CH1_IS_LEFT) || (CH1_IS_LEFT != 0 && CH1_IS_LEFT != 1)
#error "Set CH1_IS_LEFT to match the installed sensor"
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
