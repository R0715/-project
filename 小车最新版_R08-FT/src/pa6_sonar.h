#ifndef PA6_SONAR_H
#define PA6_SONAR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PA6_SONAR_LEFT, PA6_SONAR_FRONT, PA6_SONAR_RIGHT
} Pa6SonarSensor;

typedef enum {
    PA6_SONAR_ECHO, PA6_SONAR_CLEAR, PA6_SONAR_FAULT
} Pa6SonarStatus;

typedef struct {
    Pa6SonarSensor sensor;
    Pa6SonarStatus status;
    uint16_t mm;
    uint32_t sample_ms;  /* Ping time on the same clock as now_ms. */
} Pa6SonarReading;

bool pa6_sonar_init(void);
bool pa6_sonar_poll(uint32_t now_ms, Pa6SonarReading *reading);

enum { PA6_SONAR_EXTI3_IRQ = 9 };
void EXTI3_IRQHandler(void);
void EXTI9_5_IRQHandler(void);
void EXTI15_10_IRQHandler(void);

#endif
