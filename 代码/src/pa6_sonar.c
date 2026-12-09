#include "pa6_sonar.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
#include "motor.h"
#include "stm32f1xx.h"

enum {
    TRIG_PULSE_US = 12,
    SLOT_US = 40000,
    RISE_TIMEOUT_US = 3000,
    ECHO_TIMEOUT_US = 37500,
    MIN_RANGE_MM = 20,
    MAX_RANGE_MM = 4000,
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    EXTI9_ECHO_LINE = 1u << 9,
    EXTI15_10_ECHO_LINES = (1u << 13) | (1u << 15),
    ECHO_LINES = EXTI9_ECHO_LINE | EXTI15_10_ECHO_LINES,
    ECHO_GPIO_MODE = 0x4u /* Floating input required on 5V-tolerant FT pins. */
#else
    EXTI3_ECHO_LINE = 1u << 3,
    EXTI15_10_ECHO_LINES = (1u << 13) | (1u << 15),
    ECHO_LINES = EXTI3_ECHO_LINE | EXTI15_10_ECHO_LINES,
    ECHO_GPIO_MODE = 0x8u /* Pull-down input, level-shifted externally. */
#endif
};

typedef struct {
    GPIO_TypeDef *port;
    uint8_t exti_port;
    uint8_t trig;
    uint8_t echo;
} SonarPins;

typedef enum { IDLE, WAIT_RISE, WAIT_FALL, ECHO_COMPLETE } EchoPhase;

#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
static const SonarPins sonar_pins[] = {
    [PA6_SONAR_LEFT]  = {GPIOB, 1, 12, 9},
    [PA6_SONAR_FRONT] = {GPIOB, 1, 14, 15},
    [PA6_SONAR_RIGHT] = {GPIOB, 1, 0, 13}
};
#else
static const SonarPins sonar_pins[] = {
    [PA6_SONAR_LEFT] = {GPIOB, 1, 12, 13},
    [PA6_SONAR_FRONT] = {GPIOB, 1, 14, 15},
    [PA6_SONAR_RIGHT] = {GPIOA, 0, 2, 3}
};
#endif
static const Pa6SonarSensor ping_order[] = {
    PA6_SONAR_FRONT, PA6_SONAR_LEFT, PA6_SONAR_FRONT, PA6_SONAR_RIGHT
};

static bool initialized;
static uint32_t cycles_per_us;
static uint32_t ping_ms;
static unsigned next_slot;
static volatile uint32_t trigger_at;
static volatile uint32_t rise_at;
static volatile uint32_t echo_cycles;
static volatile Pa6SonarSensor active_sensor;
static volatile EchoPhase phase;

static void gpio_mode(GPIO_TypeDef *port, unsigned pin, uint32_t mode)
{
    volatile uint32_t *const config = pin < 8u ? &port->CRL : &port->CRH;
    const unsigned shift = (pin % 8u) * 4u;
    *config = (*config & ~(0xFu << shift)) | (mode << shift);
}

bool pa6_sonar_init(void)
{
    initialized = false;
    EXTI->IMR &= ~(uint32_t)ECHO_LINES;
    cycles_per_us = SystemCoreClock / 1000000u;
    if (cycles_per_us == 0u) {
        return false;
    }

    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    (void)RCC->APB2ENR;
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    /* Release PB3 from JTAG while keeping SWD and any timer remap intact. */
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG_Msk) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
#endif
    for (unsigned i = 0u; i < sizeof sonar_pins / sizeof sonar_pins[0]; ++i) {
        const SonarPins *const pins = &sonar_pins[i];
        /* Prepare Trig low before changing pin modes. */
        pins->port->BRR = 1u << pins->trig;
        gpio_mode(pins->port, pins->trig, 0x2u);  /* 2 MHz push-pull output. */
#if MOTOR_PINOUT != MOTOR_PINOUT_R08_FT
        pins->port->BRR = 1u << pins->echo;
#endif
        gpio_mode(pins->port, pins->echo, ECHO_GPIO_MODE);
        const unsigned shift = (pins->echo % 4u) * 4u;
        const unsigned word = pins->echo / 4u;
        AFIO->EXTICR[word] = (AFIO->EXTICR[word] & ~(0xFu << shift)) |
                             ((uint32_t)pins->exti_port << shift);
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t start = DWT->CYCCNT;
    __NOP();
    __NOP();
    if (DWT->CYCCNT == start) {
        return false;
    }

    phase = IDLE;
    next_slot = 0u;
    trigger_at = DWT->CYCCNT;
    EXTI->RTSR |= ECHO_LINES;
    EXTI->FTSR |= ECHO_LINES;
    EXTI->PR = ECHO_LINES;
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    NVIC_EnableIRQ(EXTI9_5_IRQn);
#else
    NVIC_EnableIRQ(PA6_SONAR_EXTI3_IRQ);
#endif
    NVIC_EnableIRQ(EXTI15_10_IRQn);
    initialized = true;
    return true;
}

static void echo_irq(uint32_t irq_lines)
{
    const uint32_t pending = EXTI->PR & irq_lines;
    EXTI->PR = pending;
    if (phase != WAIT_RISE && phase != WAIT_FALL) {
        return;
    }
    const SonarPins *const pins = &sonar_pins[active_sensor];
    const uint32_t bit = 1u << pins->echo;
    if ((pending & bit) == 0u) {
        return;
    }

    const uint32_t edge = DWT->CYCCNT;
    const uint32_t elapsed = edge - trigger_at;
    const bool high = (pins->port->IDR & bit) != 0u;
    if (phase == WAIT_RISE && high && elapsed < RISE_TIMEOUT_US * cycles_per_us) {
        rise_at = edge;
        phase = WAIT_FALL;
    } else if (phase == WAIT_FALL && !high && elapsed < ECHO_TIMEOUT_US * cycles_per_us) {
        echo_cycles = edge - rise_at;
        phase = ECHO_COMPLETE;
        EXTI->IMR &= ~bit;
    }
}

void EXTI3_IRQHandler(void)
{
#if MOTOR_PINOUT != MOTOR_PINOUT_R08_FT
    echo_irq(EXTI3_ECHO_LINE);
#endif
}

void EXTI9_5_IRQHandler(void)
{
#if MOTOR_PINOUT == MOTOR_PINOUT_R08_FT
    echo_irq(EXTI9_ECHO_LINE);
#endif
}

void EXTI15_10_IRQHandler(void)
{
    echo_irq(EXTI15_10_ECHO_LINES);
}

static bool finish_echo(Pa6SonarReading *reading)
{
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const EchoPhase current = phase;
    const uint32_t elapsed = DWT->CYCCNT - trigger_at;
    const bool rise_timed_out = current == WAIT_RISE && elapsed >= RISE_TIMEOUT_US * cycles_per_us;
    const bool fall_timed_out = current == WAIT_FALL && elapsed >= ECHO_TIMEOUT_US * cycles_per_us;
    if (current != ECHO_COMPLETE && !rise_timed_out && !fall_timed_out) {
        __set_PRIMASK(irq_mask);
        return false;
    }

    const Pa6SonarSensor sensor = active_sensor;
    const uint32_t bit = 1u << sonar_pins[sensor].echo;
    const uint32_t width = echo_cycles;
    EXTI->IMR &= ~bit;
    EXTI->PR = bit;
    phase = IDLE;
    __set_PRIMASK(irq_mask);

    *reading = (Pa6SonarReading){sensor, PA6_SONAR_FAULT, 0u, ping_ms};
    if (fall_timed_out) {
        reading->status = PA6_SONAR_CLEAR;
        reading->mm = MAX_RANGE_MM;
    } else if (!rise_timed_out) {
        const uint32_t mm = (width / cycles_per_us * 10u + 29u) / 58u;
        if (mm > MAX_RANGE_MM) {
            reading->status = PA6_SONAR_CLEAR;
            reading->mm = MAX_RANGE_MM;
        } else {
            reading->status = PA6_SONAR_ECHO;
            reading->mm = mm < MIN_RANGE_MM ? MIN_RANGE_MM : (uint16_t)mm;
        }
    }
    return true;
}

static bool next_ping(uint32_t now_ms, Pa6SonarReading *reading)
{
    const Pa6SonarSensor sensor = ping_order[next_slot];
    const SonarPins *const pins = &sonar_pins[sensor];
    next_slot = (next_slot + 1u) % (sizeof ping_order / sizeof ping_order[0]);
    const uint32_t trig_bit = 1u << pins->trig;
    const uint32_t echo_bit = 1u << pins->echo;
    trigger_at = DWT->CYCCNT;
    if ((pins->port->IDR & echo_bit) != 0u) {
        *reading = (Pa6SonarReading){sensor, PA6_SONAR_FAULT, 0u, now_ms};
        return true;
    }

    ping_ms = now_ms;
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    active_sensor = sensor;
    EXTI->PR = echo_bit;
    phase = WAIT_RISE;
    EXTI->IMR |= echo_bit;
    pins->port->BSRR = trig_bit;
    const uint32_t high_at = DWT->CYCCNT;
    __set_PRIMASK(irq_mask);
    /* Hold Trig for 12 us. Echo capture runs in EXTI while the loop continues. */
    while (DWT->CYCCNT - high_at < TRIG_PULSE_US * cycles_per_us) {
        __NOP();
    }
    pins->port->BRR = trig_bit;
    return false;
}

bool pa6_sonar_poll(uint32_t now_ms, Pa6SonarReading *reading)
{
    if (!initialized) {
        return false;
    }
    if (phase != IDLE) {
        return finish_echo(reading);
    }
    if (DWT->CYCCNT - trigger_at < SLOT_US * cycles_per_us) {
        return false;
    }
    return next_ping(now_ms, reading);
}
#endif
