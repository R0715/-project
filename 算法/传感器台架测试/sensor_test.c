#include "line_follow.h"
#include "r08_avoidance.h"
#include "stm32f1xx.h"

enum { BAUD_RATE = 115200, REPORT_PERIOD_MS = 250, STATS_PERIOD_MS = 5000 };

typedef struct {
    uint32_t last_sample_ms;
    uint16_t echo_count;
    uint16_t clear_count;
    uint16_t fault_count;
    uint16_t min_mm;
    uint16_t max_mm;
} RangeWindow;

const uint32_t SystemCoreClock = 8000000u; /* HSI after hardware reset. */
static volatile uint32_t tick_ms;

/* The R08 sensor code takes a CarDrive. This build supplies only its range storage. */
void car_drive_init(CarDrive *drive, const CarConfig *car_config,
                    const CarDriveConfig *drive_config, uint32_t now_ms)
{
    (void)drive_config;
    car_init(&drive->controller, car_config, now_ms);
}

void car_drive_step(CarDrive *drive, uint32_t now_ms, uint8_t black_mask)
{
    (void)drive;
    (void)now_ms;
    (void)black_mask;
}

void SysTick_Handler(void)
{
    ++tick_ms;
}

void EXTI1_IRQHandler(void)
{
    r08_avoidance_echo_irq(1u << 1);
}

void EXTI15_10_IRQHandler(void)
{
    r08_avoidance_echo_irq((1u << 13) | (1u << 15));
}

static void uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    /* PA9 is USART1 TX and is wired to the core board's CH340. */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFu << 4)) | (0xAu << 4);
    USART1->BRR = (SystemCoreClock + BAUD_RATE / 2u) / BAUD_RATE;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void uart_char(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0u) {
        /* Keep sonar slots running even while sending a full report line. */
        r08_avoidance_poll(tick_ms, 0u);
    }
    USART1->DR = (uint8_t)c;
}

static void uart_write(const char *message)
{
    while (*message != '\0') {
        uart_char(*message++);
    }
}

static void uart_decimal(uint32_t value)
{
    char digits[10];
    unsigned count = 0;
    do {
        digits[count++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value != 0u);
    while (count != 0u) {
        uart_char(digits[--count]);
    }
}

static void report_range(const char *label, CarRange range)
{
    uart_write(label);
    switch (range.status) {
    case RANGE_ECHO:
        uart_decimal(range.mm);
        uart_write("mm");
        break;
    case RANGE_CLEAR:
        uart_write(">4000mm");
        break;
    case RANGE_FAULT:
        uart_write("NO_ECHO");
        break;
    case RANGE_PENDING:
        uart_write("WAIT");
        break;
    }
}

static void uart_channels(uint8_t channels)
{
    for (unsigned i = 0; i < 8u; ++i) {
        uart_char((channels & (1u << i)) != 0u ? '1' : '0');
    }
}

static void report_sample(uint32_t now, uint8_t gray, const CarRange ranges[CAR_SENSOR_COUNT])
{
    const CarRange left = ranges[CAR_LEFT];
    const CarRange front = ranges[CAR_FRONT];
    const CarRange right = ranges[CAR_RIGHT];
    uart_write("GRAY CH1..CH8=");
    uart_channels(gray);
    report_range(" | L=", left);
    report_range(" F=", front);
    report_range(" R=", right);
    uart_write(" | t=");
    uart_decimal(now);
    uart_write("ms\r\n");
}

static void record_range(RangeWindow *window, const CarRange *range)
{
    if (range->status == RANGE_PENDING || range->sample_ms == window->last_sample_ms) {
        return;
    }

    window->last_sample_ms = range->sample_ms;
    switch (range->status) {
    case RANGE_ECHO:
        if (window->echo_count == 0u || range->mm < window->min_mm) {
            window->min_mm = range->mm;
        }
        if (range->mm > window->max_mm) {
            window->max_mm = range->mm;
        }
        ++window->echo_count;
        break;
    case RANGE_CLEAR:
        ++window->clear_count;
        break;
    case RANGE_FAULT:
        ++window->fault_count;
        break;
    case RANGE_PENDING:
        break;
    }
}

static void report_window(const char *label, RangeWindow *window)
{
    uart_write(label);
    uart_write(" ok/far/fault=");
    uart_decimal(window->echo_count);
    uart_char('/');
    uart_decimal(window->clear_count);
    uart_char('/');
    uart_decimal(window->fault_count);
    if (window->echo_count != 0u) {
        uart_char(' ');
        uart_decimal(window->min_mm);
        uart_char('-');
        uart_decimal(window->max_mm);
        uart_write("mm");
    }
    *window = (RangeWindow){.last_sample_ms = window->last_sample_ms};
}

static void report_stats(uint8_t gray_flipped, RangeWindow windows[CAR_SENSOR_COUNT])
{
    uart_write("STATS 5s | GRAY_FLIP CH1..CH8=");
    uart_channels(gray_flipped);
    report_window(" | L", &windows[CAR_LEFT]);
    report_window(" | F", &windows[CAR_FRONT]);
    report_window(" | R", &windows[CAR_RIGHT]);
    uart_write("\r\n");
}

int main(void)
{
    static const CarDriveConfig bench_drive = {0};
    r08_gray_init();
    uart_init();
    uart_write("\r\nR08 sensor test v2 | STM32F103C8 | 115200 8N1\r\n");
    if (!r08_avoidance_init(&CAR_DEFAULT_CONFIG, &bench_drive, 0u)) {
        uart_write("ERROR: ultrasonic timer did not start\r\n");
        for (;;) {
        }
    }

    SysTick->LOAD = SystemCoreClock / 1000u - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;

    uint32_t last_report = 0u;
    uint32_t last_stats = 0u;
    RangeWindow windows[CAR_SENSOR_COUNT] = {0};
    uint8_t gray_seen_high = 0u;
    uint8_t gray_seen_low = 0u;
    for (;;) {
        const uint32_t now = tick_ms;
        r08_avoidance_poll(now, 0u);
        const uint8_t gray = line_follow_pack_r03((uint16_t)GPIOA->IDR,
                                                  (uint16_t)GPIOB->IDR);
        const CarRange *ranges = r08_avoidance_status()->controller.range;
        gray_seen_high |= gray;
        gray_seen_low |= (uint8_t)~gray;
        for (unsigned i = 0; i < CAR_SENSOR_COUNT; ++i) {
            record_range(&windows[i], &ranges[i]);
        }
        if (now - last_report >= REPORT_PERIOD_MS) {
            last_report = now;
            report_sample(now, gray, ranges);
        }
        if (now - last_stats >= STATS_PERIOD_MS) {
            last_stats = now;
            report_stats((uint8_t)(gray_seen_high & gray_seen_low), windows);
            gray_seen_high = 0u;
            gray_seen_low = 0u;
        }
    }
}
