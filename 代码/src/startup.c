#include "stm32f1xx.h"
#include <stdbool.h>
#include <stddef.h>

enum { SRAM_TOP = 0x20005000u, CORE_VECTORS = 16 };

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
#include "pa6_sonar.h"
#endif
enum { VECTOR_COUNT = CORE_VECTORS + EXTI15_10_IRQn + 1 };

#if defined(__APPLE__)
#define VECTOR_SECTION "__VECTORS,__isr_vector"
extern uint8_t bss_start[] __asm__("section$start$__DATA$__bss");
extern uint8_t bss_end[] __asm__("section$end$__DATA$__bss");
#else
#define VECTOR_SECTION ".isr_vector"
extern uint8_t bss_start[], bss_end[];
extern uint8_t data_start[], data_end[];
extern const uint8_t data_load[];
#endif

int main(void);
void SysTick_Handler(void);
void USART2_IRQHandler(void);

/* Freestanding support for compiler-emitted memory operations. */
void *memset(void *dest, int value, size_t count)
{
    volatile uint8_t *bytes = dest;
    while (count != 0u) {
        *bytes++ = (uint8_t)value;
        --count;
    }
    return dest;
}

void *memcpy(void *dest, const void *src, size_t count)
{
    uint8_t *d = dest;
    const uint8_t *s = src;
    while (count != 0u) {
        *d++ = *s++;
        --count;
    }
    return dest;
}

#if defined(__APPLE__)
int64_t __divdi3(int64_t a, int64_t b)
{
    if (b == 0) {
        return 0;
    }
    const bool neg = (a < 0) != (b < 0);
    uint64_t ua = a < 0 ? 0ULL - (uint64_t)a : (uint64_t)a;
    const uint64_t ub = b < 0 ? 0ULL - (uint64_t)b : (uint64_t)b;
    uint64_t q = 0u;
    uint64_t r = 0u;
    for (unsigned i = 0u; i < 64u; ++i) {
        r = (r << 1) | (ua >> 63);
        ua <<= 1;
        q <<= 1;
        if (r >= ub) {
            r -= ub;
            q |= 1u;
        }
    }
    return neg ? (int64_t)(0ULL - q) : (int64_t)q;
}
#endif

void Reset_Handler(void)
{
#if !defined(__APPLE__)
    const uint8_t *source = data_load;
    for (uintptr_t address = (uintptr_t)data_start; address < (uintptr_t)data_end; ++address) {
        *(volatile uint8_t *)address = *source++;
    }
#endif
    for (uintptr_t address = (uintptr_t)bss_start; address < (uintptr_t)bss_end; ++address) {
        *(volatile uint8_t *)address = 0u;
    }
    /* Point VTOR to Flash base. */
    *(volatile uint32_t *)0xE000ED08u = 0x08000000u;
    __asm__ volatile ("dsb\n\tisb" ::: "memory");
    (void)main();
    for (;;) {
    }
}

static void Default_Handler(void)
{
    __disable_irq();
    /* Request system reset so PWM pins return to safe reset state on hard fault. */
    *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u;
    __asm__ volatile ("dsb" ::: "memory");
    for (;;) {
    }
}

__attribute__((section(VECTOR_SECTION), used))
const uintptr_t vector_table[VECTOR_COUNT] = {
    [0] = SRAM_TOP,
    [1] = (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Default_Handler,
    [3] = (uintptr_t)Default_Handler,
    [4] = (uintptr_t)Default_Handler,
    [5] = (uintptr_t)Default_Handler,
    [6] = (uintptr_t)Default_Handler,
    [11] = (uintptr_t)Default_Handler,
    [12] = (uintptr_t)Default_Handler,
    [14] = (uintptr_t)Default_Handler,
    [15] = (uintptr_t)SysTick_Handler,
    [CORE_VECTORS + USART2_IRQn] = (uintptr_t)USART2_IRQHandler,
#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE
    [CORE_VECTORS + PA6_SONAR_EXTI3_IRQ] = (uintptr_t)EXTI3_IRQHandler,
    [CORE_VECTORS + EXTI9_5_IRQn] = (uintptr_t)EXTI9_5_IRQHandler,
    [CORE_VECTORS + EXTI15_10_IRQn] = (uintptr_t)EXTI15_10_IRQHandler,
#endif
};
