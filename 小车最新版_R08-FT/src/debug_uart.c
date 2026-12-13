#include "debug_uart.h"
#include "stm32f1xx.h"

enum { TX_RING_SIZE = 1024u };

static char tx_ring[TX_RING_SIZE];
static uint16_t tx_head;
static uint16_t tx_tail;
static void (*mirror_put_char)(char c);
static void (*mirror_poll_tx)(void);
static bool (*mirror_tx_busy)(void);

void DebugUart_SetMirror(void (*put_char)(char c), void (*poll_tx)(void), bool (*tx_busy)(void))
{
    mirror_put_char = put_char;
    mirror_poll_tx = poll_tx;
    mirror_tx_busy = tx_busy;
}

void DebugUart_Init(uint32_t baud_rate)
{
    tx_head = 0u;
    tx_tail = 0u;
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    /* PA9: AF push-pull TX (0xA); PA10: floating input RX (0x4). */
    GPIOA->CRH = (GPIOA->CRH & ~(0xFFu << 4)) | (0x4Au << 4);
    USART1->BRR = (SystemCoreClock + baud_rate / 2u) / baud_rate;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void DebugUart_Poll(void)
{
    if (tx_tail != tx_head && (USART1->SR & USART_SR_TXE) != 0u) {
        USART1->DR = (uint8_t)tx_ring[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % TX_RING_SIZE);
    }
    if (mirror_poll_tx != (void *)0) {
        mirror_poll_tx();
    }
}

void DebugUart_Flush(void)
{
    while (tx_tail != tx_head || (mirror_tx_busy != (void *)0 && mirror_tx_busy())) {
        DebugUart_Poll();
    }
}

void DebugUart_PutChar(char c)
{
    const uint16_t next = (uint16_t)((tx_head + 1u) % TX_RING_SIZE);
    if (next != tx_tail) {
        tx_ring[tx_head] = c;
        tx_head = next;
    }
    if (mirror_put_char != (void *)0) {
        mirror_put_char(c);
    }
    DebugUart_Poll();
}

void DebugUart_Write(const char *text)
{
    while (*text != '\0') {
        DebugUart_PutChar(*text++);
    }
}

void DebugUart_Number(int32_t value)
{
    char digits[11];
    unsigned count = 0u;
    uint32_t magnitude = (uint32_t)value;
    if (value < 0) {
        DebugUart_PutChar('-');
        magnitude = 0u - magnitude;
    }
    do {
        digits[count++] = (char)('0' + magnitude % 10u);
        magnitude /= 10u;
    } while (magnitude != 0u);
    while (count != 0u) {
        DebugUart_PutChar(digits[--count]);
    }
}

bool DebugUart_ReadByte(uint8_t *out_byte)
{
    const uint32_t status = USART1->SR;
    const uint32_t errors = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
    if ((status & (USART_SR_RXNE | errors)) == 0u) {
        return false;
    }
    const uint8_t byte = (uint8_t)USART1->DR;
    if ((status & errors) != 0u) {
        return false;
    }
    *out_byte = byte;
    return true;
}
