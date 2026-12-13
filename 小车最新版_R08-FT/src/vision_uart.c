#include "vision_uart.h"
#include "stm32f1xx.h"
#include "sys_tick.h"

enum { VISION_TX_RING_SIZE = 1024u };

static uint8_t rx_buf[VISION_UART_FRAME_LEN];
static uint8_t rx_idx;
static volatile VisionSnapshot g_snap;
static char tx_ring[VISION_TX_RING_SIZE];
static uint16_t tx_head;
static uint16_t tx_tail;

static void feed_byte(uint8_t byte, uint32_t now_ms)
{
    if (rx_idx == 0u) {
        if (byte == VISION_UART_HEADER_0) {
            rx_buf[0] = byte;
            rx_idx = 1u;
        }
        return;
    }

    if (rx_idx == 1u) {
        if (byte == VISION_UART_HEADER_1) {
            rx_buf[1] = byte;
            rx_idx = 2u;
        } else if (byte == VISION_UART_HEADER_0) {
            rx_buf[0] = byte;
            rx_idx = 1u;
        } else {
            rx_idx = 0u;
        }
        return;
    }

    rx_buf[rx_idx++] = byte;
    if (rx_idx < VISION_UART_FRAME_LEN) {
        return;
    }
    rx_idx = 0u;

    uint8_t xor_sum = 0u;
    for (uint8_t i = 2u; i < 7u; ++i) {
        xor_sum ^= rx_buf[i];
    }
    if (xor_sum != rx_buf[7]) {
        g_snap.bad_checksums++;
        return;
    }

    uint8_t spd = rx_buf[2];
    if (spd > 100u) {
        spd = 100u;
    }
    g_snap.latest.speed_hint = spd;
    g_snap.latest.obs_side = rx_buf[3];
    g_snap.latest.line_offset = (int8_t)rx_buf[4];
    g_snap.latest.flags = rx_buf[5];
    g_snap.latest.seq = rx_buf[6];
    g_snap.last_rx_ms = now_ms;
    g_snap.rx_frames++;
    g_snap.has_received = true;
}

void VisionUart_Init(uint32_t baud_rate)
{
    rx_idx = 0u;
    tx_head = 0u;
    tx_tail = 0u;
    g_snap.last_rx_ms = 0u;
    g_snap.rx_frames = 0u;
    g_snap.bad_checksums = 0u;
    g_snap.has_received = false;
    g_snap.latest.speed_hint = 100u;
    g_snap.latest.obs_side = VISION_OBS_NONE;
    g_snap.latest.line_offset = VISION_UART_OFFSET_INVALID;
    g_snap.latest.flags = 0u;
    g_snap.latest.seq = 0u;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    /* PA2: AF push-pull TX (0xA); PA3: floating input RX (0x4). */
    GPIOA->CRL = (GPIOA->CRL & ~(0xFFu << 8)) | (0x4Au << 8);

    USART2->BRR = (SystemCoreClock + baud_rate / 2u) / baud_rate;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART2_IRQn);
}

void VisionUart_IrqHandler(uint32_t now_ms)
{
    const uint32_t status = USART2->SR;
    const uint32_t errors = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
    if ((status & (USART_SR_RXNE | errors)) == 0u) {
        return;
    }
    const uint8_t byte = (uint8_t)USART2->DR;
    if ((status & errors) != 0u) {
        return;
    }
    feed_byte(byte, now_ms);
}

void USART2_IRQHandler(void)
{
    VisionUart_IrqHandler(SysTick_Millis());
}

void VisionUart_GetSnapshot(VisionSnapshot *out)
{
    if (out == (void *)0) {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = g_snap;
    __set_PRIMASK(primask);
}

bool VisionUart_IsFresh(const VisionSnapshot *snap, uint32_t now_ms, uint32_t timeout_ms)
{
    if (snap == (void *)0 || !snap->has_received) {
        return false;
    }
    return (uint32_t)(now_ms - snap->last_rx_ms) <= timeout_ms;
}

void VisionUart_PollTx(void)
{
    if (tx_tail != tx_head && (USART2->SR & USART_SR_TXE) != 0u) {
        USART2->DR = (uint8_t)tx_ring[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % VISION_TX_RING_SIZE);
    }
}

bool VisionUart_TxBusy(void)
{
    return tx_tail != tx_head;
}

void VisionUart_PutChar(char c)
{
    const uint16_t next = (uint16_t)((tx_head + 1u) % VISION_TX_RING_SIZE);
    if (next != tx_tail) {
        tx_ring[tx_head] = c;
        tx_head = next;
    }
    VisionUart_PollTx();
}
