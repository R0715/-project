#include <assert.h>
#include <stdint.h>
#include <string.h>

#define CAR_STM32F1XX_H

typedef struct {
    volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR;
} GPIO_TypeDef;

typedef struct {
    volatile uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR;
} RCC_TypeDef;

typedef struct {
    volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR;
} USART_TypeDef;

static GPIO_TypeDef fake_gpioa;
static RCC_TypeDef fake_rcc;
static USART_TypeDef fake_usart2;
static uint32_t fake_primask;
static unsigned fake_enabled_irq;
static uint32_t fake_tick_ms;

#define GPIOA (&fake_gpioa)
#define RCC (&fake_rcc)
#define USART2 (&fake_usart2)

#define RCC_APB2ENR_IOPAEN (1u << 2)
#define RCC_APB1ENR_USART2EN (1u << 17)
#define USART_SR_PE (1u << 0)
#define USART_SR_FE (1u << 1)
#define USART_SR_NE (1u << 2)
#define USART_SR_ORE (1u << 3)
#define USART_SR_RXNE (1u << 5)
#define USART_SR_TXE (1u << 7)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_UE (1u << 13)

enum { USART2_IRQn = 38 };
const uint32_t SystemCoreClock = 8000000u;

static void NVIC_EnableIRQ(unsigned irq) { fake_enabled_irq = irq; }
static uint32_t __get_PRIMASK(void) { return fake_primask; }
static void __disable_irq(void) { fake_primask = 1u; }
static void __set_PRIMASK(uint32_t mask) { fake_primask = mask; }
uint32_t SysTick_Millis(void) { return fake_tick_ms; }

#include "../src/vision_uart.c"

static void push_byte(uint8_t b, uint32_t now_ms)
{
    fake_usart2.SR = USART_SR_RXNE;
    fake_usart2.DR = b;
    VisionUart_IrqHandler(now_ms);
}

static void push_frame(uint8_t spd, uint8_t obs, int8_t off, uint8_t flags, uint8_t seq, uint32_t now_ms)
{
    const uint8_t xor_sum = (uint8_t)(spd ^ obs ^ (uint8_t)off ^ flags ^ seq);
    const uint8_t frame[8] = { 0xAAu, 0x55u, spd, obs, (uint8_t)off, flags, seq, xor_sum };
    for (unsigned i = 0u; i < 8u; ++i) {
        push_byte(frame[i], now_ms);
    }
}

int main(void)
{
    memset(&fake_gpioa, 0, sizeof fake_gpioa);
    memset(&fake_rcc, 0, sizeof fake_rcc);
    memset(&fake_usart2, 0, sizeof fake_usart2);
    fake_primask = 0u;
    fake_enabled_irq = 0u;
    fake_tick_ms = 0u;

    VisionUart_Init(115200u);
    assert(fake_enabled_irq == USART2_IRQn);
    assert(((fake_gpioa.CRL >> 8) & 0xFFu) == 0x4Au);

    VisionSnapshot snap;
    VisionUart_GetSnapshot(&snap);
    assert(!snap.has_received);
    assert(!VisionUart_IsFresh(&snap, 100u, VISION_UART_DEFAULT_TIMEOUT_MS));

    /* 噪声与重复帧头 0xAA 后接合法帧 */
    push_byte(0x11u, 100u);
    push_byte(0xAAu, 100u);
    push_frame(140u, VISION_OBS_LEFT, -35, VISION_FLAG_FINISH_LINE | VISION_FLAG_LINE_VALID, 7u, 100u);

    VisionUart_GetSnapshot(&snap);
    assert(snap.has_received);
    assert(snap.rx_frames == 1u);
    assert(snap.bad_checksums == 0u);
    assert(snap.latest.speed_hint == 100u);
    assert(snap.latest.obs_side == VISION_OBS_LEFT);
    assert(snap.latest.line_offset == -35);
    assert(snap.latest.flags == (VISION_FLAG_FINISH_LINE | VISION_FLAG_LINE_VALID));
    assert(snap.latest.seq == 7u);
    assert(VisionUart_IsFresh(&snap, 350u, VISION_UART_DEFAULT_TIMEOUT_MS));
    assert(!VisionUart_IsFresh(&snap, 351u, VISION_UART_DEFAULT_TIMEOUT_MS));

    /* 校验和错误应被拒绝且计数递增 */
    const uint8_t bad_frame[8] = { 0xAAu, 0x55u, 30u, 1u, 0u, 4u, 8u, 0xFFu };
    for (unsigned i = 0u; i < 8u; ++i) {
        push_byte(bad_frame[i], 400u);
    }
    VisionUart_GetSnapshot(&snap);
    assert(snap.rx_frames == 1u);
    assert(snap.bad_checksums == 1u);
    assert(snap.latest.seq == 7u);

    /* USART2_IRQHandler 应读取 SysTick_Millis() 并推进接收 */
    fake_tick_ms = 500u;
    const uint8_t f2[8] = { 0xAAu, 0x55u, 45u, 2u, 12u, 4u, 9u, (uint8_t)(45u ^ 2u ^ 12u ^ 4u ^ 9u) };
    for (unsigned i = 0u; i < 8u; ++i) {
        fake_usart2.SR = USART_SR_RXNE;
        fake_usart2.DR = f2[i];
        USART2_IRQHandler();
    }
    VisionUart_GetSnapshot(&snap);
    assert(snap.rx_frames == 2u);
    assert(snap.last_rx_ms == 500u);
    assert(VisionUart_IsFresh(&snap, 600u, VISION_UART_DEFAULT_TIMEOUT_MS));

    /* Exact SPEED1 frame from the Python transmitter, including signed offset. */
    const uint8_t profile[8] = {0xaa,0x55,0x1b,0x49,0xb4,0xf0,0xd4,0x1b^0x49^0xb4^0xf0^0xd4};
    for (unsigned i=0;i<8;i++) push_byte(profile[i],610);
    VisionUart_GetSnapshot(&snap);
    assert(snap.rx_frames==3 && snap.latest.flags==VISION_SPEED && snap.latest.speed_hint==0x1b);
    assert(snap.latest.obs_side==0x49 && (uint8_t)snap.latest.line_offset==0xb4 && snap.latest.seq==0xd4);

    /* 测试 USART2 非阻塞镜像发送 */
    assert(!VisionUart_TxBusy());
    fake_usart2.SR = 0u;
    VisionUart_PutChar('O');
    VisionUart_PutChar('K');
    assert(VisionUart_TxBusy());
    fake_usart2.SR = USART_SR_TXE;
    VisionUart_PollTx();
    assert(fake_usart2.DR == (uint32_t)'O');
    assert(VisionUart_TxBusy());
    VisionUart_PollTx();
    assert(fake_usart2.DR == (uint32_t)'K');
    assert(!VisionUart_TxBusy());

    return 0;
}
