#ifndef VISION_UART_H
#define VISION_UART_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_UART_FRAME_LEN      8u
#define VISION_UART_HEADER_0       0xAAu
#define VISION_UART_HEADER_1       0x55u
#define VISION_UART_OFFSET_INVALID 127
#define VISION_UART_DEFAULT_TIMEOUT_MS 250u

typedef enum {
    VISION_OBS_NONE = 0,
    VISION_OBS_LEFT = 1,
    VISION_OBS_RIGHT = 2,
    VISION_OBS_CENTER = 3
} VisionObsSide;

enum {
    VISION_FLAG_FINISH_LINE = (1u << 0),
    VISION_FLAG_CURVE_AHEAD = (1u << 1),
    VISION_FLAG_LINE_VALID  = (1u << 2)
};

typedef struct {
    uint8_t speed_hint;   /* 0~100: RDK X5 建议最大速度百分比 */
    uint8_t obs_side;     /* VisionObsSide */
    int8_t  line_offset;  /* -100~+100 (正值偏右), 127=无效 */
    uint8_t flags;        /* VISION_FLAG_* 位掩码 */
    uint8_t seq;          /* 滚动帧序号 */
} VisionDecisionC;

typedef struct {
    uint8_t rx_buf[VISION_UART_FRAME_LEN];
    uint8_t rx_idx;
    uint32_t last_rx_ms;
    uint32_t rx_frames;
    uint32_t bad_checksums;
    bool has_received;
    VisionDecisionC latest;
} VisionUartState;

void VisionUart_Init(VisionUartState *state);
bool VisionUart_FeedByte(VisionUartState *state, uint8_t byte, uint32_t now_ms);
bool VisionUart_IsFresh(const VisionUartState *state, uint32_t now_ms, uint32_t timeout_ms);
uint8_t VisionUart_EffectiveSpeed(const VisionUartState *state,
                                  uint8_t base_percent,
                                  uint32_t now_ms,
                                  uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* VISION_UART_H */
