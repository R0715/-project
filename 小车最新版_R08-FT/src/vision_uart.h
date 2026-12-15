#ifndef CAR_VISION_UART_H
#define CAR_VISION_UART_H

#include <stdbool.h>
#include <stdint.h>

#define VISION_UART_FRAME_LEN          8u
#define VISION_UART_HEADER_0           0xAAu
#define VISION_UART_HEADER_1           0x55u
#define VISION_UART_OFFSET_INVALID     127
#define VISION_UART_DEFAULT_TIMEOUT_MS 250u

typedef enum {
    VISION_OBS_NONE   = 0,
    VISION_OBS_LEFT   = 1,
    VISION_OBS_RIGHT  = 2,
    VISION_OBS_CENTER = 3
} VisionObsSide;

enum {
    VISION_FLAG_FINISH_LINE = (1u << 0),
    VISION_FLAG_CURVE_AHEAD = (1u << 1),
    VISION_FLAG_LINE_VALID  = (1u << 2),
    VISION_FLAG_MEMORY = 8, VISION_FLAG_MAP = 16,
    VISION_FLAG_SWEEP = 32, VISION_FLAG_SPIN = 64,
    VISION_SIDE = 0x80, VISION_MAP_DRIVE = 0x90, VISION_MAP_TURN = 0xA0, VISION_MAP_WAIT = 0xB0,
    VISION_REALIGN = 0xC0, /* non-moving request, never a motor command */
    VISION_ESTOP = 0xD0,   /* immediate remote emergency stop */
    VISION_SPEED = 0xF0,   /* WAIT only, packed SPEED1 data */
    VISION_PRESET = 0xE0   /* surveyed obstacle side, CHECK only */
};

typedef struct {
    uint8_t speed_hint;  /* 0~100: RDK X5 建议最大速度百分比 */
    uint8_t obs_side;    /* VisionObsSide */
    int8_t  line_offset; /* -100~+100 (正值偏右), 127=无效 */
    uint8_t flags;       /* VISION_FLAG_* 位掩码 */
    uint8_t seq;         /* 滚动帧序号 */
} VisionDecision;

typedef struct {
    uint32_t last_rx_ms;
    uint32_t rx_frames;
    uint32_t bad_checksums;
    bool     has_received;
    VisionDecision latest;
} VisionSnapshot;

/* 初始化 USART2（PA2=TX, PA3=RX, 115200 8N1）并开启接收中断。 */
void VisionUart_Init(uint32_t baud_rate);

/* 在 USART2_IRQHandler 中调用，读取新字节并推进 8 字节协议状态机。 */
void VisionUart_IrqHandler(uint32_t now_ms);

/* 原子读取最新一帧视觉数据快照。 */
void VisionUart_GetSnapshot(VisionSnapshot *out);

/* 判断视觉数据是否在 timeout_ms（默认 250 ms）内有效。 */
bool VisionUart_IsFresh(const VisionSnapshot *snap, uint32_t now_ms, uint32_t timeout_ms);

/* USART2（PA2 TX）非阻塞文本回传接口，用于向 RDK X5 实时镜像调试日志。 */
void VisionUart_PutChar(char c);
void VisionUart_PollTx(void);
bool VisionUart_TxBusy(void);

#endif /* CAR_VISION_UART_H */
