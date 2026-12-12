#ifndef CAR_DEBUG_UART_H
#define CAR_DEBUG_UART_H

#include <stdbool.h>
#include <stdint.h>

/* 初始化核心板板载 CH340 对应的 USART1（PA9=TX, PA10=RX）。 */
void DebugUart_Init(uint32_t baud_rate);

/* 非阻塞发送队列推进，放在主循环每圈调用，不阻塞超声波与控制环。 */
void DebugUart_Poll(void);

/* 阻塞等待发送环形缓冲区全部发完，仅用于启动阶段导出黑匣子日志。 */
void DebugUart_Flush(void);

/* 将字符串或有符号整数压入非阻塞发送环形缓冲区。 */
void DebugUart_PutChar(char c);
void DebugUart_Write(const char *text);
void DebugUart_Number(int32_t value);

/* 非阻塞读取串口收到的单字节调试指令（如 '0' 急停）；无数据时返回 false。 */
bool DebugUart_ReadByte(uint8_t *out_byte);

/* 注册可选日志镜像通道（如 USART2 转发至 RDK X5）；传 NULL 可取消。 */
void DebugUart_SetMirror(void (*put_char)(char c), void (*poll_tx)(void), bool (*tx_busy)(void));

#endif
