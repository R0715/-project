#ifndef R08_AVOIDANCE_H
#define R08_AVOIDANCE_H

#include "car_drive.h"

/* 在系统时钟、GPIO 与 Motor_Init() 之后调用，初始化三路 HC-SR04 与控制闭环。 */
bool r08_avoidance_init(const CarConfig *car_config, const CarDriveConfig *drive_config,
                         uint32_t now_ms);

/* 放在主循环内无阻塞连续调用（建议每 1 ms 或更快）。 */
void r08_avoidance_poll(uint32_t now_ms, uint8_t black_mask);

/* 在 EXTI1 与 EXTI15_10 中断服务函数中调用，传入对应 EXTI 线掩码。 */
void r08_avoidance_echo_irq(uint32_t irq_lines);

/* 只读访问整车当前测距、速度与状态机诊断信息。 */
const CarDrive *r08_avoidance_status(void);

/* R08 J4 八路数字灰度传感器（PB10/PB11/PB8/PB9/PB5/PA5/PA12/PA15）初始化与位图读取。 */
void r08_gray_init(void);
uint8_t r08_gray_mask(bool black_high, bool ch1_is_left);

#endif
