#ifndef CAR_MOTOR_H
#define CAR_MOTOR_H

#include <stdint.h>

/* 裸板轮趣线序占用 PB0/PB1（右超声波引脚）；三超声整车固定使用 R08 线序。 */
#define MOTOR_PINOUT_R08 1
#define MOTOR_PINOUT_WHEELTEC 2
#ifndef MOTOR_PINOUT
#define MOTOR_PINOUT MOTOR_PINOUT_R08
#endif

/* 初始化电机 PWM 输出与双路正交编码器，初始保持停车。 */
void Motor_Init(void);

/*
 * 设置左右轮开环 PWM 千分比命令，范围 -1000..1000。
 * 正数表示该侧车轮朝车头方向前进，负数倒转，0 请求停止；超限自动限幅。
 */
void Motor_SetPWM(int16_t left, int16_t right);

/* 请求双轮同时停止（制动或滑行方式由底层配置决定）。 */
void Motor_Stop(void);

/*
 * 读取初始化以来的左右轮有符号累计编码器脉冲数。
 * 车轮朝前旋转时计数递增，读取不清空累计值。
 */
void Encoder_GetCounts(int32_t *left, int32_t *right);

#endif
