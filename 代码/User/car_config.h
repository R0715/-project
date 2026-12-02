#ifndef CAR_USER_CONFIG_H
#define CAR_USER_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * 1. 八路灰度传感器参数（R08 J4：PB10/PB11/PB8/PB9/PB5/PA5/PA12/PA15）
 * ========================================================================== */
/* 台架实测感为红板：白底输出高电平(1)、黑线输出低电平(0)，故此处为 false。 */
#define CAR_GRAY_BLACK_IS_HIGH    false
/* 沿车头前进方向看，CH1 在车身最左侧时设为 true；装车后若相反改为 false。 */
#define CAR_GRAY_CH1_IS_LEFT      true

/* ==========================================================================
 * 2. 电机与编码器通道极性（R08 J5 电机控制 / J6 编码器反馈）
 * ========================================================================== */
/* false：D157B A 路接左轮、B 路接右轮；若实车反接则改为 true。 */
#define CAR_MOTOR_SWAP_AB         false
/* 左右电机正转极性（+1 或 -1），架空确认两轮给正值均朝车头方向转动。 */
#define CAR_LEFT_DRIVE_SIGN       1
#define CAR_RIGHT_DRIVE_SIGN      (-1)
/* 左右编码器计数极性（+1 或 -1），手转标定确认车轮朝前转时计数递增为正。 */
#define CAR_LEFT_ENCODER_SIGN     (-1)
#define CAR_RIGHT_ENCODER_SIGN    (-1)

/* ==========================================================================
 * 3. 编码器每圈脉冲数标定与驱动限幅
 *    注意：未完成台架标定前保持 0，此时小车保持安全锁定刹车，仅通过串口输出
 *    灰度和三路超声波数据；实测填入每圈计数（MG310 1:20 四倍频约 1040）后，
 *    上电自动解锁进入全自动循迹避障。
 * ========================================================================== */
#define CAR_LEFT_COUNTS_PER_TURN  0u
#define CAR_RIGHT_COUNTS_PER_TURN 0u
#define CAR_WHEEL_CIRCUMFERENCE_MM 151u   /* Ø48 mm 轮胎周长初值，按实测微调 */
#define CAR_DRIVE_PWM_LIMIT       550u    /* 速度闭环最大输出千分比（0..1000） */

/* ==========================================================================
 * 4. V18 车架几何与赛段运行参数
 * ========================================================================== */
#define CAR_WHEEL_TRACK_MM        147     /* V18 车架两轮中心距 146.6 mm */
#define CAR_CRUISE_SPEED_MM_S     175     /* 正常循迹巡航线速度 (mm/s) */
#define CAR_BYPASS_SPEED_MM_S     115     /* 绕障阶段线速度 (mm/s) */
#define CAR_DIAGONAL_MM           270     /* 绕障斜向横移行程 (mm) */
#define CAR_CLEARANCE_RUN_MM      405     /* 绕过障碍直行余量行程 (mm) */
#define CAR_START_SEEK_MM         65      /* 起步探头在线后时的前探上限 (mm) */
#define CAR_FINISH_MIN_MM         2500    /* 启用终点横线判定的最小行驶里程 (mm) */
#define CAR_FINISH_ROLL_MM        25      /* 识别终点线后继续前移停车距离 (mm) */
#define CAR_FINISH_WINDOW_MM      45      /* 终点宽黑带采样窗口 (mm) */

/* ==========================================================================
 * 5. 调试串口（核心板 CH340 / USART1）参数
 * ========================================================================== */
#define CAR_DEBUG_BAUD_RATE       115200u
#define CAR_TELEMETRY_PERIOD_MS   500u

#endif
