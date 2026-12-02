# 自动循迹避障小车 · 整车分层工程（STM32F103C8T6 + R08 载板）

本目录按清晰易读的 **5 层嵌入式结构**（`Start / System / HARDWARE / Control / User`）整理全车代码，老师、评委和队员只需打开 `User/` 下的三个文件即可看清整车运行全流程。

## 目录导览

```text
代码/
├── User/                           # 【从这里开始阅读】整车入口与参数总表
│   ├── car_config.h                # 全车唯一调参文件（极性、每圈脉冲数、轮距 147mm、巡航速度）
│   ├── main.c                      # 整车主程序（初始化顺序 + 无阻塞 while(1) 主循环 + 串口遥测）
│   └── stm32f1xx_it.c / .h         # 全部中断服务入口（SysTick 1ms、EXTI1/13/15 超声波回波）
├── Control/                        # 决策与闭环控制层（纯标准 C11，零硬件寄存器依赖）
│   ├── car_control.c / .h          # 13 状态自动状态机（起步寻线 → 循迹 → 五步绕障 → 终点停车）
│   ├── car_drive.c / .h            # 10 ms 编码器里程换算 + PI 速度闭环 + 堵转/超速保护
│   └── line_follow*.c / .h         # 独立八路灰度开环 PD 循迹模块（供纯循迹调试与单测）
├── HARDWARE/                       # STM32 底层外设驱动层
│   ├── MOTOR/
│   │   ├── motor.h                 # 全车统一电机与编码器接口约定
│   │   └── motor_stm32.c / .h      # D157B(AT8236) 慢衰减 PWM + TIM 四倍频正交编码器驱动
│   └── SENSOR/
│       └── r08_avoidance.c / .h    # 左/前/右三路 HC-SR04 非阻塞测距 + J4 八路灰度读取
├── System/                         # 系统基础设施层
│   ├── sys_tick.c / .h             # 1 ms 系统滴答时基（SysTick_Millis）
│   └── debug_uart.c / .h           # CH340 串口（USART1 115200）非阻塞环形缓冲日志与急停接收
├── Start/                          # 芯片启动、中断向量表、链接脚本与寄存器定义
│   ├── stm32f1xx.h                 # 独立构建用 STM32F103xB CMSIS 寄存器映射
│   ├── startup.c                   # Reset_Handler 与向量表
│   ├── stm32f103c8.ld              # 64 KB Flash / 20 KB SRAM 链接脚本
│   └── macho_to_hex.py             # macOS ARMv7-M 镜像校验与 Intel HEX 生成工具
├── Tests/                          # PC 端自动化回归测试
│   ├── test_line_follow.c          # 八路灰度 256 掩码与对称限幅测试
│   └── test_avoidance.c            # 避障、终点停车与闭环故障保护 6 场景测试
├── Makefile                        # macOS / Linux 一键构建与测试
├── build_gnu.py                    # Windows / Linux 使用 arm-none-eabi-gcc 一键构建
└── car_firmware.hex                # 已编译校验的 R08 整车固件（默认安全锁定，填标定值后解锁）
```

## 编译与测试

- **macOS（内置 Xcode Clang 工具链）**：
  ```bash
  make          # 编译生成 car_firmware.hex
  make test     # 在本机编译并运行全部循迹 + 避障单元测试
  ```
- **Windows / Linux（已安装 `arm-none-eabi-gcc`）**：
  ```bash
  python build_gnu.py
  ```

## 上车前只需改 `User/car_config.h`

1. **安全默认状态**：`CAR_LEFT_COUNTS_PER_TURN` 与 `CAR_RIGHT_COUNTS_PER_TURN` 默认设为 `0`，此时烧录 `car_firmware.hex` 后电机保持**锁定刹车（`DISARMED`）**，CH340 串口（`115200 8N1`）每 500 ms 输出当前状态、八路灰度位图、三路超声波距离与手转编码器读数，方便先做静态核对。
2. **标定解锁运行**：架空核对完左右轮正转极性（`CAR_LEFT_DRIVE_SIGN` / `CAR_RIGHT_DRIVE_SIGN`）与向前递增极性（`CAR_LEFT_ENCODER_SIGN` / `CAR_RIGHT_ENCODER_SIGN`），并实测填入每圈计数（如 `1040u`）后重新编译烧录，上电即可自动解锁进入全自动循迹避障；调试时串口随时发送 `'0'` 可立即切断电机使能。

更完整的架构图、引脚资源表与裸板台架排障说明见：[../算法/程序架构说明.md](../算法/程序架构说明.md)。
