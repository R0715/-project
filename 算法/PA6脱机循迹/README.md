# PA6 八路灰度脱机循迹

固件适用 STM32F103C8T6、D157B 电机驱动板和八路数字灰度传感器。A 接左轮，B 接右轮，固件沿用单轮实验确认的前进方向。灰度传感器白底为高电平，黑线为低电平。

## 选择固件

从车尾向车头看灰度板的 CH1 探头在哪侧。两份固件仅有探头方向配置不同。

| CH1 位置 | 固件 |
| --- | --- |
| 车身左侧 | [line_follow_auto_pa6_ch1_left.hex](line_follow_auto_pa6_ch1_left.hex) |
| 车身右侧 | [line_follow_auto_pa6_ch1_right.hex](line_follow_auto_pa6_ch1_right.hex) |

## 烧录与运行

1. 关闭电机动力，关闭占用下载口的串口助手。用 USB 接电脑，按住 BOOT，点按 RESET，松开 BOOT，进入下载模式。
2. 在 STM32CubeProgrammer 里选择 UART，连接对应的 COM 口，选择上表中的 HEX，下载并校验。
3. 拔下电脑 USB。车头对准黑线，将 STM32 的 USB 口接稳定的 5 V 供电（例如车上的移动电源），D157B 接原来的动力电源，STM32 与 D157B 共地。使用电机动力和主控电源都已打开后，再按 RESET 开始一轮实验。

上电或复位后，固件等待约 5 秒让灰度传感器稳定，再等黑线在灰度板中心附近连续约 0.3 秒，然后自动起步。基础 PWM 为 28%，上限 34%。不需要串口或电脑控制。

行驶时每 10 毫秒采样一次。全白表示脱离黑线，立即输出电机刹车；检测到超过三路同时为黑或黑色区域不连续，也会刹车。停车后把小车重新摆到黑线上，按 RESET 才会重新起步。若赛道含十字线，车辆经过时可能触发停车。

## STM32 引脚

| 信号 | STM32 |
| --- | --- |
| AIN1 / AIN2 | PA6 / PA7 |
| BIN1 / BIN2 | PB0 / PB1 |
| E1A / E1B | PA0 / PA1 |
| E2A / E2B | PB7 / PB6 |
| 灰度 CH1–CH8 | PB10、PB11、PB8、PB9、PB5、PA5、PA12、PA15 |

编码器接入 STM32 的信号需要符合 3.3 V 电平。重编译时运行 `python build.py --toolchain <ARM GNU 工具目录>`。
