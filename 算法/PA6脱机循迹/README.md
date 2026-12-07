# PA6 八路灰度脱机循迹

固件适用 STM32F103C8T6、D157B 电机驱动板和八路数字灰度传感器。A 接左轮，B 接右轮，固件沿用单轮实验确认的前进方向。灰度传感器白底为高电平，黑线为低电平。

## 200 Hz 左侧实车测试版

2026-12-06，队员试车后确认这版表现良好。从车尾向车头看，灰度板 CH1 位于车身左侧。发布的 HEX 已核对与上板并回读校验的文件字节一致。[试探 3 秒、刹车等线 3 秒固件](build/line_follow_auto_pa6_ch1_left_corner_200hz_loss15ms_probe3000ms_wait3000ms.hex)

SHA-256 为 `48454726a119d44af24cdfcb2a5d916ef25fdfebe45622bd61f19e32a1cca230`。

## 原始对照固件

从车尾向车头看灰度板的 CH1 探头在哪侧。两份固件仅有探头方向配置不同。

| CH1 位置 | 固件 |
| --- | --- |
| 车身左侧 | [line_follow_auto_pa6_ch1_left.hex](line_follow_auto_pa6_ch1_left.hex) |
| 车身右侧 | [line_follow_auto_pa6_ch1_right.hex](line_follow_auto_pa6_ch1_right.hex) |

## 实车测试版的循迹逻辑

测试版基于仓库提交 `5db267b` 的 PA6 接线及轮向。STM32 每 5 ms 读取一次八路灰度并更新控制。

- 偏差超过 12 mm 后逐步降低基础 PWM，最外侧降到 20%，以便内轮慢下来。
- 黑线覆盖从最外起连续相邻的 3～5 路，或连续 5 帧压在最外 1～2 路时，进入急弯模式。内轮刹车，外轮以 28% PWM 前进。
- 中央探头连续 5 帧确认黑线居中后恢复普通循迹。若黑线已越过中心到另一侧，立即恢复普通纠偏。急弯模式持续 1.5 秒触发超时停车。
- 全白持续 15 ms 后，按两轮原有 PWM 比例减速，较快轮最多 18%，沿当时方向试探最多 3 秒。随后刹车原地继续读灰度，最多等 3 秒。
- 在试探或等线期间，连续两帧读到有效黑线就恢复循迹，单路读到黑线也有效。等待到时锁定 `STOP LINE_LOST`，通过 RESET 开始下一轮。

转弯方向保持及中央捕线确认参考了 [MSPM0 八路循迹示例](https://github.com/5ee511/MSPM0G3507-Car/blob/main/empty.c)。

串口使用 115200、8N1，状态包含 `TRACK`、`TURN_LEFT`、`TURN_RIGHT`、`PROBE` 和 `WAIT_LINE`。停车时输出停止原因和 `STOP GRAY CH1-8`，其中 1 表示读到黑线。试探用于验证灰度恢复，赛道试跑按比赛循迹规则执行。

## 复现构建

在本目录运行以下命令，将工具目录换成含 `arm-none-eabi-gcc` 的目录。

```text
python build.py --toolchain "<ARM GNU 工具目录>" --sample-ms 5 --loss-confirm-ms 15 --loss-probe-ms 3000 --loss-wait-ms 3000
```

脚本在 `build/` 下生成 CH1 左、右两版。上方发布的 HEX 对应左版。省略采样和丢线参数可构建每 10 ms 采样的急弯对照版。

## 烧录与运行

1. 关闭电机动力，关闭占用下载口的串口助手。用 USB 接电脑，按住 BOOT，点按 RESET，松开 BOOT，进入下载模式。
2. 在 STM32CubeProgrammer 里选择 UART，连接对应的 COM 口，选择和 CH1 位置对应的 HEX，下载并校验。
3. 拔下电脑 USB。车头对准黑线，将 STM32 的 USB 口接稳定的 5 V 供电（例如车上的移动电源），D157B 接原来的动力电源，STM32 与 D157B 共地。使用电机动力和主控电源都已打开后，再按 RESET 开始一轮实验。

上电或复位后，固件等待约 5 秒让灰度传感器稳定，再等黑线在灰度板中心附近连续约 0.3 秒，然后自动起步。基础 PWM 为 28%，上限 34%。不需要串口或电脑控制。

原版行驶时每 10 毫秒采样一次，遇到全白、超过三路同时为黑或黑色区域不连续时刹车。停车后把小车重新摆到黑线上，按 RESET 才会重新起步。若赛道含十字线，车辆经过时可能触发停车。

## STM32 引脚

| 信号 | STM32 |
| --- | --- |
| AIN1 / AIN2 | PA6 / PA7 |
| BIN1 / BIN2 | PB0 / PB1 |
| E1A / E1B | PA0 / PA1 |
| E2A / E2B | PB7 / PB6 |
| 灰度 CH1–CH8 | PB10、PB11、PB8、PB9、PB5、PA5、PA12、PA15 |

编码器接入 STM32 的信号需要符合 3.3 V 电平。

## PA6 循迹＋三超声波避障

以车头方向区分左右。V18 车架的中探头朝正前，左右各向外偏 30°。电机、编码器和灰度线保留上表接法。

| 探头 | VCC（5 V） | Trig | 分压后的 Echo | GND |
| --- | --- | --- | --- | --- |
| 左 | J1 第 1 脚 | J1 第 2 脚（PB12） | 核心板 H5 第 2 脚（PB13） | J1 第 4 脚 |
| 中 | J2 第 1 脚 | J2 第 2 脚（PB14） | 核心板 H5 第 4 脚（PB15） | J2 第 4 脚 |
| 右 | J3 第 1 脚 | J8 第 2 脚，丝印 TX（PA2） | J8 第 3 脚，丝印 RX（PA3） | J3 第 4 脚 |

表中接法对应 R08 的 U2 未焊、三路 Echo 已在外部分压的装车状态。**J1/J2 的第 3 脚、J3 的第 2/3 脚留空。** 右轮继续使用 PB0/PB1，J8 供超声波使用时需拔下 RDK 串口线。J6 的编码器也经过 U2，PA6 版沿用上表的编码器直连接法。针号以板上丝印为准，见[核心板引脚图](../../车架/6bd1e109c17e61f7364c131489eb21c7.png)和 [R08 载板引脚图](../../车架/最终方案/R08_ZCMBL_引脚图.pdf)。

只有确认载板有稳定 5 V 时，才从 J1–J3 第 1 脚取电。载板电源部分未装齐时，三个探头的 VCC 直接接外部稳压 5 V，插座的 1 脚留空。探头、分压电阻和 STM32 共地。

三路按前、左、前、右错峰触发，间隔 45 ms。先限速，连续两次近距读数触发刹车，极近距离立即刹车。停车后重新读三路，选择较空的一侧。切出和转回时根据前方及转向侧净空，可原地转、刹内轮转，或双轮前进走弧线。串口 `RADIUS` 是目标半径，单位 mm。转动途中发现净空变小就缩小半径或刹车，转动后变远的读数不会放宽本次半径。三路读数提供净空，障碍的后缘仍按尺寸上界和车尾余量计算。

用编码器把弧线的前向、横向位移计入绕行路径，达到横移量后再回正，过障直行且前方和外侧开阔时基础 PWM 从 21.5% 提到 26%。接近障碍和回线仍低速。灰度连续五帧确认窄黑线居中后恢复原循迹。回波无效或过期时刹车，持续异常、转向或找线超时会锁定停车。半径、速度和绕行耗时仍需实车验证。

先烧录[当前 CH1 左侧测距检查版](build/line_follow_auto_pa6_ch1_left_corner_200hz_loss15ms_probe3000ms_wait3000ms_avoidance_sonar_check.hex)。电机保持未使能，串口 115200、8N1 会输出 `L/F/R` 和 `ENC`。用硬纸板依次遮挡三个探头，核对距离和左右顺序，再测试空旷场地。`CLEAR` 是收到完整的超量程脉冲，`NO_ECHO` 是回波异常。若开阔处持续 `NO_ECHO`，先确认接线和探头的超量程输出行为。

手转左右轮各若干整圈，读取 `ENC` 的变化，分别填写实测每圈计数的绝对值。朝车身前进方向转动时，计数增加填 `1`，减少填 `-1`。优先用实车带负载测出轮胎有效周长，代码暂用 151 mm。

```text
python build.py --sample-ms 5 --loss-confirm-ms 15 --loss-probe-ms 3000 --loss-wait-ms 3000 --with-avoidance
python build.py --sample-ms 5 --loss-confirm-ms 15 --loss-probe-ms 3000 --loss-wait-ms 3000 --with-avoidance --encoder-left-counts <左轮每圈计数> --encoder-right-counts <右轮每圈计数> --encoder-left-sign=<左轮符号> --encoder-right-sign=<右轮符号>
```

两条命令均生成 CH1 左、右两版。当前实车取文件名含 `ch1_left` 的版本。加入计数和符号后生成 `_avoidance.hex`，架空验证轮向和刹车，再用赛道障碍物低速试左绕、右绕及回线。GitHub 参考见[三探头选择开阔侧](https://github.com/Rashid36016/Obstacle-Avoiding-Robot-3-Ultrasonic-Sensors/blob/main/Obstacle_Avoidance_Robot_1.ino)、[多探头错峰测距](https://github.com/eduherminio/NewPing/blob/master/examples/NewPing15Sensors/NewPing15Sensors.ino)和[循迹回线状态机](https://github.com/NirmalyaLenka/autonomous-line-follower-obstacle-avoidance/blob/main/docs/OBSTACLE_AVOIDANCE.md#4-state-machine)。
