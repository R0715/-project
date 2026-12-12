# R08-FT 小车程序

## 视觉保底版

STM32 使用已模块化的 R08-FT 工程（a20992d），RDK X5 使用本次视觉分支（8538846）的 Python 视觉管线。下载的 main（1c9da5b）采用旧 PA6 引脚，未用它覆盖 R08-FT。视觉分支中独立的 C 协议示例由工程内的 USART2 中断驱动替代。四张流程图位于 [流程图](流程图/)，每张均提供高清 PNG 和矢量 SVG。

### 运行

1. STM32 端在本目录执行 `python3 build_r08.py`，要求 Arm GNU 工具链。也可附加 `--toolchain /path/to/bin`。使用生成的 build 目录下的 HEX。普通 build.py 的默认参数没有启用避障和丢线探测，建议直接用此封装。压缩包只交付源码、测试、流程图和文档。
2. 将 rdk 整个目录复制到 RDK X5，进入目录。如缺依赖，执行 `python3 -m pip install -r requirements.txt`。运行 `python3 camera_check.py --frames 60 --save snapshot.jpg` 核对画面和左右方向。先运行 `python3 vision_pipeline.py --serial none --preview-port 8080` 对照黑线左右偏移，再用 `python3 vision_pipeline.py --serial /dev/ttyS1 --baud 115200` 开启发送。不要对连接小车的串口回放离线视频。
3. 按 [RDK 文档](rdk/README.md) 接线。3.3 V TTL 共地，RDK TX 接 STM32 USART2 RX（PA3），不用接 5 V。日志走 STM32 的 USART1，不能从 RDK 接收口直接看到 USART1 的日志。
4. 初次上车可先架空驱动轮，核对直线、左右偏移、拔掉视觉数据线和超声波接管的表现。现有编码器标定和镜头方向需与实车一致。

### 谁控制电机

- 正常行驶使用八路灰度。超声波避障和故障制动优先。视觉不参与避障选边，不改变绕障和回线状态机。弯向强制选边和垂直回线的试验方案未启用。
- 八路全白持续 40 ms 后开始 3 秒低速寻线。视觉未接管时沿用原先的低速探测。仅在探测期间，收到丢线后两个有效、序号向前变化的图像结果，才切到 VISION_GUIDE。以 250 ms 为最长接收帧龄，偏移范围为 −100 至 100。灰度控制每 5 ms 读取一次快照，不重复计帧。
- 视觉引导按相机中景黑线偏移控制内轮，偏移绝对值不超过 5 时直行，最大轮速差为 10 个 PWM 百分点，外轮上限取 18% 与速度建议的较小值。左右轮均不倒转。速度上限与差速初值待实车标定。
- 接管后丢帧超时、视觉黑线无效或灰度出现歧义会进入 VISION_HOLD，清空转向并制动。视觉终点标志或零速建议也会暂停探测。寻线时限内可由新的有效数据恢复引导。灰度连续两次给出可用读数则交还控制。3 秒探测超时后停车等线 3 秒，仅灰度可恢复，仍未找回则停止。全黑和地图文字等歧义没有直接交给相机强行通过。
- 日志中 PROBE 为低速探测，VISION_GUIDE 为视觉纠偏，VISION_HOLD 为制动保持，WAIT_LINE 为停车等线。VIS=OK 仅指近期有串口帧，具体接管看 VISION_GUIDE。

### 测试范围

运行 `sh tests/run.sh --arm` 测试控制逻辑并用 Clang 编译 Cortex-M3 目标文件。已安装 OpenCV、NumPy 时再运行 `python3 tests/test_camera_link.py`，用合成图像检验识别、Python 封包、模拟 USART2 接收和左右轮请求。已验证的是模拟数据和目标文件编译，尚未在 RDK 摄像头与 STM32 实车上运行，也未链接新 HEX。历史文档与本版冲突时按本页执行。

本地“原版固件”中的历史 HEX 不含本次逻辑，未放入分发包。历史联调记录中提及的独立引脚校对固件未随本工程分发。

## 从入口读代码

main.c 调用 App_Init() 一次，随后循环调用 App_Poll()。每轮依次轮询超声波、处理记录读取命令、执行控制、记录状态变化、上报遥测、发送串口缓冲数据。控制周期由 Control_Step() 判断，主循环无需延时。

| src 下的文件 | 职责 |
| --- | --- |
| app.c | 初始化顺序、左右轮方向及编码器映射、任务调度 |
| car_config.h | 编译参数检查、引脚方案与启动提示 |
| gray.c / line_follow.c | GPIO 读取、八路灰度打包、偏差与左右轮输出计算 |
| control.c | 启动、转弯、丢线恢复、避障接管、编码器检查和超时停车 |
| obstacle_avoidance.c / pa6_sonar.c | 避障状态机、三路超声波采集 |
| motor_stm32.c | 电机使能、方向、限幅、制动和编码器计数 |
| pwm.c | 定时器配置、10 kHz 周期和占空比换算 |
| vision_uart.c | USART2 收帧、校验、视觉数据快照和超时判断。向保底控制和遥测提供快照 |
| vision_recovery.c | 校验新帧、低速视觉差速及超时制动 |
| debug_uart.c / telemetry.c | 调试串口收发、状态格式化和上报节奏 |
| blackbox.c | Flash 事件记录和回读 |

## 验证和编译

在工程根目录运行 sh tests/run.sh 执行主机测试，增加 --arm 用 Clang 编译两种 Cortex-M3 配置的目标文件。主机测试模拟外设，不覆盖实际 Flash 擦写和电机响应。

使用 Arm GNU 工具链生成 CH1 左侧、200 Hz、带避障的正式固件，参数沿用原工程联调记录。

```sh
python3 build.py --pinout r08-ft --ch1 left --with-avoidance --sample-ms 5 --loss-confirm-ms 40 --loss-probe-ms 3000 --loss-wait-ms 3000 --encoder-left-counts 869 --encoder-right-counts 876 --encoder-left-sign=1 --encoder-right-sign=-1
```
