# R08 灰度和超声波台架测试

本测试适用于亚博 YB-MSA01 **STM32F103C8T6** 核心板、GanV005 蓝色探头板配 **MSPM0L1306 红色辅助板**、以及一至三只 HC-SR04。使用 R08 引脚和回波中断，每 250 ms 输出原始灰度电平和左、前、右测距，每 5 秒汇总各通道的变化和超时。单独烧录 [sensor_test.hex](sensor_test.hex) 即可测试。

## 无 PCB 接线

断电布线。连接 **核心板 GND、传感器 GND、5 V 电源负极和 ST-LINK GND**。核心板用 USB-C 供电，传感器用独立稳压 5 V，两边的 5 V 正极保持独立。灰度冷启动对照按下面的缓冲接线做。按模块丝印找针脚。

### GanV005 八路灰度

蓝板和红色辅助板按配套接口对插。红板的 **+5V 接传感器 5 V，GND 接公共地**。从红板数字输出端按下表接线，`KEY`、`Err`、`CLK`、`DAT` 留空。厂家给出的蓝板典型检测高度为 20 mm，可以从这个高度开始。 [感为资料](https://www.ganv.com.cn/No_MCU_grayscale_8ways.html)

| 红板数字输出 | CH1 | CH2 | CH3 | CH4 | CH5 | CH6 | CH7 | CH8 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| STM32 核心板 | PB10 | PB11 | PB8 | PB9 | PB5 | PA5 | PA12 | PA15 |

核对红板在黑白底上的输出电平时，先保持其信号端与核心板断开。核心板 PB10、PB11 各有 4.7 kΩ 上拉，裸板 **CH1、CH2 至少接 3.3 V 供电的单向缓冲器**，推荐八路都按 R08 的 U1 接法。使用 SN74LVC245A 时红板接 A 端、STM32 接 B 端，DIR 接 3.3 V、/OE 接地。恢复直接对照时先双侧断电，并在 CH1 断开与接入两种接法分别记录启动波形。量到约 5 V 的输出经过转换再接 STM32。 [核心板引脚图](../../车架/6bd1e109c17e61f7364c131489eb21c7.png) · [SN74LVC245A 数据手册](https://www.ti.com/lit/ds/symlink/sn74lvc245a.pdf)

### HC-SR04 超声波

只有一只时先用**正前**那一列。每只的 `VCC` 接传感器 5 V，`GND` 接公共地。`Trig` 直接接 STM32，`Echo` 按 5 V 脉冲处理，经分压后进 STM32。 [HC-SR04 时序与供电资料](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf)

烧录或测试这个 HEX 前移除 D157B 的四根 IN 信号线并断开驱动电源。裸板轮趣接法把 PB0/PB1 用作 B 路电机输入，本固件在这两脚测右路超声波。

| 模块位置 | Trig 直连 | Echo 分压后 |
| --- | --- | --- |
| 正前 F | PB14 | PB15 |
| 左 L | PB12 | PB13 |
| 右 R | PB0 | PB1 |

每只 Echo 各用一组电阻。用面包板把 **Echo → 1 kΩ → 分压节点 → 1.5 kΩ → GND** 串起来，STM32 输入接在 **分压节点**。5 V 输入会变成约 3.0 V。手头只有 1 kΩ 和 2 kΩ 时，可以用 2 kΩ 作上臂，1 kΩ 加 2 kΩ 串联作下臂。如果所购模块的 Echo 在 5 V 供电时经示波器确认只输出 3.3 V 高电平，该路可直连。如果没有示波器且分压后始终无回波，可用输入耐 5 V、输出为 3.3 V 的缓冲器检查，例如 SN74LVC245A。 [STM32F103C8 数据手册](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf) · [SN74LVC245A 数据手册](https://www.ti.com/lit/ds/symlink/sn74lvc245a.pdf)

### ST-LINK V2 下载线

| ST-LINK V2 | 核心板 SWD 口 |
| --- | --- |
| SWDIO | SWDIO / PA13 |
| SWCLK | SWCLK / PA14 |
| GND | GND |

云舵下载器的 3.3 V / 5 V 供电脚留空，核心板继续用 USB-C 供电。核心板物理排针位置可对照[核心板引脚图](../../车架/修改之前的PCB方案/V12车架_R03载板_亚博核心板引脚图.png)和[R08 引脚图](../../车架/最终方案/R08_ZCMBL_引脚图.pdf)。程序释放了 JTAG 的 PA15 给灰度 CH8，同时保留 SWD。

## 烧录和判定

1. 确保核心板 `BOOT0` 为 0。打开 STM32CubeProgrammer，选 **ST-LINK** 和 **SWD** 后点击 **Connect**。苹果芯片 Mac 可用官方 **STM32CubePrg-McA**。 [ST 下载页](https://www.st.com/en/development-tools/stm32cubeprog.html)
2. 在 **Erasing & Programming** 选择 `sensor_test.hex`，勾选 **Verify programming**，然后点 **Start Programming**。HEX 已带地址，从 `0x08000000` 写入。烧录会替换该区域内的原程序，之后可重新烧录整车固件。完成后断开调试会话，再按核心板复位键。 [ST 烧录手册](https://www.st.com/resource/en/user_manual/dm00403500-stm32cubeprogrammer-software-description-stmicroelectronics.pdf)
3. 串口助手打开核心板 CH340 串口，选 **115200、8N1、无流控**。Mac 可以先用 `ls /dev/cu.*` 找到插入 USB-C 数据线后出现的端口，再用 `screen /dev/cu.wchusbserialXXXX 115200` 查看，把端口替换成实机名称。按复位会看到启动提示，随后循环输出。 [亚博核心板资料](https://github.com/YahboomTechnology/STM32F103C8T6-Core-board)

台架记录已验证通过 CH340 串口烧录。SWD 下载器无法枚举时，可按住核心板 BOOT 键，重新插入 Type-C，在 CubeProgrammer 的 UART 模式选系统当前分配的 COM 口。写入并校验后松开 BOOT，断开 CubeProgrammer，再复位进入应用。BOOT 握手和应用日志的串口速率分别配置。 [实测记录](../台架实测与循迹联调记录.md)

```text
R08 sensor test v2 | STM32F103C8 | 115200 8N1
GRAY CH1..CH8=11101111 | L=NO_ECHO F=298mm R=NO_ECHO | t=5000ms
STATS 5s | GRAY_FLIP CH1..CH8=11111111 | L ok/far/fault=0/0/27 | F ok/far/fault=55/0/0 293-302mm | R ok/far/fault=0/0/27
```

| 传感器 | 验收方法 |
| --- | --- |
| 八路灰度 | 按红板固件流程在同一高度校准黑白底。先放整片白纸，再放整片黑纸，八位应随之改变。随后用黑纸边缘从 CH1 扫到 CH8，确认八个位置都能独立变化。厂家公开版为白高黑低，因此默认全白接近 `11111111`，只有 CH4 见黑时为 `11101111`。以实测记录极性。 |
| 一只超声波 | 正对平整硬板，用尺子量探头前沿到挡板的距离。先放在约 20 cm，再移到约 40 cm，确认 F 从约 200 mm 增至约 400 mm。只接正前时 L、R 显示 `NO_ECHO` 属于预期。 |
| 三只超声波 | 断电补齐 L、R，再分别挡住左、前、右，核对 L、F、R 三个读数与实际探头对应。固定距离读数稳定，移动挡板时相应读数随之变化，即可通过台架检查。 |

`WAIT` 表示首次测量尚未返回，`NO_ECHO` 表示无回波、回波超时或 Echo 线卡高，`>4000mm` 表示收到了超出模块标称 4 m 范围的脉冲。判断模块是否通过时用 20–40 cm 的挡板。若灰度始终全 0 或全 1，先核对红板电源、校准状态、探头高度和公共地。

## 复测异常

- **灰度冷启动。** 在同一 5 秒统计窗口内，各保持全白、全黑至少 250 ms，保存两帧原始读数和 `GRAY_FLIP`。该位为 1 表示窗口内观察到过高、低两种电平，结合稳定的原始读数判断。在完整接线和仅断开 CH1 信号线的两组配置下分别冷启动，切换接线前关闭两侧电源。只在接 CH1 时故障，检查 CH1 线序、对地短路及上电时红板 3.3 V、CH1 两端的波形。断开的通道读数不用于判定。厂家公开的 V1.3 设计中 CH1 经 R21 接 MSPM0 的 PA18，与芯片默认的可选 BSL 启动脚复用。公开工程关闭了 GPIO 触发 BSL，台架实物的配置和启动状态仍需实测。 [感为 V1.3 硬件和源码](https://www.ganv.com.cn/No_MCU_grayscale_8ways.html)
- **灰度 CH8。** 若全黑时仍固定为高，测红板 CH8 引脚与 STM32 PA15 两端。断电交换 CH7/CH8 的两根输出信号线后再复测。异常随红板 CH8 到新位置时，检查 CH8 的校准、探头光路及板间接触。异常留在 PA15 时，查线材和 JTAG 复用配置。
- **超声波跳值和超时。** 用同一块硬板、固定的 20 cm 和 40 cm 两个尺量距离，三只探头逐个换接到 F，同一探头再在 L/F/R 针位作对照。记录 5 秒内 `ok/far/fault` 和有效回波的最小、最大读数。全接后保持挡板静止再测一次。随探头转移的异常优先查探头、供电和接头，随针位转移的异常优先查 Trig 和 Echo 路径。只有三只一起工作时异常，保持其他条件一致，检查声学串扰、反射和电源跌落。用示波器确认 Trig 和分压前后的 Echo，再判断 `NO_ECHO` 是缺少上升沿、未按时回落还是线路卡高。

Mac 上安装 Xcode Command Line Tools 和 Python 3 后，在本目录运行 `make` 可重新生成 HEX。也可将 Arm GNU Toolchain 加入 PATH，运行 `python build_gnu.py`。测试程序复用 `line_follow_pack_r03()`、R08 测距采样和回波中断。电机和编码器无需参与构建。
