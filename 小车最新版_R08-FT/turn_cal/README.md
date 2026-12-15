# R08-FT 编码器标定

独立的 STM32F103 标定程序。不要把本目录源文件加入比赛构建。遮挡确认只用于四种转向固件，直线版不需要遮挡。比赛固件全黑 5 秒会发车。

## 手推直线标定（STRAIGHT）

单独使用 modes/STRAIGHT.c，运行 python3 build.py --mode STRAIGHT 可构建 CAL2_STRAIGHT.hex。只配套上级 src 内的 main、startup、sys_tick、debug_uart、vision_uart，PA6_AVOIDANCE=0。不要加入其他模式、app.c、cal.c 或电机驱动。直线版初始化后把 PA0、PA1、PA8、PA11 设为低电平普通输出，仅对 TIM3 和 TIM4 进行编码器计数，不启动电机 PWM，不接收运动指令。仅适用于现有 R08-FT 接线。程序不能保证上电到初始化完成前的引脚电平。

1. 编码器和电机共用供电。先架空驱动轮，确认两轮不主动转动，串口持续显示 CAL2 STRAIGHT DRIVE=OFF。若显示其他模式、无日志、轮子主动转动或阻力异常，立即停止，检查固件和接线。无需遮挡灰度条。
2. 115200 8N1，每 100 ms 输出 AVOID=OFF CAL2 STRAIGHT DRIVE=OFF MS=... ENC=左,右。可查看 RDK 看板串口日志，已启用日志落盘时也可在板端运行 tail -f ~/vision_assist/live.log | grep --line-buffered 'CAL2 STRAIGHT'。WAIT CENTERED LINE 是兼容旧看板的待机前缀，不代表已对准黑线。
3. 分别向前轻转左右轮，确认对应计数增加。把车放上平整赛道，以驱动轮轴心在地面的投影为基准，静止读起点值。沿直线缓慢手推 1000 mm，静止后再读终点值，不打滑、不回拖。左右各用终点减起点。若中途出现 BOOT 或 MS 重新计时，则重测该趟。
4. 重复三趟，同一趟不要复位。记录每次实测距离、左右计数差。将 fit.py 的 ROLLS 替换为新三组数据后再做转向拟合。只测直线时可用上级 rdk/calibrate_odometry.py 读取三行数据组成的 JSON 数组，每行格式为 ["straight",距离毫米,左增量,右增量]。不会自动写入车端。

## 以下仅用于四种主动转向模式

四个固定模式入口在 modes/ 下。每个工程只链接其中一个文件，另加本目录 app.c、cal.c 和 build.py 中列出的上级驱动。不要把四个模式一起加入同一工程。模式在编译时固定，灰度条仅用于发车确认。请在复位后核对串口打印的模式名。

| 文件 | 动作 | 左、右 PWM 千分比 | 目标左右轮计数差绝对值 |
|---|---|---|---|
| modes/PIVOT_L.c | 原地左转 | −210，210 | 2900 |
| modes/PIVOT_R.c | 原地右转 | 210，−210 | 2900 |
| modes/ARC_L.c | 行驶左弯 | 200，300 | 2000 |
| modes/ARC_R.c | 行驶右弯 | 300，200 | 2000 |

在 turn_cal 目录执行 sh check.sh 可模拟四种模式并检查 Cortex-M3 目标文件，不链接 HEX。需要自行构建时，安装 Arm GNU Toolchain 后运行 python3 build.py --mode ARC_L，替换末尾模式名即可，输出到 build/CAL2_ARC_L.hex。脚本不操作实车。

## 圆弧半径

按轮距 130 mm，假设内外轮实际速度比为 2∶3，车轴中点半径约 325 mm，内外轮轨迹半径约 260 和 390 mm。PWM 只给出驱动指令，实际半径随负载、地垫和摩擦而变。场地需留车身和滑移余量。

俯拍量车轴中点起止直线距离 d，量车头实际转角 θ。近似圆弧时 R = d / (2 sin(θ/2))。计算器角度制用实际度数。若圆弧不稳定，取多个点拟合圆并检查残差。转向标定脚本只需实测角度和编码器增量，不必输入半径。

## 单次试验

1. 在比赛垫同材质的空白平面上操作，车轮带实际负载。灰度条经过的区域须全白。清空完整运动路径，注意车尾和超声盲区，安排人员能随时断动力。用固定俯拍相机记录车头朝向，在车身贴两点标记。不得把手伸到车轮下。
2. 确认串口 115200 8N1 显示 CAL2。RDK 如已记录串口，可用 tail -f ~/vision_assist/live.log | grep --line-buffered CAL2。等待 MASK=0、CLEAR=1 连续 1.2 秒进入 CONFIRM。
3. 确认模式正确、测试区无人和障碍物。模式不符请切断动力，核对所选文件。
4. 在 CONFIRM 状态遮住全部 8 路至少 0.6 秒，看到 RELEASE 后撤卡、退开。全白且三路超声净空至少 350 mm 持续 0.8 秒后开始 COUNTDOWN，5 秒后启动。CONFIRM、RELEASE 各有 12 秒超时。倒计时或运行中遇黑、测距失效或近障会取消。
5. 可用板载 USART1 发送 ASCII 字符 0 停止。程序也识别 USART2 的 VISION_ESTOP 帧，但未验证现有网页能否在 CAL2 模式发送，不能依赖网页急停。单次运行最多 6 秒，单轮限制 8000 计数。原地转目标轮差 2900，圆弧 2000，约 180° 和 125°，不做角度闭环。
6. 停车后等待 0.5 秒，以 LOCKED 的 ENC 为起止增量。每次只抄一行，重复输出为同一条。同一模式下一趟需复位后再次确认，换模式需更换固件。只用 WHY=TARGET、MASK=0、CLEAR=1 且没有滑动、碰撞或人为干预的记录。现场实测车头方向的变化角，取正数，不用编码器推算的角度。每种模式建议 3 趟，至少 2 趟。
7. ASYMMETRY 表示原地旋转左右计数绝对值差超过 350，检查轮胎打滑、机械阻力及左右驱动差异。STALL 表示 400 ms 窗口内至少一轮前进方向计数不足 40。DIRECTION、RATE 分别检查方向和计数跳变。RANGE、MASK、LIMIT、DEADLINE、ESTOP、ARM、CANCEL 均丢弃。发生故障先排查再复位。

## 拟合

复制 samples.csv，保留表头。第一列实测角度绝对值，第二列整行日志。用文本编辑器时日志必须加英文双引号，因为 ENC 中含逗号。以下仅为格式示例，不参与实测。

```csv
degrees,log
180.5,"CAL2 PIVOT_L LOCKED WHY=TARGET MASK=0 CLEAR=1 ENC=-1450,1450"
```

运行 python3 -B fit.py samples.csv。复用 2026-12-15 三次 1000 mm 直线记录，若轮胎或传动变更须复测并替换 fit.py 中 ROLLS。脚本按模式添加角度正负，调用原 rdk/calibrate_odometry.py，输出 mm_per_count、track_drive_mm、track_pivot_mm 三项候选值。不同方向测量须一致。不要用输出覆盖整个 ground-arc2.json，仍须保留相机标定等字段。先用无障碍圈和带障碍圈对照，再决定是否应用。结果不会自动写入 RDK 或 STM32。
