# RDK X5 视觉辅助模块

当前 MAP3.1 的协议、模式和控制规则以 [地图、录像与救援使用说明](ATLAS.md) 为准。下文保留旧版环境、协议与实验记录，不能作为新版上车参数。

## 历史版本资料

本模块运行在 `RDK X5`（Ubuntu 22.04 / Python 3.10）上，配合 `DCXGW10` USB 相机（`DECXIN`，`/dev/video0`）提供远距前瞻与高层引导，**不直接控制电机**，而是通过串口向底层 `R08`（`STM32F103C8T6`）发送 8 字节引导帧，由 `STM32` 单点仲裁执行；视觉已接管时，超过 `250 ms` 未收到更新即制动等待。

完整架构说明、引脚核对与分阶段联调计划见：[视觉链路设计与实现计划](视觉链路设计与实现计划.md)。

## 已验证运行环境（RDK X5）

- 设备节点：`/dev/video0`（`DECXIN` / `DCXGW10`）
- 推荐采集格式：`MJPG 640×480`，实测采集帧率 `~61.8–63.6 fps`
- 串口设备：`/dev/ttyS1`（40-pin 外排 Pin 6 `GND`、Pin 8 `TX`、Pin 10 `RX`，`3.3 V` TTL，已确认 `dialout` 权限）
- 依赖库：`OpenCV 4.11.0`、`NumPy 1.26.4`、`pyserial 3.5`

## 文件说明

| 文件 | 用途 |
| --- | --- |
| `视觉链路设计与实现计划.md` | 视觉副驾定位、硬件零冲突接线、协议定义、v3 算法说明与分阶段上车联调计划 |
| `vision_pipeline.py` | 视觉主处理管线 v3（`320×240` 高速处理、连通域丝带拼接、双侧独立白布校验、暖棕地标屏蔽、金色 3D 障碍物检测、边缘梯度霍夫起/终点横线检测） |
| `uart_proto.py` | `RDK X5 → R08` 的 8 字节定长串口帧封包/解包与串口发送封装 |
| `../src/vision_uart.c` 和 `../src/vision_recovery.c` | STM32 串口接收与视觉保底，编译于下位机 |
| `mjpeg_server.py` | 轻量级 HTTP MJPEG 标注画面实时预览服务 |
| `camera_check.py` | 校验相机打开、分辨率、实测帧率，支持拍单帧快照或录制测试视频 |

## 常用命令（在 RDK X5 上运行）

1. 检查相机并测帧率：

```bash
python3 camera_check.py --frames 60 --save snapshot.jpg
```

2. 离线回放实车视频并输出带标注调试视频：

```bash
python3 vision_pipeline.py --video car_complete.mp4 --save-video car_complete_annotated_v3.mp4
```

3. 实时摄像头调试（不发串口，同时在局域网 `8080` 端口预览标注画面）：

```bash
python3 vision_pipeline.py --serial none --preview-port 8080
```

4. 接入 `R08 J8` 串口实车联调：

```bash
python3 vision_pipeline.py --serial /dev/ttyS1 --baud 115200
```

## RDK X5 → R08 串口协议（8 字节定长帧）

波特率 `115200 8N1`，`3.3 V` TTL 电平共地（`RDK Pin 6/8/10` ↔ `R08 J8 Pin 1/3/2`，不接 `5 V`）。

| 字节 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| `0..1` | 帧头 | `uint8[2]` | 固定 `0xAA 0x55` |
| `2` | `speed_hint` | `uint8` | 建议最大速度百分比（`0..100`）：直道 `45`、弯道 `32`、障碍 `28`、终点线 `20` |
| `3` | `obs_side` | `uint8` | `0`=无障碍，`1`=黑线左侧，`2`=黑线右侧，`3`=居中/正前 |
| `4` | `line_offset` | `int8` | 中景黑线相对画面中心偏差（`-100..+100`，正值偏右，`127`=无效） |
| `5` | `flags` | `uint8` | `bit0`=检测到终点横线，`bit1`=前方弯道，`bit2`=黑线有效，bit3 至 bit6 分别为记忆、地图、局部扫描、整周扫描，bit2 至 bit6 互斥 |
| `6` | `seq` | `uint8` | 滚动帧序号（`0..255`） |
| `7` | `checksum` | `uint8` | 字节 `2..6` 按位异或（XOR）校验 |

`R08` 端对实时线设置 `250 ms` 接收超时，额外来源为 130 ms（`VISION_UART_DEFAULT_TIMEOUT_MS`）：视觉已接管时超时清空转向并制动。未启用视觉时仍可按原灰度探测流程工作。
