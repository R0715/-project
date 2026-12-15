# 会话上下文同步（SESSION_CONTEXT）

- **最后更新时间**　2026-12-15 23:33（上海时间）
- **当前执行 Agent**　Gemini

### 最新进度 · 5 项转向/里程计实测标定与 5 档调速/外轮提速双端部署烧录完成

**代码与 Git 状态**　已快进合并远端 `origin/astra` 最新提交 `91ffdb5`、`96040d9`（新增 `小车最新版_R08-FT/turn_cal/` 独立标定套件）。本轮在 `astra` 分支更新 `小车最新版_R08-FT/turn_cal/fit.py` 的 `ROLLS` 基准（替换为 2026-12-15 实测前两趟 1000 mm 手推直行计数及其均值作为第三条）及本上下文文件，未暂存 `.DS_Store`、`build/` 与 `__pycache__/`，未改动 `小组仓库` 与 `小组仓库_视觉联调`。

**当前车上已部署版本（双端均已更新并验收）**

- **RDK（`sunrise@10.133.36.170:~/vision_assist/`）**：
  - 原有配置与脚本已备份至 `~/vision_assist/backup-cal2-speed5-20261215/`。
  - `ground-arc2.json` 仅合入新标定里程计参数（保留原有相机标定与 `verified_on_mat: true`）：
    - `mm_per_count`: `[0.14427932, 0.14612406]`（2 趟 1000 mm 手推实测：`#1 +6889,+6839`、`#2 +6973,+6848`；排除异常第 3 趟 `+4915,+4827`）
    - `track_pivot_mm`: `144.658`（4 趟中位数，最大偏差 `2.53%`：`PIVOT_L` `51°/-518,365`、`129°/-1360,898`；`PIVOT_R` `159°/1203,-1629`、`153°/1106,-1537`）
    - `track_drive_mm`: `156.046`（4 趟中位数，离散 `17.28%`：`ARC_L` `73°/1553,2848`、`110°/1976,3825`；`ARC_R` `30°/1501,904`、`88°/4624,2642`）
  - 同步 `speed_profile.py`、`mjpeg_server.py`、`map.js`、`dashboard.html`、`ATLAS.md` 共 5 个文件且 SHA-256 全匹配，验证 `STEP=20`、`PRESETS=['稳定', '进阶', '冲刺', '极速', '狂飙']`，重启 `vision-assist.service` 为 `active`（`MainPID=13602`、`NRestarts=0`、`--mode live`）。
  - 标定原始记录与合并结果已归档至本机 `联调/2026-12-15/转向标定/实测标定汇总_20261215.json` 与 `ground-arc2-cal2.json`。
- **STM32**：
  - 通过 RDK `/dev/ttyUSB0`（`stm32flash 0.5`，`57600 8E1`）烧录新版 5 档调速 + 路径不变外轮提速竞速固件 `小车最新版_R08-FT/build/speed5-outer-turn/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`38436` 字节、`38` 页、`[0x08000000, 0x08009624)`，SHA-256 `b7dc28543e67830f8a1bd4119a360444fc1634675df2a8bb6cce8af5ecc1ffc4`），`100.00%` 校验通过，保留末页黑匣子区 `0x0800FC00`。
  - 实测 RDK `~/vision_assist/live.log` 已收到新版开机遥测：`WAIT ALL_BLACK G=11111111 ST=AMBIG`、`SPEED1 170168457`（`稳定` 档）、`AVOID=FOLLOW FAULT=- ... ENC=0,0`。

**下一步待办**　拔掉下载线、恢复 `JP1` 与电机供电，刷新 `http://10.133.36.170:8080/` 确认 `稳定` 档显示 `STM32 已确认`，随后按 `稳定 → 进阶 → 冲刺 → 极速 → 狂飙` 顺序下地复测首障、弯道与完整圈速。

### 前序进度（2026-12-15 20:26 Gemini） · 调速范围拓宽、新增极速/狂飙两档与路径不变的外轮转弯提速（待编译烧录与同步 RDK）

**代码与 Git 状态**　基于前序本地提交 `fbc9291`（`astra: 狂暴模式分障调优与 WebUI 独立调速面板（已双端部署烧录）`，25 文件，+1173/-170），本次继续在 `astra` 分支完成调速范围拓宽与路径不变的外轮转弯提速（14 个源码/测试文件 + `rdk/ATLAS.md` + 本文件共 16 文件）并一并提交。未改动 `小组仓库` 与 `小组仓库_视觉联调`，未暂存 `.DS_Store`、`build/` 及 `__pycache__/`。当前车上仍运行 `fbc9291` 版本，本轮改动尚未重新编译 `.hex`、未同步 RDK、未烧录 STM32。

**当前车上已部署版本（`fbc9291`）**

- **RDK（`sunrise@172.20.10.2:~/vision_assist/`）**：已热部署狂暴模式分障调优与旧版 3 档 WebUI 调速面板，`vision-assist.service` 为 `active`（`MainPID=12916`、`NRestarts=0`、`--mode live`），保留 `ground-arc2.json`。
- **STM32**：已烧录 `小车最新版_R08-FT/build/speed-rage/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`38028` 字节、`38` 页、`[0x08000000, 0x0800948c)`，SHA-256 `76b4086965768360b803a3fd450b4f29983c91d9102783c7ab95eb194db3e573`），启动回执 `SPEED1 457781394` 已核实。

**本轮已完成改动（工程路径均相对 `小车最新版_R08-FT/`）**

1. **拓宽调速范围并新增 2 档更高预设（5 档总计）**：
   - `src/motor_stm32.h`、`build.py`、`tests/run.sh`、`src/obstacle_avoidance.c`：`MOTOR_PWM_LIMIT` 与 `AVOID_PWM_MAX` 统一从 `380` 提至 `480`（48%）。
   - `src/speed_profile.h`、`rdk/speed_profile.py`、`rdk/mjpeg_server.py`、`rdk/map.js`、`rdk/dashboard.html`、`rdk/ATLAS.md`：`SPEED1` 编码步进 `10 → 20‰`（每项跨度 `140‰`，`low[] = {260,180,280,340,230,290,240,265,215,200}`），`/speed` 返回 `step=20`，前端滑块同步 `step=20`。新增 `极速`、`狂飙` 两档预设，5 档 `SPEED1` 参数字：
     - `稳定`：`[280,200,320,340,250,310,260,285,255,220]` → `170168457`（`0x0a249089`）
     - `进阶`：`[300,200,340,360,250,330,260,285,255,220]` → `170201802`（`0x0a2512ca`）
     - `冲刺`：`[320,220,360,380,250,350,260,285,255,220]` → `170235155`（`0x0a259513`）
     - `极速`：`[360,240,400,440,270,390,280,325,295,240]` → `342535069`（`0x146aab9d`）
     - `狂飙`：`[400,260,420,480,290,430,300,365,315,260]` → `498057191`（`0x1dafbfe7`）
2. **路径不变的外轮转弯提速**：
   - `src/control.c`：`smooth_track_pwm` 按当前基准速度与 `稳定` 档参考弯速比值 `speed_scale` 同步缩放转向项，并在偏移 `> 12 mm` 时给双轮同乘最高 `+15%` 外轮弯道增速系数（保持 `v_in / v_out` 曲率比不变）；末障后弯道底速改为 `max(22, SPD_CURVE)`。急弯分支外轮取 `max(POST_OBS4_CORNER_LEFT_PERCENT, SPD_CORNER)`，内轮维持 `0`（枢轴转弯半径 $R = W/2 = 73.5\text{ mm}$ 不变）。
   - `src/obstacle_avoidance.c`：2–4 号障路径上限 `{345,295} → {415,355}`（Pin 1 保持 `{275,235}`）；`hold_heading` 在 `pwm > 295` 时按比例放大 `eff_limit`（封顶 `145`），触及 `AVOID_PWM_MAX` 时等比例缩减双轮以保持绕障圆弧半径不变。
3. **测试更新与离线验证**：
   - 更新 `tests/test_auto.c`、`tests/test_integrated.c`、`tests/test_rejoin.c`、`tests/test_speed.py`（覆盖新 `SPEED1` 编码、`稳定` 急弯 `320`、`狂飙` 急弯 `420` 与曲率比不变性断言 `ratio_diff < 0.03f`）。
   - `sh tests/run.sh --arm`（全部 9 组 C 单测 + 引脚守卫 + 双 Cortex-M3 `-Wconversion -Werror` 编译）、`speed_profile` 独立 Python 回归、`/opt/homebrew/bin/node --check rdk/map.js` 与 `git diff --check` 全部 PASS。本机默认 `/usr/bin/python3` 缺少 `cv2`/`numpy`，含 OpenCV 的 Python 测试未在本地重跑。

**下一步待办**　因新旧 `SPEED1` 步长（`10 → 20`）编码不同，上车前须成对操作：① 用 CubeIDE GNU ARM 工具链执行 `python3 build_r08.py` 生成新 `.hex`；② 停车确认后同步 RDK 端 `speed_profile.py`、`mjpeg_server.py`、`map.js`、`dashboard.html`、`ATLAS.md`（若板端已有旧 `speed-profile.json`，注意校验回退或重置）；③ 经用户单独确认后烧录新 STM32 固件，再先用 `稳定` 档复测首障与弯道，逐档试跑 `进阶/冲刺/极速/狂飙`。

### 前序进度（2026-12-15 17:10 Codex） · 狂暴模式（待实车验证）

**代码与 Git 状态**　已核对远端基线 `c7d1499`。狂暴模式代码、测试与说明提交为 `d80e705`，本次按用户要求与交接文档一并推送至 `origin/astra`。未同步 RDK，未烧录或实跑。保留原有未跟踪 `小车最新版_R08-FT/build/`。上一轮双端上车记录见下方，未重新连接实车。

**本轮已完成工作与验证结果**

- 用户指定使用 `astra` 控制代码和《赛场标定.zip》。压缩包只有标定资料，取《障碍物底座坐标.csv》四组综合坐标与障碍侧别，未采用其他旧版固件。工程路径以下均相对 `小车最新版_R08-FT/`。
- `rdk/navigation.py` 新增 `rage`，以视觉辅助为基础，匹配 59、188、341、567 四个黑线采样点。仅在正向定位、有效遥测、CHECK 复核、距离和净空符合时建议左、右、左、左绕行。可靠实时判侧与标定冲突时使用实时结果。沿用现有 SIDE 协议，不提高 PWM，不改 STM32。设定依据与参数见 `rdk/ATLAS.md` 及 `README.md`。
- `rdk/mjpeg_server.py`、`rdk/vision_pipeline.py`、`rdk/dashboard.html`、`rdk/map.js`、`rdk/map.css` 接入按钮、命令行、标定点显示与回放，默认仍为 live。沿用行车锁定、录像锁、同源及令牌校验。新增 `tests/test_rage.py`，扩展 `tests/test_navigation.py`。已单独打包并校验《R08-FT_狂暴模式.zip》。
- `python -B tests/test_rage.py` 5 项、`python -B tests/test_navigation.py` 32 项、`python -B -m unittest discover -s tests -p test_map4.py` 20 项、`node --check rdk/map.js` 和 Git Bash 下 `bash tests/run.sh`（cc 映射到 GCC）通过。用临时主机测试将 Python 组帧送入 STM32 集成模拟器，四障均进入 TURN_OUT，SD 依次为 -1、1、-1、-1。Edge 本地模拟 1280、360、320 宽度，三模式互切、图层与只读回放通过。
- CubeIDE GNU ARM 14.3 工具链运行 `python build_r08.py --toolchain <工具链目录> --output-dir build/rage-verify`，HEX SHA-256 为 `895f8a1da450b1a4aee34ab49755733a7af568eae32a663ca9da5f040feaa8c4`，与前轮上车记录相同。

**当前未解决的问题**　Windows 离线全套 Python 回归使用 GCC 和二进制 stdin 适配，原版 74 项中 70 项通过，本版 79 项中 75 项通过。两版相同的 4 个问题为 `test_camera_link` 仍预期第一帧不行动，`test_dashboard` 的 `test_cross_round_trip`、`test_fault_report_only_once`、`test_timeout` 仍预期旧的横压黑线转向及救援超时。未修改这些测试或救车行为。第三张照片只拍到末障，其余点不能据此确认。新模式阈值尚未实跑验证。

**下一步待办与物理核验**　若用户要求部署，先确认停车且录像空闲，备份并同步上述 6 个 RDK 文件，保留板端标定与启动参数。沿用 c7d1499 无需重刷 STM32。确认下载线、JP1、供电与探头位置，先架空且断电机动力、避免全黑 5 秒发车，验证切换、锁定和急停，再核对实地摆位、四障 PRESET 与 TURN_RAW、实际绕行及回线。未获明确指令不要烧录或推送。

### 上一轮记录 · 2026-12-15 16:36 Gemini
- **STM32 烧录与启动核验完成（2026-12-15 16:36 CST）**：
  - 使用 CubeIDE GNU ARM `14.3.rel1` 工具链生成 `build/estop-lift-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`35504` 字节，`35` 页，`[0x08000000, 0x08008AB0)`，保留末尾 1 KiB 黑匣子页；SHA-256 `895f8a1da450b1a4aee34ab49755733a7af568eae32a663ca9da5f040feaa8c4`）。
  - 经 RDK `/dev/ttyUSB0`（`~/stm32-isp/isp.py --receive` + `stm32flash 0.5`，`57600 8E1`）识别 `Device ID: 0x0410`（Bootloader `0x22`），擦写前 `35` 页并逐页回读校验至 `0x08008ab0 (100.00%) Done`，执行 `Starting execution at address 0x08000000... done`（退出码 `0`）。
  - RDK `~/vision_assist/live.log` 与 `/telemetry` 核验收到连续待机遥测：`WAIT ALL_BLACK G=00100110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`；`/telemetry` 返回 `mode=live`、`cal=True`、`timer=IDLE`、`run_ms=0`、`estop={'available': True, 'active': False}`、`stm32_state=WAIT`。
- **RDK 热部署已完成（2026-12-15 16:29 CST）**：
  - 核实录像空闲后备份旧文件至 `~/vision_assist/backup-estop-lift-20261215/`，同步 7 个文件（`uart_proto.py`、`navigation.py`、`mjpeg_server.py`、`vision_pipeline.py`、`dashboard.html`、`map.css`、`map.js`）至 `~/vision_assist/`，两端 SHA-256 全部一致。
  - 重启 `vision-assist.service` 后核实 `ActiveState=active (running)`、`MainPID=9680`、`NRestarts=0`、`ExecStart --mode live` 未变；板端核验 `IMPORT_OK ESTOP=0xd0`。
- **WebUI 计时器 + WebUI 急停按钮 + 抓起悬空自动停机（2026-12-15 16:25 CST，离线验证完成）**：
  1. **WebUI 发车-终点计时器（`rdk/navigation.py`、`rdk/dashboard.html`、`rdk/map.css`、`rdk/map.js`）**：
     - 顶部工具栏新增等宽数字秒表（`#stopwatch`），首帧 `NAV2` 自动起表并按 STM32 `run_ms` 同步平滑递增；收到 `STOP FINISH` 立即精确锁定为 `完赛` 用时，收到 `STOP ESTOP` / `STOP LIFTED` 或其他异常停车锁定为对应停车用时，回到 `WAIT ALL_BLACK` 自动清零；历史回放模式同步展示当前帧时间与整趟总用时。
  2. **WebUI 一键急停（`src/vision_uart.h`、`src/control.h`、`src/control.c`、`src/telemetry.c`、`src/blackbox.c`、`rdk/uart_proto.py`、`rdk/navigation.py`、`rdk/mjpeg_server.py`、`rdk/vision_pipeline.py`、`rdk/dashboard.html`、`rdk/map.css`、`rdk/map.js`）**：
     - 新增 `VISION_ESTOP = 0xD0` 协议帧与 `POST /estop` 接口（同源校验），前端工具栏新增红色高对比度 `急停` 按钮；点击后立即触发 `100 ms` 内 5 帧连发，**观察模式（`observe`）与视觉辅助模式（`live`）均生效**。
     - STM32 `Control_Step()` 入口最高优先级响应新鲜 `VISION_ESTOP`（`<= 250 ms`）：行车中立即 PWM 归零、`Motor_Disarm()` 并锁停至 `ESTOP`（遥测 `STOP ESTOP`、黑匣子 `ESTOP`）；待机中抑制全黑发车。
  3. **抓起悬空自动停机（`src/control.h`、`src/control.c`、`src/telemetry.c`、`src/blackbox.c`、`rdk/navigation.py`、`rdk/map.js`）**：
     - 解决此前救车阶段放开限制后把车拎离白垫（8 路灰度悬空读全黑 `black_mask == 0xFF`）导致车轮持续空转的问题：在离开起跑线（或发车满 `START_LAUNCH_MAX_MS`）后，若处于任意非正常循迹阶段（含 `AVOID_RESCUE`、绕障与丢线恢复）且连续 `>= 7` 路黑满 `LIFT_CONFIRM_MS = 500 ms`，立即 `stop(LIFTED)`（PWM=0 + `Motor_Disarm()`，遥测 `STOP LIFTED`，网页显示 `悬空保护停车`）。正常循迹下 `>= 7` 路黑仍保持原终点（`10 ms`）或全黑模糊（`600 ms`）逻辑；短暂 `< 500 ms` 压黑不会误触发。
  4. **离线验证结果（未提交、未烧录 STM32、未热部署 RDK）**：
     - `sh tests/run.sh --arm`：**全部 PASS**（含新增 `test_estop_and_lift_stop` 覆盖待机抑制发车、循迹/救车急停、短压黑不误停与 `>= 500 ms` 悬空停机，及双 Cortex-M3 交叉编译）。
     - Python 单元测试：`tests/test_map4.py` **20/20 OK**；`tests/test_dashboard.py` 新增 `test_stopwatch_lifecycle_and_estop` **OK**，原有 6 项 **OK**，另有 3 项既有用例（`test_cross_round_trip`、`test_fault_report_only_once`、`test_timeout`）因前序 `2c99364` 救车放开刻意移除救车超时与 `cross_align` 而保持原有失败。
     - `rdk/map.js` 语法检查（`JS_OK`）与 `git diff --check`（`GIT_DIFF_OK`）均通过。
- **STM32 烧录与启动核验完成（`2026-12-15 16:01 CST`）**：
  - 使用 CubeIDE GNU ARM `14.3.rel1` 工具链编译生成 `build/rescue-unlock-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`35140` 字节，`35` 页，`[0x08000000, 0x08008944)`，保留末尾 1 KiB 黑匣子页；SHA-256 `8f53d2ace97ffab9271b6a7fb0dd4f189e5639671ba0328751005a6b278199de`）。
  - 经 RDK `/dev/ttyUSB0`（`~/stm32-isp/isp.py --receive` + `stm32flash 0.5`，`57600 8E1`）识别 `Device ID: 0x0410`（Bootloader `0x22`），擦写前 `35` 页并逐页回读校验至 `0x08008944 (100.00%) Done`，执行 `Starting execution at address 0x08000000... done`（退出码 `0`）。
  - RDK `~/vision_assist/live.log` 与 `/telemetry` 核验收到连续待机遥测：`WAIT ALL_BLACK G=00100010 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`、`mode=live`、`calibrated=True`、帧耗约 `26.2–43.3 ms`。待断电拔下载线、恢复 JP1 与正常供电后架空复位核验三路超声与双向通信，再上赛道实测（注意全黑 5 秒发车）。
- **RDK 热部署已完成（`2026-12-15 15:56 CST`）**：
  - 核实录像空闲（`record.key=''`）后备份原文件至 `~/vision_assist/backup-rescue-unlock-2c99364/navigation.py`，同步 `rdk/navigation.py` 至 `~/vision_assist/navigation.py`（两端 SHA-256 均为 `ad4638e22c728e1a5c83e0dd8e8ba906e32fb490afaefb239d2285a10abc39de`）。
  - 板端核验 `IMPORT_OK ALLOW_REALIGN= False ALLOW_S_SEARCH= True S_SEARCH_DELAY= 0.0`；重启 `vision-assist.service` 后核实 `ActiveState=active (running)`、`MainPID=4990`、`NRestarts=0`、`ExecStart --mode live` 未变，`/telemetry` 返回 `mode=live`、`calibrated=True`。
- **Git 状态**：已在 `小组仓库_astra`（`astra` 分支）显式提交全部 **12 个文件**（11 个工程修改文件 + 同步后的相对路径 `小组仓库_astra/SESSION_CONTEXT.md`，`git diff --cached --check` 0 问题，`+755/-545`），生成提交 **`2c993645a98ec1ee63c0506dcf9e79b709ae97d6`**（日志：`astra: 救车阶段放开非电机保护限制并加大回线限额（尚未实车测试）`）。当前本地 `astra` 相对 `origin/astra` 处于 `ahead 2`（含前序 `68a0b20` 与本次 `2c99364`），仅保留原有未跟踪/未暂存项（`.DS_Store`、`build/`、`rdk/__pycache__/`、`tests/__pycache__/`）。`小组仓库` 与 `小组仓库_视觉联调` 未改动。
- **加大 `AVOID_REJOIN` 回线限额（`src/obstacle_avoidance.c`，针对 `134324`/`134435` 第 3 障回线在 `900 mm / 1640 ms` 提前转入 `RESCUE`）**：
  - `REJOIN_LIMIT_MM`：`900 → 1500 mm`（主回线弧程上限 +600 mm，`TRAVEL_TIMEOUT_MS = 9000 ms` 时间兜底不变）；
  - `REJOIN_GRACE_MM`：`150 → 250 mm`、`REJOIN_GRACE_MS`：`1200 → 1800 ms`（临近上限触线宽限同步放大）；
  - `tests/test_obstacle_avoidance.c` 与 `tests/test_rejoin.c` 对应边界断言已同步更新（并验证 `950 mm` 仍保持 `AVOID_REJOIN`，`1550 mm` 才转 `AVOID_RESCUE`），`sh tests/run.sh --arm` 全部 10 组主机 C 单测及双 Cortex-M3 ARM 编译重新 PASS。
- **救车阶段全链路放开（保留电机保护，非救车阶段原样不变）**：
  1. **STM32 `src/vision_recovery.c`**：帧有效期 `ttl` `130 ms → 350 ms`；同 ms 包放行（`>=` 改 `>`）；取消 2 帧 `GUIDE_CONFIRM` 首帧停等，首帧有效包直接驱动；`MAP_TURN` `line_offset` 放宽至 `-100..100`（非零）；移除 `speed_hint > 24` 拒收（仍受 `max_percent = REJOIN_RESCUE_PERCENT = 24` 钳位）。
  2. **STM32 `src/obstacle_avoidance.c`**：在救车阶段（`AVOID_RESCUE` 及救车触发的 `AVOID_VERIFY`）跳过 `!ranges_ready()` 刹停/`AVOID_SONAR_FAULT`、`interrupted` 拒验、`emergency_range()` 近障硬停、`TIME`/`DISTANCE`/`SCAN_LIMIT`/`ENCODER`（`step > 32`）中止（遥测计数饱和至 `UINT16_MAX`）、`cross.active` 80 ms 制动与 3200 ms 超时及 `rescue_permitted()` 超声拦截（救车期无条件返回 `true`）；宽黑/分裂/消隐灰度在 `AVOID_RESCUE` 中立即返回 `AVOID_REQUEST_VISION`；`verify_stripe()`/`reject_verify()` 跳过 `RANGE` 拒验、`STEP` 改为退回 `AVOID_RESCUE` 且取消 `RESCUE_LIMIT_MS` 硬停。（`a->realigning` 独立保护分支原样保留。）
  3. **STM32 `src/control.c`**：`gate_search()` 对非 `realigning` 救车取消 100 ms `settling` 制动、`rescue_permitted()` 超声暂停、`4000 ms / 600 twice-mm / 换向` 分段停顿、`front < 260` 降速至 19%、`310` 单段旋转限额与 `"ENCODER"` 漂移/步进硬停；`avoidance_allows_track()` 去掉 `cross.active` 16% 限速与横线旋转停顿门控（统一透传 `REJOIN_RESCUE_PERCENT = 24`）。
  4. **RDK `rdk/navigation.py`**：`S_SEARCH_DELAY = 0.0`；`Nav.parse()` 允许 `RESCUE` 阶段 `mask != 0`；`transmit()`/`command()` 救车期保鲜放宽至 `<= 0.35 s` 且 `good_nav >= 1`；`on_report()` 在 `n.window` 期间跳过 `clock_floor` 清零 `good_nav`；`_permissions()` 救车期全放行（`pivot_denial = None`）；`_map_offset()` 跳过 `echoes`/`clearance_points`/场边/`excluded`/`relock_pending`/`seen < 8`/`good_nav < 2`；`_plan()` 跳过 `settle_until`/`segment`/`weak_travel`/`loss_anchor`/`SUSPECT`/`heading_conflict`/`LOST`/`_consensus`，无解立即回退 `'S_LATCH'`；`_s_bearing()` 与 `_s_search()` 解除 `mask`/`gap`/`relock_pending`/`LOST`/`_direction`/`FINISH_GUARD`/`weak_travel`/`_consensus`/`fwd_clear`/`settle_until`/`prolonged_rear`/`open_ahead`/`BRANCH_JUMP_REJECTED`，始终输出 `MAP_TURN` 或 `MAP_DRIVE`（`speed_hint = 20`，无定位/`white_falsified` 时走纯前进 S 形扫线）；`command()` 救车速度统一 `20–21%`（`HIGH` 21%，其余 20%）并移除转后 `settle_until` 制动与 `front < 260` 降速。
  5. **严格保留的电机保护（未触碰且已加 C 单测 `test_rescue_motor_protection_intact` 回归锁死）**：
     - `avoidance_motion_ok()`（`MOTION_CHECK_MS=1800`、`MOTION_MIN_MM=4` 堵转保护 → `stop(AVOIDANCE_STALL)`）；
     - `check_encoders()`（`ENCODER_WINDOW_MS=20`、`ENCODER_MAX_COUNTS_PER_MS=12` 编码器超速/飞车保护 → `stop(ENCODER_RATE)`）；
     - `SysTick_Handler()`（`CONTROL_DEADLINE_MS=60` 控制超时保护 → `stop(CONTROL_TIMEOUT)`）；
     - `MOTOR_PWM_LIMIT`、`AVOID_PWM_MAX=380`、`REJOIN_RESCUE_PERCENT=24`（`240` PWM 上限）及停机 `Motor_Arm/Disarm`。
- **双端验证与 6 趟实车日志离线回放全部通过（离线验证，实车仍待上车核验）**：
  - `sh tests/run.sh --arm`：**全部 PASS**（`R08-FT pinout guards`、全部 10 组主机 C 单测含新增 `test_rescue_motor_protection_intact`、双 Cortex-M3 ARM 交叉编译 `-Wall -Wextra -Werror -Wconversion`）。
  - Python 单元回归：`tests/test_map4.py` **20/20 OK**；`tests/test_navigation.py` 非端口 **30/30 OK**（2 项本地 HTTP 绑定受沙箱限制未跑）。
  - `tests/replay_map4.py`（`ground-arc2.json`）6 趟实车日志离线回放全部退出码 0、**救车阶段 981/981 帧即时输出 `MAP_TURN`/`MAP_DRIVE`，0 帧 HOLD**：
    - `125952`：`MAP_TURN/OK: 8`（0 HOLD）
    - `131831`：`MAP_TURN/OK: 34`, `MAP_TURN/S_SEARCH: 75`, `MAP/S_SEARCH: 127`（0 HOLD）
    - `133501`：`MAP_TURN/OK: 248`（0 HOLD）
    - `133805`：`MAP_TURN/OK: 248`（0 HOLD）
    - `134324`：`MAP_TURN/OK: 196`（0 HOLD）
    - `134435`：`MAP_TURN/S_SEARCH: 45`（0 HOLD）

以上提交、部署及烧录状态以后续 `c7d1499` 的交接为准。

### 历史记录（2026-12-15 14:05，已被上方救车全放开更新）
- 四趟新复盘（`134324`/`134435`/`133501`/`133805`）确认 `134324` 与 `134435` 均在第 3 障右弯（`prog≈353..356`）因 `REJOIN_LIMIT_MM=900 mm` 转入 `RESCUE`，且 `134324`/`133501`/`133805` 均撞上 RDK `SWEEP_BLOCKED`→`REAR` 死锁。随后按用户要求实施了上述救车阶段全链路放开。

### 历史记录（Codex 13:28 交接）
- Git 按本地跟踪引用均无领先落后。小组仓库 feat/rdk-vision a7ecdf1 原有16项，视觉联调 feat/r08-ft-vision-uart d60f877 干净， 小组仓库_astra astra ee18411 有12修改（含前轮）及 build/、rdk/__pycache__/ 未跟踪。未提交推送。本轮未改源码。已按现场确认烧录并同步 172.20.10.2。57600 初始化失败、NACK，重新进下载模式后用联调/RDK烧录/isp.py 临时给两次 stm32flash 均增加 -b 19200，识别0x0410，cross-align HEX SHA256 bdfbf64858399c371c2408db916f29e3007dc04fc0cd56f199eb8bd45aa879f9，35760字节35页，回读至0x08008bb0 100% Done，0x08000000启动成功。
- ~/vision_assist/backup-cross-131831/ 已备份，navigation.py 0472c3f6、map.js 07712690 两端SHA一致。vision-assist.service active，默认live未变，nav.calibrated=True。重启后看板收到 WAIT，采样时 fresh=False、VIS=TIMEOUT(rx=0,bad=0)，暂未验证双向通信。待断电恢复JP1与正常接线，架空复位确认新鲜遥测、视觉接收与待机，注意全黑5秒起跑。
- astra 小车最新版_R08-FT 新增救援 CROSS_ALIGN，仅近期前进后全黑制动稳定80ms、非终点保护区、地图可信且旋转净空允许，双包确认按切线限幅对正，遇窄线制动验线。保留正常终点和同向回线。改 src/{obstacle_avoidance.c,h对应头文件,control.c,telemetry.c}、rdk/navigation.py、rdk/map.js、ATLAS.md、tests/{test_integrated.c,test_map4.py,test_dashboard.py}。
- sh tests/run.sh --arm、python3 build_r08.py（build/cross-align）、node --check rdk/map.js、git diff --check、Python unittest 66项、历史回放14项通过，见联调/2026-12-15/全黑对正/。125952 模拟新授权建议向右，非实车验证。
- 联调/2026-12-15/131831复盘/ 保存 JSONL、MJPG、tail.log、frames.jpg。11.317 VERIFY 后11.357 MASK退出，11.517救援后灰度一直白。21.479至29.283断续S_SEARCH 52帧含37 DRIVE。视觉匹配停在23，帧210进度123但位姿最近点255，距进度点1065mm，非实测误差。29.603误差估计301mm LOST，29.763 UNLOCALIZED，41.483 TIME。没有全黑，候选无法解决这趟。
- 待讨论验线横移容错、进度与位姿一致性、边缘识别和S连续性，未针对131831改代码。已完成双端更新，待实测横压对正、正常终点停车，建议外拍同步核验漂移。

### 已完成实施清单（131831，见上方最新进度）
1. P0 src/obstacle_avoidance.c 验线。复现 11.317→11.357 的 00111000→00001111，制动后给连续横移短暂纠偏窗口，区分文字/瞬间触线，保留避障与回线同向，不用触线重置总预算。
2. P0 rdk/navigation.py 核查 _advance_route、_grade、_s_bearing。联用轮距航向、位姿投影、进度和历史分支，多候选重定位。帧175/210/242进度点距离570/1065/1166mm，不能直接跳最近支路。用灰度探头落点预测过线，持续预测压线但全白时降低该假设权重，重新匹配。禁止根据失效坐标长距离运动。
3. P1 MAP累计行驶仍无触线则保持有界左右扫线周期，避免每次新MAP打断。131831有52帧S含37帧DRIVE，需按实际轮速验证连续性。定位失效时只在最后可信位置附近有净空且边界可信时有限搜索。利用地垫边缘抑制向外动作，保留预算、通信、电机、碰撞及正常终点保护。
4. 回放131831、125952，补分支跳变、全白反证、短暂图案、连续S、边缘、无相机和终点测试。记录预测与实际触线、候选切换和中断原因。跑ARM编译与双端测试。现场用外拍同步核验位置，旧录像不能证明绝对误差。新改固件另行确认烧录。

### 历史记录
> **最新说明** 125952 在5黑时已制动，非终点。git blame 核实 527359e 的 rescue_step 对非窄线且有黑直接制动并清计数，control.c 暂停视觉。REJOIN 有横穿判定，RESCUE 无持续宽黑解除路径。仅答疑，未改代码或板端。Git三树分支、HEAD、改动数复核未变。

> **最新** 联调/2026-12-15/125952复盘/ 已保存 JSONL、MJPG、tail.log、frames.jpg。第二次回线失败，NAV2 16598已授权RESCUE，16678起实动MAP，17678五黑撤权制动，17718全黑，46558 TIME/LINE_TIMEOUT。录像139/143可见横线。疑横压赛道后宽黑制动无法解除，src/obstacle_avoidance.c rescue_step 1525，未进VERIFY，未触发S。下步评估救援宽线横穿和对正，区分地面/文字/终点。只读，双端版本和Git同下，未改代码、部署或烧录。

### 本轮已完成工作与验证结果
对照九页工程图册版第 2、5、6、7 页与 astra 当前 navigation.py、map.js、避障代码及联调记录，准备视觉判侧、地图融合定位、丢线救援、灰度验线和网页复盘的汇报文案。本轮仅更新根交接，未修改 PPT、源码或板端，未重新测试或烧录。

### 代码与 Git 状态
git status -sb 和 git log 核对。主库 feat/rdk-vision a7ecdf1 有 16 项本地变化（视觉、打印资料及原有文件），视觉联调 feat/r08-ft-vision-uart d60f877 干净，astra ee18411 修改导航、看板、避障及测试共 7 文件，另有 build 和缓存。三树均与本地 origin 跟踪引用齐平，未重新查询远端，未推送。RDK 与 STM32 上次同步见下。

### 当前未解决的问题 / 阻塞点
新版本完整救援回线尚待实跑验证。上次部署后的状态见下。

### 下一步待办与物理核验项
汇报优先改第 5 至 7 页，使用仓库照片先征得同意。实车按下方最新部署记录核验 JP1、测距和双向通信，复测左右绕障及灰度接管。

> **最新部署** 用户已授权并重新进入下载模式。新地址 sunrise@10.133.36.170，看板端口8080。首握手未擦写，第二次 ISP 识别0x0410，写入 same-side 9a6f5442，35276字节35页，0x080089cc校验100%并启动。
> RDK ~/same-side.v2OiNI/flash2.log，备份 backup/。navigation.py f137df2b、map.js adcff768 已同步。服务active enabled，默认live，标定有效，31.5fps。启动后WAIT ALL_BLACK，FAULT=- ENC=0,0 TX OFF，三路NO_ECHO。待断电恢复JP1、移除下载线，检查测距、双向通信及左右回线。三树状态同下，未提交推送。

> **当前，取代下方反向旋转方案** 禁用旧候选 build/edge-align（文件仍在，不要烧）。使用 astra build/same-side/*.hex SHA256 9a6f54426517e105d6bf9145e95394251fab3a0b703a2c415176fd3017a4169a。084641录像及NAV2复核，左端接触未VERIFY，触线不等于完成回线。src/obstacle_avoidance.c/.h 去掉阶段3，保留原同侧旋转，持续反侧边缘窄线允许低速先前移到总130mm再评估。rdk/navigation.py/map.js 授权救援 S 等待200ms，去独立1200mm上限，可信LOW可14%试探，累计65mm，预测边界；保留近碰、通信、电机、预算、灰度交还。tests/test_rejoin.c、test_map4.py、replay_map4.py。sh tests/run.sh --arm、build_r08.py --toolchain CubeIDE工具目录 --output-dir build/same-side、node --check、Python unittest 63项、13趟离线通过，见联调/2026-12-15/同侧回线/。未烧录、部署、推送。RDK上次离线，默认live不改。待授权后更新两端，左右绕复测及场内边界核验，真实结果待测。astra ee18411 未提交7文件+原2目录，主库 feat/rdk-vision a7ecdf1 16条，视觉联调 feat/r08-ft-vision-uart d60f877干净，三树无本地跟踪差异。


> **已废弃候选** astra ee18411 与 origin/astra 对齐，未提交7文件及原 build/__pycache__。主库 feat/rdk-vision a7ecdf1 16项，视觉联调 feat/r08-ft-vision-uart d60f877 干净。未推送、部署或烧录，RDK上次离线。src/obstacle_avoidance.c/.h 新增 ALIGN_STAGE=3，REJOIN 反侧窄线持续6帧且前移50mm、航向允许时向线侧限约40度低速纠偏，受净空约束，仍需验线。rdk/navigation.py、map.js 改 S_SEARCH 权限、运动相位和中文，禁掉头不变。tests/test_rejoin.c、test_map4.py、replay_map4.py 回归。sh tests/run.sh --arm、build_r08.py --toolchain CubeIDE工具目录 --output-dir build/edge-align、node --check rdk/map.js、Python unittest discover 62项、13趟回放通过。结果 联调/2026-12-15/触线修复，HEX SHA256 f4c934361755e2f1256413caf2137910537f1a0fa73bd3c7f018ee2064e23aa7。084641整趟重算#202位置偏约10cm主MAP有解，单测固定归档位姿可转S，211316有9条S建议，未验证实车。待单独授权烧录及停车更新RDK两文件，保留默认live，左右绕各复测看阶段3→VERIFY及S的实际PWM。

> **最新** git ls-remote 已核实远端 astra 与本地均为 ee18411，已推送，无需补推。astra 仅 build/、rdk/__pycache__/ 未跟踪。主库 feat/rdk-vision a7ecdf1 16条，视觉联调 feat/r08-ft-vision-uart d60f877 干净，均与本地跟踪引用一致。本轮仅更新交接。RDK 172.20.10.2 SSH 超时、8080 不通，无法核实 S_SEARCH 部署；最后记录 08:28 STM32 已恢复 MAP4，标定暂停，08:44 RDK 已禁 REALIGN。待联网先比对 navigation.py SHA256 e0ccdfac4ec630801ae595d59b7dc0845571be7a129c90a1bb22db074efc8f7b，若不一致先检查差异，停车确认后再安排更新。保持默认 live。未部署、烧录或推送。

> **历史（09:18，待推送状态已过时）**
> - 已在 `小组仓库_astra`（`astra` 分支）显式提交 `小车最新版_R08-FT/rdk/navigation.py` 与 `小车最新版_R08-FT/tests/test_map4.py`（`+195/-3`，`git diff --cached --check` 通过），生成提交 **`ee184118b38e20a4e3de1740f709ad471779e26f`**（`astra: 救援失败增加结合全局定位的 S 形探路兜底（S_SEARCH）`）。
> - 当前本地 `astra` 相对 `origin/astra` 处于 `ahead 2`（含前序 `36669c5` 禁用掉头申请与本次 `ee18411`），仅 `build/` 与 `rdk/__pycache__/` 未跟踪。因沙箱无法读取 macOS 钥匙串 GitHub HTTPS 凭据，`git push` 返回 `Device not configured`，待用户在本机终端执行 `git -C '.' push origin astra` 推送。`小组仓库` 与 `小组仓库_视觉联调` 未改动。
> - **方案与验证摘要**（无需重烧 STM32，保持 `ALLOW_REALIGN = False`）：
>   1. **结合全局定位的 S 形探路兜底（`S_SEARCH`）**：在 `rdk/navigation.py` 新增 `ALLOW_S_SEARCH = True`、`S_SEARCH_DELAY = 0.45` s、`S_SEARCH_MAX_MM = 1200.0` mm 与 `_s_bearing()` / `_s_search(now)`。在 STM32 授权救援窗口（`n.window and n.allowed`，`n.recovery != 3`）下，主 MAP 连续失败满 `0.45 s` 后自动接管，结合全局位姿朝赛道/场内偏置并叠加 360 mm 波长正弦 S 形扫线（`MAP_DRIVE speed=19` / 背向先 `MAP_TURN speed=18`），严格遵循三向超声净空与 STM32 灰度瞬时抢回。47/47 非端口单测通过；离线回放 `084641` `#195..#345` 卡死段于 `#202`（`ms=24535`）激活并连续输出 143 帧 S 形引导。待连 RDK 后热部署至 `~/vision_assist/navigation.py`。
>   2. **`084641` 复盘（证据存 `联调/2026-12-15/084641复盘/`）**：第 1 障右绕（`SD=1`）回线至 `#086–#087` 时左端触线（`G=11000000`，`frame_088` 证实黑线在左侧），但 `ALIGN_STAGE=1`（`src/obstacle_avoidance.c:1315`）按 `SD=1` 无条件原地右转 ~74°（`-173.7° → -99.6°`）把车头拧离黑线，扫满后调用 `resume_search()` 退回 `REJOIN` 并在白区彻底丢线，进 `RESCUE` 后主 MAP 走偏 17 段并干等 17.8 s 至 `30000 ms` `RESCUE_EXIT=TIME`。

> **前序（08:45 本地提交 `36669c5`，待本机终端推送）** 按用户要求在 `小组仓库_astra`（`astra` 分支）显式提交禁用逆行掉头申请的 3 个文件（`rdk/navigation.py`、`tests/test_map4.py`、`tests/test_dashboard.py`，`+27/-1`，`git diff --cached --check` 通过），生成提交 **`36669c5b5fefbbe3da2c668d5605770ef65832e9`**（`astra: 暂时禁用 RDK 逆行纠向掉头申请（ALLOW_REALIGN=False）`）。`git status -sb` 显示 `origin/astra` 已更新至前序提交 `d8487f7`，当前本地 `astra` 处于 `ahead 1`（仅 `build/` 与 `rdk/__pycache__/` 未跟踪）。因沙箱无法访问 macOS 钥匙串 GitHub HTTPS 凭据，待用户在 Mac 终端执行 `git -C '.' push origin astra` 完成推送。RDK 已运行该版本（`navigation.py` SHA-256 `6fd93459...`，`MainPID=32644`），STM32 运行 `map4-candidate`（`4ffde9c9...`）。`小组仓库` 与 `小组仓库_视觉联调` 未改动。

> **前序（08:44 禁用逆行纠向 `REALIGN` 并部署至 RDK）** 在 `rdk/navigation.py` 新增 `ALLOW_REALIGN = False` 并在 `_request_ready()` 中直接返回 `False`（保留逆行检测用于定位/看板观测，无需重烧 STM32）。`test_map4.py` / `test_navigation.py` / `test_dashboard.py` 非端口用例 44/44 通过。已备份至 RDK `~/vision_assist/navigation.py.bak-before-disable-realign`，上传并核验两端 SHA-256 均为 `6fd934594f66ed66e8bfefe5cb3d8c6460088d2eaa4a1131ca7ba16b377ad188`、`IMPORT_OK ALLOW_REALIGN= False`，重启 `vision-assist.service` 后核实 `active/enabled`、`MainPID=32644`、`NRestarts=0`、`ExecStart --mode live` 未变，`live.log` 帧耗约 `26.2 ms`。

> **前序（08:31 `astra` 本地提交 MAP4 `d8487f7`，待本机推送）** 按用户要求在 `小组仓库_astra`（`astra` 分支）显式暂存 20 个 MAP4 文件（17 个已跟踪修改 + 3 个新增文件 `rdk/calibrate_odometry.py`、`tests/replay_map4.py`、`tests/test_map4.py`，未纳入 `build/`、`rdk/__pycache__/` 及根交接文件），`git diff --cached --check` 通过，生成提交 **`d8487f7b1ae8c9908fc326cede89420375cb4936`**（`astra: 上车 MAP4 双端固件与里程标定工具（双向定位、逆行纠向与里程优化）`，`+962/-117`）。因沙箱无法读取本机钥匙串凭据，待用户在 Mac 终端执行 `git -C '.' push origin astra` 推送。`小组仓库` 与 `小组仓库_视觉联调` 未改动。

> **前序（08:28 `map4-candidate` 烧录成功并核验启动）** 用户暂停转向标定并明确确认烧录 `小组仓库_astra/小车最新版_R08-FT/build/map4-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`34784` 字节，`34` 页，SHA-256 `4ffde9c9e0ef87cfadec1c74d4e9323b0637de755eb7144c3d573ec7c5809875`）。重进下载模式后，经 RDK `/dev/ttyUSB0`（`~/stm32-isp/isp.py --receive` + `stm32flash 0.5`，`57600 8E1`）识别 `Device ID: 0x0410`（Bootloader `0x22`），擦除前 `34` 页（保留末尾 1 KiB 黑匣子页），逐页回读校验至 `0x080087e0 (100.00%) Done`，执行 `Starting execution at address 0x08000000... done`（退出码 `0`）。随后 RDK `~/vision_assist/live.log` 实测收到 `[STM32] SONAR AVOIDANCE | R08-FT | NAV2 | MAP4` 启动横幅、黑匣子回放完整保留，以及连续待机遥测 `WAIT ALL_BLACK G=00110010 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`（`tx=OFF`）。当前双端均已对齐 MAP4。未改 RDK 服务。

> **前序（08:21 转向标定首趟 `PIVOT_L` 日志核验）** 读取 RDK `~/vision_assist/live.log` 确认用户首趟成功触发 `PIVOT_L`（左原地转）：`RUN` 中途 `ENC=-444,441`，行至 `ENC=-1709,1308` 时因两轮计数差 `401 > 350` 触发 `ASYMMETRY` 保护提前刹停，500 ms 稳定后锁定输出 `[STM32] CAL PIVOT_L ASYMMETRY LOCK=1 MASK=0 CLEAR=1 ENC=-1760,1324`（用户目测转了约 `180°`）。按已标定直线比例 `0.14068655 / 0.14206563 mm/count` 折算，左轮 `-247.61 mm`、右轮 `+188.09 mm`、轮差 `435.70 mm`；若实测为 `180°`，对应等效原地轮距约 `138.7 mm`（相对 `130 mm` 物理轮距偏大约 `6.7%`）。未改源码、RDK 服务或 Git 三树。

> **前序（08:15 标定待机状态核验）** 读取 RDK `~/vision_assist/live.log` 末尾确认 STM32 已稳定输出 `[STM32] CAL NONE SELECT LOCK=0 MASK=0 CLEAR=1 ENC=0,0`（全白、三路超声净空 ≥350 mm、已通过 1.2 s 初始全白进入 `SELECT` 待选档）。已核对 `转向标定/src/app.c` 并向用户说明精确遮挡选档（`0x0f`/`0xf0`/`0x03`/`0xc0` 保持 2 s）→ 全黑确认（`255`）→ 撤卡全白 → 退开 5 s 倒计时发车的操作步骤。未改源码、RDK 服务或 Git 三树。

> **前序（08:10 转向标定固件已烧录并启动）** 经用户确认并重新进入下载模式后，通过 RDK `/dev/ttyUSB0`（`~/stm32-isp/isp.py --receive` + `stm32flash 0.5`，`57600 8E1`）识别 `Device ID: 0x0410`（Bootloader `0x22`），擦除前 `6` 页（保留末尾 1 KiB 黑匣子），写入 `TURN_CAL_ONLY_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`5520` 字节，SHA-256 `7c80439dab99562ec376a3b90a976babaa15ccee2cbf59a392dbbd1d2d89c1ef`），逐页回读校验至 `0x08001590 (100.00%) Done`，执行 `Starting execution at address 0x08000000... done`（退出码 `0`）。随后 RDK `~/vision_assist/live.log` 实测收到 `[STM32] CAL NONE WAIT LOCK=0 MASK=116 CLEAR=0 ENC=0,0`（`tx=OFF`，相机帧耗约 `27 ms`）。未改源码、RDK 服务或 Git 三树（主/astra/视觉分支 HEAD 及状态数不变，无提交推送）。

> **当前** 联调/2026-12-15/转向标定/记录.md 为本轮编译测试、使用细节。075122正常终点776，无逆行误报。临时专用固件编译及9项模拟通过，未实车，未烧录，需确认。原speed-boost-candidate恢复文件哈希与00:56一致，恢复也需确认。RDK未改。Git主/astra/视觉分支HEAD未变，16/22/0条，无提交推送。

> **转向标定** 已查部署副本和 calibrate_odometry.py，当前 track_mm=130，尚缺带载 pivot 和 arc 实测角度与轮计数。可先跑观察模式核验弯道，再分项标定，未改代码、服务或 Git。

> **最新部署** 已在 STOP FINISH 时备份到 RDK ~/map4-update.9s3xXZ/backup/，更新 ~/vision_assist/ 的 navigation.py、uart_proto.py、dashboard.html、map.js、ground-arc2.json，五项哈希与本地一致。实测比例和130/70加载成功，vision-assist active/enabled，8080首页及遥测正常，约34.8 fps，当前 observe、tx=false、calibrated=true。曾临时改启动模式，用户要求默认不变，已恢复原 20-atlas.conf，cmp一致，daemon-reload 后 ExecStart --mode live 已核实，未二次重启。后续勿改默认启动模式。STM32 未烧录，旧固件未验证支持 MAP4 REALIGN，不应期待自动掉头纠向。下一步本次观察模式跑车对照地标。Git 三树状态沿用下文，本轮无源码修改或提交推送。

> **当前进展** astra 的 小车最新版_R08-FT/rdk/navigation.py 显式 mm_per_count 时按轮均值累计循迹进度，近原地反转不计，逆向扣减，旧名义参数保留原算法。tests/test_map4.py、tests/replay_map4.py 补回归。/opt/miniconda3/bin/python3 -B -m unittest discover -s tests 56项通过（本地端口需沙箱外），replay_map4.replay 用14日复盘目录10趟及15日无障碍两趟共12趟断言通过。联调/2026-12-15/里程优化/ 含结果、三个文件及配套 ground-arc2.json，旧MAP4 zip未更新，需完整MAP4配套，不能直接覆盖旧板。074048/074210 进度618/656→776/776，峰值7778/7764mm，首次776距末有效采样120/0ms。与旧记录进度差中位数920/780→30/50mm，非真实误差。213554 32175/32215ms连续申请，213437拦截危险转向，仍未证明实际救回。下一步观察模式配实物地标验证中途精度，左右带载旋转另标。未部署、烧录、提交或推送，Git三树状态数量不变。

> **最新** 两趟已取，无需重跑。联调/2026-12-15/无障碍标定/ 只读下载 RDK 074048、074210 JSONL，观察模式均 STOP FINISH。tests/replay_map4.py 采样离线对照见子目录，baseline 776/776，单换 mm_per_count 621/661，单换 track_mm 或 gray_mm 均776/776，全换 replay 618/656。优先核查 navigation.py 循迹进度轮差扣减与直线尺度耦合，终点截断不能验证中途精度。暂不部署，原地转另测。未改源码、烧录或更新 RDK。三树分支/HEAD 同下，按主/astra/视觉顺序工作区16/22/0条，跟踪分支无本地超前落后，未联网刷新 Git。

> **最新车身标定**　用户确认 A/B/C/D=130/70/120/165 mm。联调/2026-12-15/车身标定/ground-arc2-geometry.json 保存四项和直线参数，导航实际读取 track_mm=130（行驶、原地共用暂估）和 gray_mm=70；rear_mm、width_mm 仅记录，保留旧旋转净空包络。tests/replay_map4.py 十趟见同目录 results.txt 和 replay/，4 趟断言失败：194605 误逆行且两条采样请求，195010/211141 进度637/691，213554 逆行帧280但无请求。213437 虽拦截转向却末进度仅2。禁止直接采用此候选。下一步先观察模式撤障两圈配俯拍，核对进度扣减和弯道航向，再另测带载原地等效轮距。未改代码、部署或烧录，三树分支、HEAD、状态数量与下文一致。

> **最新** 用户确认三趟均 1000 mm，先前距离待确认项已解决。联调/2026-12-15/直线标定/ground-arc2-linear.json 独立副本，左右 mm/count 0.14068655、0.14206563，三趟回算 997.8、1008.1、999.2 mm。tests/replay_map4.py 逐趟结果见 results.txt 和 replay/，213554 仍能判逆向，3 趟对照断言失败（趟次、末进度、逆行帧、请求帧）[('195010', 661, 0, 0), ('194605', 671, 0, 0), ('211141', 706, 0, 0)]。不替换正式标定，待实测轮距、带载转向、无障碍圈核验进度模型。未改仓库和板端，Git 与部署状态见下。

> **最新进展**　RDK vision-assist active，SSH 只读取回 07:11 live.log 末 1800 行到 联调/2026-12-15/直线标定/待机.log。三次待机 ENC 起止 2,37→7110,7045；7110,7038→14292,14118；14295,14119→21391,21158。按每次 1000 mm 用 calibrate_odometry.py 生成假设1000mm.json 对应的 候选.json，未写入实际配置。旧比例每趟约 1.23 m，先确认实测距离和轴心基准。无需重推。三树分支、HEAD、状态数量复核同下，未部署提交或烧录。

> **当前状态**　已基于 c341596 完成双向定位、曲线匹配、救援与看板、历史回归。候选包 联调/2026-12-15/MAP4/MAP4-candidate.zip、轨迹对照.html、标定与验收.md、replay/ 及 video.txt。未部署、未烧录、未提交推送。未核实当前车载版本。上次 RDK 同步是方案 A，本轮没有传输文件；isp.py check 尝试 SSH 时沙箱禁止，改用其本地 image() 验证成功，无实车读写。**本轮之前的设计建议和烧录记录均为历史**。

### 2026-12-15 06:56 代码、验证与下一步
- 小组仓库 feat/rdk-vision a7ecdf1 保留 16 项，视觉联调 feat/r08-ft-vision-uart d60f877 干净，astra c341596 与本地 origin/astra 一致。astra 小车最新版_R08-FT 内 17 个 tracked 编辑，另 3 个新文件 rdk/calibrate_odometry.py、tests/replay_map4.py、tests/test_map4.py。build/、rdk/__pycache__/ 未跟踪不提交。三树无新推送。根交接文件不入库。
- rdk/navigation.py、uart_proto.py、map.js、dashboard.html、ATLAS.md、README.md 和上述标定工具。多候选正反向、整段黑线、渐进修正、进度可退，定位冲突制动复测，限制失效时长距离运动，恢复净空与分级速度。保留无相机普通 MAP 和超声触发，局部双票在同深度、当前近距离前向回波一致时可跨停车判侧。src/control.c、obstacle_avoidance.c/.h、telemetry.c、vision_uart.h 添加非运动申请 0xC0、授权 RESCUE recovery=3、受限原地纠向与灰度验线。每趟最多一次，需标定相机和持续逆行证据。保留队友提速及方案 A 总预算。纠向旋转独立限 5 s、均程 325 mm、轮差 560 mm，轴心位移 ≤32 mm 原地转允许沿用已核验通路至多 4.5 s。无后测距，待核车体、净空和速度。
- tests/test_dashboard.py、test_integrated.c、test_navigation.py、test_obstacle_avoidance.c、test_rejoin.c、replay_map31.py 及两份新测试。按已有 5/30 秒限额更新旧测试，链路中断后直线灰度不再自动解锁。sh tests/run.sh --arm、/opt/miniconda3/bin/python3 -B -m unittest discover -s tests -p 'test_*.py' 55 项含模拟双端纠向、node --check rdk/map.js 与 Node 模拟 DOM、build_r08.py --toolchain CubeIDE工具目录 --output-dir build/map4-candidate 通过。HEX 34784 字节 SHA256 4ffde9c9e0ef87cfadec1c74d4e9323b0637de755eb7144c3d573ec7c5809875。20 文件补丁 git apply --check -R 通过，ZIP 校验通过。
- tests/replay_map4.py 配 MAP3.1/vision_assist/ground-arc2.json 重放 10 趟，213437 #165 HOLD，拒绝原 161°，仍无可靠新线，不能判救回。213554 #262→263 位移约24.5 mm/−5.9°，#266 REVERSE，32215/32255 ms 首对申请，211141、195010、194605 无逆行误报。部分时段仍方向未知。tests/replay_map31.py 1951复盘 标定文件 --map4 通过。旧无参数预期 195146 假设授权右转，当前重放改为等待冲突解除；194605 四帧右、195125 右转保留。无 12 月 15 日提速版实车日志，未证明定位绝对精度或救回率。
- 优先用已有待机固件和 RDK 日志取三组 1000 mm 手推直线 ENC，主控编码器有电、电机动力断开、JP1 断开、灰度避开全黑、无需烧录。详见同目录标定与验收.md。原地转需日后受控带载程序与场地、左右各两次，不能手拧代替。无障碍圈及实际纠向待测。新烧录须单独确认。未动团队 SESSION_CONTEXT.md。

> **历史阶段（06:24）**　git pull --ff-only origin astra 已从 03680bc 快进至 c341596，与 origin/astra 同步，仅 build/、rdk/__pycache__/ 未跟踪。队友新增 23e405a、ee2b764、25deb2b 调整循迹与避障速度；团队交接记录实跑，当前本机未连接设备，未核实板端最新版本。RDK 源码相对 c1e2df7 无差异，沿用方案 A 上次部署记录。小组仓库 feat/rdk-vision a7ecdf1 原 16 项、视觉联调 feat/r08-ft-vision-uart d60f877 干净，均与本地跟踪引用一致。本轮仅更新根交接文件，未改源码、部署、烧录、提交或推送。

### 2026-12-15 06:24 定位复核（优先于旧结论）
- Python 重算 联调/2026-12-14/213554复盘 两份 JSONL，核对 live_tail_6000.log NAV2。无配套视频。213437 #88→89 编码器 25.6 mm/+17.7°，融合位姿跳 256 mm/−54.7°。#165 t=14.797 s LOST/error=508（内部估计，非真值）仍建议 +161.2°，#166 实际 TURN_R；#177→211 轮均程约 958 mm，matches 一直 21，#211 首次制动为 11111110，随后全黑。无轨迹真值无法倒推应转方向。
- 213554 #262→263 NAV2 31455→31535 ms 编码器 24.5 mm/−5.9°，融合跳 550.2 mm/−164.2°，relocks 4→5；#270 HIGH 而 matches 仍 84，#400 进度 776、HOLD UNLOCALIZED。灰度单向硬重锁、正向进度和视觉前向约束可吞掉现场掉头。全程绕障轮程不能直接作比例尺。
- 待确认修改。基于 c341596 先离线双向候选、位姿连续性检查、有符号进度、独立证据恢复置信、救援候选一致性限步，保留网页轨迹。用两趟、完赛样本和提速场景回归。实车后续量直线及双向旋转、无障碍弯道；未申请烧录。

> **历史阶段（12 月 14 日）**　STM32 已烧录 `planA-budget-unlock` 候选固件（`32976` 字节，`33` 页，回读 `100.00% Done` 并从 `0x08000000` 启动），RDK 已配套运行新版 `navigation.py`（`vision-assist.service` `active`，`MainPID=32092`）。代码提交 `c1e2df7` 已在 `origin/astra`，交接文档更新提交 `03680bc` 已在本地 `astra`（`ahead 1`，待推送）。

> **本轮完成与待验**　git diff --binary 与交付包 astra-d9d3aea.patch 的 SHA256 一致，两份新增回放脚本经 cmp 一致，git diff --cached --check 通过。仅提交推送及更新交接，未重新编译、烧录或变更 RDK。待实车验证救援与循迹，先断电拔下载线、恢复 JP1，检查超声与起跑区域。

> **已确认的行为**　仅 MAP 独立救援，保留定向转向，灰度验线软失败在同一时间和里程预算内持续重试。网页观察模式只记录，辅助模式无相机仍可用地图。超声确认障碍存在，当前可靠局部视觉判侧可独立于全局定位。异侧有空间则免判侧摇头直接转出，单视觉不触发，视觉缺失回退纯超声。停车后回波消失可扫描复核存在性，保留超声净空保护。

> **15:04 基线复核**　五级救援和网页状态展示已经由后续会话实现，`109e6aa`、`d9d3aea` 已在远端。不要从 `928ed6e` 重新实现。12 月 14 日 00:56 的烧录记录对应本地尚未提交的分段提速版，独立重编所得 HEX 与该记录及原文件一致。当前关键缺口是烧录后遥测、实跑和救援成功交接证据。15:04 核查时 SSH 两次及网页 `/telemetry` 均超时，不能据此判断是否上电或当前模式。上次 RDK 核实为 `live`，不能假设为观察模式。

> **00:56 烧录记录（Gemini）**　用户重新进入下载模式后，经 RDK `/dev/ttyUSB0`（`~/stm32-isp/isp.py --receive` + `stm32flash 0.5`，`57600 8E1`）成功识别 `Device ID: 0x0410`（Bootloader `0x22`），擦除前 `30` 页（保留末尾 1 KiB 黑匣子）、写入 `build/speed-boost-candidate/` 固件 `30464` 字节（HEX SHA-256 `4034a7c88c9d2bf92fdcb22b477b3ca6462184de6a733b165f4caff8120578de`）并回读校验至 `0x08007700 (100.00%) Done`，随后 `Starting execution at address 0x08000000... done`（退出码 `0`）。后续 SSH 核验 RDK `/telemetry` 未获授权跳过，待恢复 JP1 与正常供电后在看板 `http://172.20.10.2:8080/` 核实启动与跑车表现。

> **前轮进度**　已完成第 2–3、3–4 障间及末障后弯道提速固件开发、全套 C/Python 测试与编译（见第二节）。

> **当前协作约定（用户明确要求）**：多轮跑车期间，每次收到症状只读日志、按轮次汇总现象与证据、分析原因并提出备选方案，不逐次修改代码、编译或催促烧录。等用户明确表示可以统一修改后，再综合处理。烧录仍需单独明确确认。


> **旧基线的介入原则（MAP3 新增超声确认后的判侧例外，拔相机不再等价于观察模式）**　普通循迹和绕障后回线都应先用尽非视觉手段。只有在拔掉摄像头就只能因丢线停车的节点，才可让视觉救场。仍能靠灰度、编码器找线、纠偏、对正或验线时，视觉不得影响控制。找回线即交还灰度。终点和其他故障停车不触发救援。

---

## 一、代码与 Git 状态

- **2026-12-14 20:42 核对**　小组仓库 feat/rdk-vision a7ecdf1 保留 16 项，视觉联调 feat/r08-ft-vision-uart d60f877 干净，两树与本地跟踪引用一致，本轮均未推送。astra 971b8a6 已推送，git ls-remote 核对远端与 HEAD 一致。

- **2026-12-14 15:04 复核**　`git ls-remote --heads origin` 三分支均与对应本地 HEAD 相同，三工作树相对跟踪引用均为 `0/0`。主仓库 16 项本地状态，联调树干净，astra 有 5 个未暂存文件和 2 个未跟踪目录。提速源码仅在本地，单独检出 `d9d3aea` 无法还原本次烧录版本。

- **项目根目录**：`..`
- **远程仓库**：`https://github.com/R0715/-project.git`

### 1. `astra` 工作树（`小组仓库_astra`）
- **当前分支**　astra 971b8a6，已提交 MAP3.1 双端代码、文档和测试共 27 文件。仅 build/ 和 rdk/__pycache__/ 未跟踪。
- **队友分支** `feature/r08-ft-avoidance-finish-v3` 保留在 `f372845`。用户明确不用这一版，未切换、未合并、未烧录。
- **实车版本**　STM32 已烧录 MAP3.1 并回读通过，RDK 已配套更新至 MAP3.1，辅助模式，待机。
- **未追踪生成目录**：`小车最新版_R08-FT/build/`（含 `bend-diag-stages12/`、`atlas-candidate/`、`arc2-quiet/`、**`scan-retention-candidate/`**）、`小车最新版_R08-FT/rdk/__pycache__/`。
- **标定副本同步**：`联调/2026-12-13/相机标定/ground-arc2.json` 已更新 `"verified_on_mat": true` 并附加 `verified_evidence`。

### 2. 主仓库（`小组仓库`）
- **当前分支**：`feat/rdk-vision`（基线 `a7ecdf1`，与本地跟踪引用一致，本地含 `算法/视觉辅助/vision_pipeline.py` 与 `mjpeg_server.py` 同步改动，未 commit）。
- **已原样保留的无关本地文件**：`.DS_Store`、`车架/.DS_Store`、`车架/3D打印/README.md`、`固件/`、`算法/视觉辅助/__pycache__/`、`车架/3D打印/*.3mf`、`车架/3D打印/.DS_Store`、`车架/3D打印/V18支架装配示意.png`、`车架/车架装配.dwg`、`采购调研/`。

### 3. STM32 联调工作树（`小组仓库_视觉联调`）
- **当前分支**：`feat/r08-ft-vision-uart`，最新提交 `d60f877`（已推送），工作区干净。

### 4. RDK X5 板端同步与运行状态（sunrise@172.20.10.2:~/vision_assist）

- **2026-12-14 20:37 MAP3.1 已同步**　~/vision_assist 16 项校验一致。原 16 项已备份 ~/map31-20261214.Ni1KX3/before.tgz，保留 runs 与原服务，enabled、active，live。

- **2026-12-14 19:40 MAP3 已同步**　~/vision_assist 下 16 项与候选 SHA256 一致，原标定哈希相同。保留原自启 --mode live，服务 enabled/active，PID 4483，NRestarts=0。相机正常，地图单级策略，已收到 MAP3 启动行和 WAIT。后续 19:46 实跑证实双向收发。19:53 只读复核 live、calibrated、STOP FINISH、录像空闲，未动程序或服务。

- **2026-12-14 15:04 只读核查**　`172.20.10.2:22` 两次连接超时，`8080/telemetry` 连接超时。本地 `navigation.py` 哈希与下面 00:07 部署记录一致，标定副本 `verified_on_mat=true`。当前板端文件、模式、服务及有无新录像待联网复核。

- **00:07 部署异常停车模式切换放行**：核实 `record.key == ''` 空闲后，同步 `rdk/navigation.py` 至 `~/vision_assist/navigation.py`（两端 SHA-256 均为 `41cfc673b65f9d6f2303b561be9d24066535b7567095feb10da866b18dae157a`），执行 `systemctl restart vision-assist.service`；核实服务 `active (running)`、PID `96888`，`/telemetry` 返回 `mode='live'`、`calibrated=True`、`block_reason='NO_NAV'`（因 STM32 重启服务前已停机静默，复位一次小车即进入待机并随后续异常停车放行切换）。

- **00:00 部署松绑后 `navigation.py`**：核实 `record.key == ''` 空闲后，同步 `rdk/navigation.py` 至 `~/vision_assist/navigation.py`（两端 SHA-256 均为 `96a3b24a35d056030dde8fb7f8d5a667d68e3c14c6dd60a4953a47ccffae73db`），执行 `systemctl restart vision-assist.service`；核实服务 `active (running)`、PID `93836`，`/telemetry` 返回 `mode='live'`、`calibrated=True`、`block_reason='NO_NAV'`。

- **23:47 部署 `navigation.py` 救援门槛与远线引导修复**：核实 `record.key == ''` 空闲后，同步 `rdk/navigation.py` 至 `~/vision_assist/navigation.py`（两端 SHA-256 均为 `3ecefa49c69bb9d3c5883ffdb18fc9941f54023b6fc35d7590ab6ceecbf13b4c`），执行 `systemctl restart vision-assist.service`；核实服务 `active (running)`、PID `90197`，`/telemetry` 返回 `mode='live'`、`calibrated=True`、`block_reason='NO_NAV'`（等待 STM32 下次复位发包）。

- **23:26 启动 5 级视觉救援（`live` + `calibrated=true`）**：核实 `record.key == ''` 空闲后，同步已核验标定 `~/vision_assist/ground-arc2.json`（`verified_on_mat: true`），修改 `/etc/systemd/system/vision-assist.service.d/20-atlas.conf` 将启动参数 `--mode observe` 改为 `--mode live`，执行 `systemctl daemon-reload && systemctl restart vision-assist.service`；核实服务 `active (running)`、PID `79837`，`/telemetry` 返回 `nav.mode == 'live'`、`nav.calibrated == True`，`strategy` 全 5 档（`live/mem/map/sweep/spin`）已解除 `UNCALIBRATED` / `OBSERVE` 门控（当前因车体处于上一趟 `STOP AVOIDANCE / LINE_TIMEOUT` 停机态而显示 `BLOCKED: STOP`，复位重启跑车即生效）。

- **23:02 部署视觉救援策略与 WebUI**：确认停车（`STOP AVOIDANCE`）且无录像写入（`record.key=''`）后，备份旧文件至 `~/vision_assist/backup-rescue-20261213-2300/`，更新并校验 5 个文件 SHA-256 与本地一致：`vision_pipeline.py`（`cd911b1f`）、`navigation.py`（`bd36ccb7`）、`dashboard.html`（`4798a818`）、`map.js`（`08f5d374`）、`ATLAS.md`（`752b9db6`）。重启 `vision-assist.service` 后核验 `enabled`、`active (running)`、PID `65989`、`NRestarts=0`；启动参数仍为 `--mode observe` 并加载 `ground-arc2.json`（`verified_on_mat: false`）；Mac 实测首页 `/`、`/map.js`、`/telemetry`（`projected=True, calibrated=False, block=STOP, fps≈31.8, tx=False`）正常。

- 22:39:55 用户确认停车更新并保持观察。核实两次停车和录像结束后更新 6 个文件，备份 backup-side-20261213-223955.CkcjE5/，校验表 mode.sha256，暂存 .side-stage.pHrBXQZQ/。本地对板端哈希全部一致。服务 enabled、active，PID 51065，NRestarts=0，复查相机 36.7 fps，观察模式 tx=false。live.log 约 430345 行起，旧录像未改。以下为历史。

- 22:28 在前版 18 项校验通过、连续两次停车、无录像写入后更新 7 项，见第二节。板端目录 ~/vision_assist，备份 backup-mode-20261213-222825.U0H3X2/ 含旧 7 项和新版 mode.sha256，暂存 .mode-stage.uNlUlEij。systemd 参数沿用 22:12 配置，服务 enabled / active，PID 43132，NRestarts=0。观察模式、tx=false、当前异常停车故障 LINE_TIMEOUT，日志停在 421157 行，原 5 趟录像仍在。以下为更新前情况。

- 22:12 切换 ARC2，17 个文件与 ground-arc2.json 共 18 项均在 RDK 运行目录 SHA256 验证通过。备份 ~/vision_assist/backup-arc2-20261213-221219.aQ87XR/ 含原 Atlas 运行文件、主服务、20-atlas.conf 和新版 candidate.sha256。临时目录 .arc2-stage.z9xUDUVv。旧服务主文件不变，/etc/systemd/system/vision-assist.service.d/20-atlas.conf 的运行参数为 --device 0 --serial /dev/ttyS1 --preview-port 8080 --print-stm32 --mode observe --archive /home/sunrise/vision_assist/runs --archive-mb 512 --calibration /home/sunrise/vision_assist/ground-arc2.json。live.log 约 410421 行起。enabled、active，PID 32586，22:14 复查 NRestarts=0，未做整板冷启动。实际 projected=true，calibrated=false，tx=false，无控制帧。完全未改 STM32 板端。

---

## 二、本轮已完成工作与验证结果

### 2026-12-14 22:07 Gemini · 补交仓库内交接文档 `SESSION_CONTEXT.md`（`03680bc`，待推送）

- **原因核查**：先前 `c1e2df7` 仅提交了 5 个代码文件；本轮每轮同步的是项目根目录的 `SESSION_CONTEXT.md`（位于 Git 仓库外），而 `小组仓库_astra/SESSION_CONTEXT.md`（Git 追踪中，要求相对路径）仍停留在 `2026-12-13 12:55`（`4c6c419`）。
- **同步与提交**：按 `小组仓库_astra/Agents.md` 规范将根目录最新交接文档转换为相对路径（已核验无 `/Users/` 残留路径、清理尾随空格、`git diff --cached --check` 通过），写入 `小组仓库_astra/SESSION_CONTEXT.md` 并显式提交为 **`03680bc`**（`astra: 同步更新团队交接文档 SESSION_CONTEXT.md（2026-12-14）`，1 file changed, +568/-20）。
- **推送状态**：本地 `astra` 相对 `origin/astra`（`c1e2df7`）处于 `ahead 1`，因沙箱无法访问本机 GitHub HTTPS 凭据，待用户在 Mac 终端执行 `git -C '.' push origin astra` 推送。

### 2026-12-14 21:55 Gemini · 核验 `astra` 已成功推送至远端 `c1e2df7`

- **远端核验**：执行 `git fetch origin astra`、`git ls-remote --heads origin astra` 与 `git rev-list --left-right --count origin/astra...HEAD`，确认 `origin/astra` 与本地 `HEAD` 均已指向 **`c1e2df744ab71419c53bd36104a729cf23946fb8`**（`astra: 方案 A 松绑软件救援门控、放开双端救援限额并修复低速堵转`），领先/落后为 **`0	0`**。
- **工作区状态**：`git status -sb` 为 `## astra...origin/astra`，仅保留未跟踪目录 `小车最新版_R08-FT/build/` 与 `小车最新版_R08-FT/rdk/__pycache__/`；`小组仓库`（`feat/rdk-vision` `a7ecdf1`）与 `小组仓库_视觉联调`（`feat/r08-ft-vision-uart` `d60f877`）未改动。

### 2026-12-14 21:39 Gemini · `213437` 与 `213554` 定位偏差与掉头未捕获只读复盘

- **取证文件（只读拉取至 `联调/2026-12-14/213554复盘/`）**：`run-20261214-213437-6835f541.jsonl`（417 帧，44.68 s）、`run-20261214-213554-a0d938b2.jsonl`（466 帧，47.44 s）及 `live_tail_6000.log`；并结合 `211141` 完赛全圈及 `rdk/navigation.py`、`ground-arc2.json` 核验。未改动源码、未部署、未烧录、未 commit/push。
- **`213437`（定位漂移致救车方向出错）**：
  - 起跑初段纯循迹（`#41→#54`）即出现系统性失真：`enc_ds=628.4 mm` vs 底图 `530 mm`（偏大 `1.19x`），按默认 `track_mm=147` 算转角 `74.5°` vs 底图 `48.6°`（偏大 `1.53x`）。
  - `#89`（`relock #1`，航向瞬跳 `54.7°`）与 `#110`（`relock #2`，与纯编码器航向差 `41°`）后第 2 障丢线，进 `RESCUE`（`#165`）时 `error=508 mm`、航向失准超 `44°`；RDK 下发 `MAP_TURN(+161.2°)` + 连续 `MAP_DRIVE` 直行近 `900 mm`，于 `#211`（`t=20000 ms`）踩到全黑区域（`m=11111111`）触发 `WHY=GRAY` 刹停，静置至 `44.68 s` `STOP AVOIDANCE / LINE_TIMEOUT`。
- **`213554`（掉头逆行未被捕获，仍以为正向走）**：
  - 起跑初段（`#42→#64`）`enc_ds=808.7 mm` vs 底图 `680 mm`（`1.19x`），`dth@147mm=58.9°` vs 底图 `23.4°`（偏大 `2.52x`）。
  - 第 4 障绕行后（`#262`，`t=26201 ms`）小车真实掉头（融合航向 `+28.8°` vs 赛道正向切线 `-147.3°`，反向 `176°`）并开始沿黑线逆行。
  - **根因**：`rdk/navigation.py:483-496`（`_match_gray()`）在 `follow_hits>=5` 且 `abs(diff)>=0.95 rad` 时不判断逆行，直接触发 `relock #5`（`#262→#263`，80 ms 内坐标瞬移 `550 mm`、航向强行翻转 `164.2°` 掰回 `-135.4°` 正向）；同时 `_advance_route()` 写死 `station` 单调递增，导致小车一路往起点逆行，地图进度却被硬推到终点 `s=776 (route_end=True)`，遇第 5 障进 `RESCUE` 直接报 `UNLOCALIZED`。
- **全圈标定缺口实证（`211141` + `ground-arc2.json`）**：`ground-arc2.json` 未覆盖 `track_mm / counts_per_turn`，全靠代码默认值；`211141` 完赛全圈 `enc` 均程 `10543.9 mm`（赛道 `7762 mm`，`1.358x`）、纯编码器净转角 `-35.4°`（赛道理论 `-176.6°`，偏差超 `140°`），被迫 `relock` 8 次且 `landmarks` 仅 1 次（`213437` 为 0 次）。
- **已向用户提出提升方案与 4 组配合采数项**：① 实测 `1000 mm` 直线标定 `mm/count`；② 实测垫面原地左右各转 `360°` 标定 `track_pivot_mm`；③ 撤障无干扰跑 1 整圈用于拟合 `track_drive_mm` 与底图缩放；④ 采集红点地标帧调准纵向归零（以及软件侧加逆行检测/双方向弯道匹配、或硬件加装陀螺仪的可选方案）。

### 2026-12-14 21:29 Gemini · 经单独确认烧录「方案 A 救援限额放开 + 防堵转」STM32 固件并核验启动

- **烧录目标**：`小组仓库_astra/小车最新版_R08-FT/build/planA-budget-unlock/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（`32976` 字节，`33` 页，`[0x08000000, 0x080080D0)`，保留末尾 `0x0800FC00` 黑匣子页；SHA-256 `841b4b78d55f2fd39a393680a611096615889ff14da8546272c9942a5b3f633d`）。
- **烧录过程与结果**：用户明确回复「确认烧录」后，经 RDK `/dev/ttyUSB0` 执行 `~/stm32-isp/isp.py --receive`（`check` 校验通过后执行 `flash`），识别 `Device ID: 0x0410`（STM32F10xxx Medium-density，Bootloader `0x22`，`57600 8E1`），擦除前 `33` 页，写入并逐页回读校验至 `0x080080d0 (100.00%) Done`，执行 `Starting execution at address 0x08000000... done`（退出码 `0`）。
- **板端启动核验（`2026-12-14 21:29:26 CST`）**：
  - RDK `vision-assist.service` 状态 `active`（`MainPID=32092`，`NRestarts=0`），已加载配套 `navigation.py`（SHA-256 `fbe3c29adcab6b88822a204e49c29c297a02448b2102aaa1b91c4584ad4168c3`）。
  - `~/vision_assist/live.log` 第 `15144` 行收到 STM32 启动横幅 `[STM32] SONAR AVOIDANCE | R08-FT`，随后持续输出 `WAIT ALL_BLACK G=00111010 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`，帧耗 `37.0–55.4 ms`，待机通信正常。
- **Git 状态**：未 `commit` / `push`，所有源码与工作树保持原样。

### 2026-12-14 21:23 Gemini · 复盘最新 3 趟黑匣（`211141/211316/211428`）并放开双端救援限额 + 修复低速堵转

- **最新 3 趟实跑复盘（已拉取至 `联调/2026-12-14/211428复盘/`）**：
  1. `run-20261214-211141-2ebd102b.jsonl`：**四障全过并 `STOP FINISH` 完赛**（37.46 s，`BY=SONAR / SONAR / VISION / VISION`，未触发救援）。
  2. `run-20261214-211316-1d82c899.jsonl`：**第 1 障方案 A 首次实车救车成功交还灰度**（`ms=10962..12287`，`GUIDE=MAP PWM=19,-19` 转回 `GRAY -> VERIFY_EXIT=OK`，`HANDOFF=1`）；第 3 障进入 `RESCUE` 后先转 165° 再直行，至 `ms=31407` 前方超声 `215 mm <= 230` 触发 `GUIDE=HOLD WHY=FRONT`，此时累计转向 `183.6° (471 mm) >= 460` 卡死 `ADJUST`，空等至 10 s `TIME` 停机。
  3. `run-20261214-211428-b4588970.jsonl`（最新一趟，“走两步停了”根因）：第 2 障进 `RESCUE`，`MAP_TURN` 原地左转 ~168° 精准对准赛道（`ang=-0.6°`）；`ms=22057` 起 `MAP_DRIVE` 以 `LOST` 档 `15%`（`[150,150]`）前进约 135 mm 后，因航向微偏 `-7.1°` 被差速减成 **`PWM=[120, 150]`**，低于垫面静摩擦门槛导致车轮完全卡死（`enc=[25447, 30618]` 停滞 3.3 s），触发 **`STOP AVOIDANCE_STALL`**（此时时间与里程预算均尚余 `3.1 s / 331 mm`）。
- **代码改动（未 commit/push，保留所有硬件安全底线）**：
  - `src/obstacle_avoidance.h`：`MAP_LIMIT_MS 10000→30000`、`MAP_LIMIT_MM 700→3000`、`MAP_TURN_MM 600→2400`（约 935°）。
  - `src/obstacle_avoidance.c`：`RESCUE_LIMIT_MS 2000→5000`、`RESCUE_LIMIT_MM 200→500`。
  - `src/control.c`：`REJOIN_RESCUE_PERCENT 22→24`；`gate_search()` 单段限额放宽至 `4000 ms / 600 twice-mm (300 mm) / 310 mm (~120°)`，近障转向降速下限 `15→19%`，原地转向轴向漂移容忍 `±70→±240`（±120 mm）。
  - `src/vision_recovery.c`：`speed_hint` 合法上限 `20→24`。
  - `rdk/navigation.py`（SHA-256 `fbe3c29adcab6b88822a204e49c29c297a02448b2102aaa1b91c4584ad4168c3`）：`Nav.parse()` `n.scan` 上限 `1000→5000`（防止超 1000 丢包），`BUDGET` 解析同步 `30000/5000`、`3000/500`、`2400`，`ADJUST` 放宽至 `n.scan < 2000`；救援速度统一提至 `20%`（近障/调姿底线 `19%`），**兼顾防堵转且向下兼容板上现有 `MAP3.1`（`speed_hint <= 20`）**。
- **部署与验证状态**：
  - **RDK 已热部署生效**：已上传 `navigation.py` 至 `~/vision_assist/navigation.py`（两端 SHA-256 一致，`IMPORT_OK`），重启 `vision-assist.service`（`active`, `MainPID=32092`, `NRestarts=0`），`live.log` 帧耗 34.9–43.4 ms 正常。
  - **STM32 编译状态**：主机端 `sh tests/run.sh` 源码零警告通过编译（`pinout guards`、`auto` PASS；`test_integrated.c:605` 仅因断言旧近障降速 `150/-150` 而未通过）。由于 CubeIDE ARM 工具链路径 `/Applications/STM32CubeIDE.app/...` 不在当前已连接文件夹内，暂无法直接调用 `arm-none-eabi-gcc` 生成 HEX，待用户本机编译或授权目录后再 `isp.py check` 并经单独确认后烧录。

### 2026-12-14 21:08 Gemini · 执行方案 A（仅改 RDK `navigation.py` 松绑软件救援门控并热部署）

- **代码改动（仅 `小组仓库_astra/小车最新版_R08-FT/rdk/navigation.py`，未动 STM32 与其他文件，未 commit/push）**：
  1. `_pivot_clear()`：暂时禁用 `BORDER`、`REAR`、`SWEEP_BLOCKED` 地图/历史封锁，仅保留实时超声防撞（`F < 180` 或 `L/R < 200`）与 `0.12 s` 制动稳定期。
  2. `_permissions()`：暂时禁用 `110 mm` 场边禁直行、`LOST` 置信度封锁及 `weak_travel >= 65 mm` 限额，仅保留与 STM32 `rescue_permitted` 一致的实时三向超声净空判断。
  3. `_map_offset()` & `_plan()`：去掉 `error > 300/410`、`relock_pending`、`seen < 8`、`dist > 450`、场边 `105 mm`、历史障碍射线、`mismatch < 1.65` 硬截断及 `LOST` 盲转限制；扩大选点范围至 `80..900 mm`（`nearest` 放宽至 `900 mm`），并将 `LOW/LOST` 救援速度微调至 `16/15%`（`MEDIUM` 为 `17%`）。
  4. `transmit()`：仅在 `block_reason in ('SETTLE', 'RANGE_WAIT')` 时发送 `MAP_WAIT (0xB0)`，避免对静态无解状态干等 10 秒。
- **离线回放验证（`204655` 真实日志 779 条 NAV2）**：原版 250 条救援授权帧全为 `HOLD/CLEARANCE (BORDER)`；方案 A 下 **250/250 帧全部输出 `MAP_TURN`（`source=0xA0`, `angle=-147.3°..-148.2°`, `speed=17→15`, `offset=-74`）**，朝场内赛道点 `[2580.1, 1393.4]` 原地左转脱困。`py_compile` 与 `git diff --check` 通过。
- **RDK 热部署与验收**：已备份原文件至 `~/vision_assist/backup-planA-20261214/navigation.py`（SHA-256 `ae5806b7...`），同步新版至 `~/vision_assist/navigation.py`（两端 SHA-256 均为 `6d0adcf5fe15129503d3ab13c0f2bccb761d8537eb551a773d0d5c0ddacaca9c`），板端 `import navigation` 通过。已重启 `vision-assist.service`（`active`, `MainPID=28437`, `NRestarts=0`），`live.log` 实测帧耗约 `38.5 ms`、STM32 串口正常接收、无报错。

### 2026-12-14 20:58 Gemini · 救援门控只读盘点与“保留硬件底线、松开软件拦截”方案

- 只读核对 `rdk/navigation.py`（`_pivot_clear`、`_permissions`、`_map_offset`、`_plan`）与 STM32 `src/obstacle_avoidance.c`（`emergency_range`、`rescue_permitted`、`rescue_step`）、`src/vision_recovery.c`。
- 确认 STM32 固件端已独立兜底硬件安全底线（`<= 95 mm` 近障硬停、三向实时超声净空 `F>=180 / LR>=200`、卡轮堵转停机、`130 ms` 通信断线刹停、`10 s / 700 mm / 600 mm` 总限额）；本次 `204655`（`L=CLR, F=251, R=CLR`）STM32 端本身完全放行，全部死锁来自 RDK 侧软件门控（`BORDER / REAR / SWEEP_BLOCKED / UNLOCALIZED / weak_travel`）。
- 已向用户提出分档试改方案（推荐先仅改 RDK `navigation.py` 并热部署验证救车，免重烧 STM32），待用户确认执行档位后动手。

### 2026-12-14 20:51 Gemini · 204655 MAP3.1 跑车只读复盘

- **取证文件（只读 SSH/SCP 拉取）**：已拉取 `run-20261214-204655-cec3a06c.{jsonl,mjpg}`（326 帧，31.12 s）与 `live.log` 末 6000 行（`live_tail_6000.log`，本趟起于第 4258 行 `NAV2 | MAP3.1`、止于第 5998 行 `STOP AVOIDANCE`）至 `联调/2026-12-14/204655复盘/`，并抽取 8 张原帧（重点核对 `frame_163_SCAN_15241ms.jpg`、`frame_189_VERIFY_18241ms.jpg`、`frame_212_RESCUE_21122ms.jpg`）。注意 4261–4302 行黑匣子回放属于上一趟（`20:42:52`，四障完赛 `STOP FINISH`），未与本趟混用。未改源码、未编译、未部署、未烧录、未提交推送。
- **整趟经过**：`mode=live`、`calibrated=True`、`projected=True`。第 1 障（1.36–3.80 s，`BY=SONAR` 右绕）与第 2 障（6.60–10.60 s，`side=1/LOCAL_LINE`、`BY=VISION` 免 `SCAN` 右绕）均 `VERIFY_EXIT=OK` 顺利通过。第 3 障（14.96 s，金色塔在黑线左侧）因 `CHECK_RAW=925/196/265 WHY=NEAR_F` 走完整 `SCAN` 后 `BY=RECHECK SD=1` 右绕；18.24 s（#189）在德黑兰急弯提前触线直接进 `VERIFY`，但因斜穿急弯外漂报 `VERIFY_EXIT=OFFSET EXT=1 BEND=1 LR_MM=73,28 G=00000110` 退回 `PASS`→`REJOIN`，随后在纯白区一路朝下底边与立体骆驼驶出，21.12 s（#212）进 `AVOID=RESCUE` 刹停（面朝骆驼 `F=251 mm`，视野无黑线），空等满 10 s 报 `RESCUE_EXIT=TIME / LINE_TIMEOUT` 停机（`USED=0 HANDOFF=0`）。
- **10 s 原地零动作根因（`rdk/navigation.py`）**：救援全程 86 帧位姿静止在 `[2749.4, 1765.5, 33.0°]`（`MEDIUM`，`error=194 mm`）。`_pivot_clear()`（第 962–963 行）计算 `2000 - 1765.5 = 234.5 mm < radius(166.4) + 32 + min(194, 200) = 392.4 mm`，判定 `pivot_denial='BORDER'`，把 `turn_l/turn_r` 全部封死；`_map_offset()` 拒绝所有需原地转向的回线目标并返回 `map_reason='CLEARANCE'`；`_plan()` 也跳过 `ADJUST`；RDK 每帧下发 `MAP_WAIT (0xB0)`（STM32 记录 `GUIDE=HOLD WHY=WAIT`），把救援窗口从 2 s 拉满到 10 s 却全程无任何动作输出。
- **待统一修改的备选方向（暂未实施）**：① `_pivot_clear()` 拆分“朝边界外转”与“背离边界向场内转”或降低边界判定中 `error` 叠加权重，避免贴近底边时把回场内转向一并锁死；② 当 `block_reason='CLEARANCE'` 为静止死锁态（非等待重定位）时不再发 `MAP_WAIT (0xB0)` 续命至 10 s；③ 复核第 3 障急弯处 `PASS` 提前入 `VERIFY` 的斜穿/外漂及 `REJOIN` 向外逃逸路径。

### 2026-12-14 20:37 Codex · MAP3.1 上车

- 用户明确确认烧录和配套更新。核对现场准备、下载线、两端 ISP 哈希、固件、标定与录像空闲。RDK 备份和同步完成，sha256sum -c、模块导入、校准、HTTP map.js 哈希及服务自启通过。python3 -B 联调/RDK烧录/isp.py check 通过。首次 flash 握手 Failed to init device，未擦写。
- 用户重新进下载模式后 0x01 NACK。单字节 FF 同步后 02 FD 返回 7901041079，01 FE 返回 7922000079。未再发初始化字节，板端 flock 锁内用 isp.image 和完整 SHA256 核对 313db3c7 开头的 R08-MAP3.1.hex，stm32flash -c 先确认 ID 0x0410，再 -c -e 33 -f -w 临时bin -v -g 0x0，57600 8E1，32960 字节，0x080080C0 回读 100% Done，启动 done，退出码 0。未擦末页。live.log 实见 NAV2 | MAP3.1，WAIT ALL_BLACK G=00101110，FAULT=-，ENC=0,0，三路 NO_ECHO。服务 PID 21446，NRestarts=0，相机 healthy 约 12.07 fps，live，标定已加载。待机无 NAV2 运动包，未验证反向通信和带载执行。

### 2026-12-14 20:32 Codex · MAP3.1 双端实现、回放与离线交付

- 工作目录 小组仓库_astra/小车最新版_R08-FT。build.py、src/motor_stm32.h、tests/run.sh 已恢复 340 上限。src/control.c 恢复 28/34/20、急弯 28、Kp 0.20、Kd 0.002。成功交还后 250 mm 及末段限 22%，急弯与探线服从限速。正常终点也要求四障或原 18 秒长里程门槛。单次全白前探仍 3 秒，未连续稳定跟线 500 ms 就再次丢线时，累计全白探线 900 ms 求援。初试 1800 ms 在第二趟已错过可信定位，回放后改为 900 ms，待实测。
- src/obstacle_avoidance.c/.h 在大角度内收触线时先刹 35 ms、15.5% 缓进、可信横穿缩至 54 mm，限制过早反向回找。斜穿后失线、连续失败或失败后继续外偏可提前求援。单纯偏离原航向会误伤 90° 左弯，已加入失败前提并通过原仿真。配合 src/control.c、vision_recovery.c/.h、vision_uart.h 实现分方向复测、0xB0 两帧等待预约、10 秒/700 mm/累计绝对轮差 600 mm 总限额、单段 2 秒/120 mm/约 60° 及制动重收。灰度验线重试不重置总额。≤95 mm 近障硬停，其他硬故障与通信制动保留。
- rdk/navigation.py、uart_proto.py 增加本次地图侧别复核、前探预规划、回波和轨迹净空、改选目标和小角度调姿、四档定位权限及静止重定位。观察不发包，辅助拔相机仍可用可信地图。无后向测距，低可信与失效合计约 65 mm，失效需近期可信先验和健康相机才允许小转。src/telemetry.c、blackbox.c、rdk/map.js、mjpeg_server.py 增加 BUDGET、拒绝原因、规划和实际动作、中文状态、录像 JSONL 与片内最后 16 字节停机摘要。更新 README.md、rdk/README.md、rdk/ATLAS.md。
- tests/test_integrated.c、test_blackbox.c、test_rejoin.c、test_navigation.py 增加回归。sh tests/run.sh --arm 通过 9 组主机、引脚和两种 ARM 配置。/opt/miniconda3/bin/python3 -B -m unittest tests/test_navigation.py tests/test_ribbon.py tests/test_dashboard.py tests/test_analyze_rescue.py tests/test_camera_link.py 共 50 项通过（本地 HTTP 端口经批准）。node --check rdk/map.js、git diff --check、本机 Chrome tests/preview_dashboard.py、补丁反向检查、包内 SHA256SUMS 与 ZIP CRC 通过。
- tests/replay_map31.py 重算三趟。19:51:25 授权后录像+NAV2 连续右转目标 112/114/116°，独立 C 注入 192 mm 禁前进、可低速原地调姿，160 mm 制动可恢复。19:51:46 第二障后历史样本送控制代码，约 18225 ms 授权，峰值 340，补全黑不误判，代入授权后高可信右转 32/40/48°。19:46:05 第四障 CHECK 连续四帧判右，前三次来自本次地图。tests/replay_route.py 重算 497 帧在线录像均保留历史，131 帧非 FIX。以上均为离线重放，无法证明实车成功。
- python3 build_r08.py 使用 CubeIDE GNU ARM 工具链输出 build/map31-candidate 与 build/map31-recheck，两份 HEX 字节一致。联调/RDK烧录/isp.py 的 image() 仅离线验算，32960 字节，33 页，结束地址 0x080080C0（不含），保留 0x0800FC00。R08-MAP3.1.hex SHA256 313db3c795d889a8147f7fb1f332f4959c9069778ec515aef1d1653ef641508a。交付目录含 16 项 vision_assist、补丁及脚本、预览、复盘和验收说明。ZIP SHA256 48d2b791ad19cc24e8744b21a41969037819c522564215dcf5289a76125a266a。

### 2026-12-14 19:59 Codex · 19:51 两趟诊断及分段提速对照

- 只读 SSH、scp/tar 拉取 195125、195146 的 jsonl 与 mjpg、195010 jsonl、live.log 到 联调/2026-12-14/1951复盘/，提取原帧，新增 两趟诊断.md、compare.py、对照统计.txt。执行 /opt/miniconda3/bin/python3 -B 联调/2026-12-14/1951复盘/compare.py，解析 25 Hz NAV2 并核查连续性，七趟图像索引交叉核对。未改仓库源码、编译、部署、烧录、提交或推送。
- 195125 首障右绕后 ALIGN 真实触线扫过中心，未进 VERIFY。黑匣子 11040→11170 ms，授权 3 包，RDK live FIX HOLD/CLEARANCE。前方 308 mm 不足原地转向，最后片内 F=192 mm、RESCUE_EXIT=CLEARANCE。未达提速段。
- 195146 第二障回线约 59 mm 时已 330/0，急弯跳过 220 限速，后反向 0/330，峰值 420。四次普通探线均不足 3 秒，412 包 allowed=active=0，第三障附近 16.4 秒灰度全黑 STOP FINISH。终点普通分支没有末段强约束。提速前 230749/230906 第二障后 4 秒灰度全白 0.20/0.12 秒，MAP3 194605/195010/195146 为 1.36/1.84/2.08 秒。优先可疑的是速度及增益一起提高、过早恢复大转向，非严格同场对照。


### 2026-12-14 19:50 Codex · 19:46:05 末障同侧绕复盘

- 只读 SSH、/telemetry、scp 拉取 run-20261214-194605-c8698741.jsonl、mjpg 及 live.log 至 联调/2026-12-14/194605复盘/，提取原始 JPG，新增 末障选边.md。380 条图像索引，956 条 NAV2。四障 SD=1，BY 依次 VISION、VISION、SONAR、SCAN，四次 VERIFY_EXIT=OK，STOP FINISH，末帧 run_ms 38203。未修改运行程序或源码，未重启、编译、烧录、提交或推送。
- 第四障 26.123 秒 CHECK 前方 160 mm，地图已右侧 2 票，26.243 秒 3 票。26.283 秒 SCAN，28.083 秒地图右侧 8 票 +48.3 mm。CHECK/SCAN 采样 side_hint=0，日志 6307 行 BY=SCAN LF/RF=153/163 SD=1。用原 NAV2 加降采样视觉重算，双票约 44/32 mm、间隔约 481 ms，不满足双票限制。精确拒绝子因未记录。建议仅本次超声已确认的同目标、近期可靠地图共识补局部建议，回正复核，保留异侧净空和无视觉回退，待统一修改。

### 2026-12-14 19:42 Codex · 用户现场重新进入下载模式后 MAP3 烧录成功

- 用户回复「好了」，复核两端 ISP 脚本、HEX 哈希及 ttyUSB0 空闲，未单独 probe。执行 python3 -B 联调/RDK烧录/isp.py flash 联调/2026-12-14/MAP3/R08-MAP3.hex，SHA-256 ab222a09fe76d4d5612094e9440961da7f358ad6e9e48f03836340155f8d90b6。stm32flash 0.5，57600 8E1，ID 0x0410，Bootloader 0x22，前 31 页，30852 字节，回读至 0x08007884 (100.00%) Done，0x08000000 启动 done，退出码 0，未擦写末页黑匣子。
- 19:41:49–50 RDK live.log 收到 SONAR AVOIDANCE | R08-FT | NAV2 | MAP3。/telemetry 两次读取 WAIT ALL_BLACK G=00110110、FAULT=-、ENC=0,0，三路 NO_ECHO。服务 enabled/active PID 4483、NRestarts=0，live、calibrated=true，相机 26.78–27.22 fps，录像空闲。核对 src/telemetry.c 与 rdk/navigation.py，DRIVING 才有周期 NAV2，RDK 收到 NAV2 才响应，故 WAIT 时 NO_NAV、tx=false、VIS=TIMEOUT(rx=0,bad=0) 符合逻辑。仅证实 STM32 到 RDK 待机日志，未验证反向收包、实际电机输出和实跑。三工作树状态见第一节，本轮只更新根交接文档，未改源码、提交或推送。

### 2026-12-14 19:40 Codex · RDK 更新完成，STM32 首次握手失败

- 本轮未改源码，未提交、推送。用户明确确认烧录并更新 RDK。SSH 已恢复，核实没有录像写入，旧遥测 WAIT 已过期。`~/map3-20261214.KDE83Z/` 内 `previous-files.tgz` 为约 175 MB 的程序、标定、runs 备份（tar 列出 111 项），`previous-code/` 为旧程序，`previous-unit.txt` 为 systemd 配置。勿用 `previous.tgz` 空包。板端候选 ZIP 及解包清单全部通过，模块导入和标定加载通过。停止服务后覆盖 16 个运行文件，`sha256sum -c` 全部通过，再启动原服务，`/` 与 `/map.js` 实际 HTTP 响应哈希与文件一致。19:39 复查相机约 26.94 fps、calibrated=true、strategy 仅 map、NO_NAV、tx=false，未做整板冷启动。
- `联调/RDK烧录/isp.py` 两端哈希相同。`check` 通过，`flash` 目标 `联调/2026-12-14/MAP3/R08-MAP3.hex`，两端 SHA256 `ab222a09fe76d4d5612094e9440961da7f358ad6e9e48f03836340155f8d90b6`。RDK ttyUSB0、57600 8E1，stm32flash 0.5 返回 Failed to init device，未读到芯片 ID，未执行擦除、写入或启动。事后 USB 下载线仍在，fuser 无占用、ISP_FREE。仅凭下载线在线无法确认主控供电和下载模式，待现场重新进入。

### 2026-12-14 19:24 Codex · MAP3 本地完成，待用户单独确认上车

- 工作目录 `小组仓库_astra/小车最新版_R08-FT`。改 `rdk/navigation.py`、`uart_proto.py`、`vision_pipeline.py`、`mjpeg_server.py`、`map.js`、`dashboard.html`，更新工程 README、`rdk/ATLAS.md`、`rdk/README.md`。NAV2 接受 PWM ±420，丢包按累计编码器续算，时间间隔自适应灰度校正、弯道匹配与重锁。历史实线、低置信虚线、断联冻结，过界时保留路径。串口约 25 Hz 独立决策，抑制积压和旧相机帧。网页显示局部判侧、选边来源、建议与实际执行、重试。灰度和图像保留为观测，LIVE、MEM、SWEEP、SPIN 不再发动作。
- STM32 改 `src/control.c`、`obstacle_avoidance.c/h`、`vision_uart.h`、`vision_recovery.c/h`、`telemetry.c`、`blackbox.c`。SIDE 0x80，MAP_DRIVE 0x90，MAP_TURN 0xA0，跨协议拒绝。新帧两次、130 ms 有效。CHECK 停车复测，视觉可靠且通道有空间时直转。仅接近历史且回波消失时先扫描复核，修正早退路径沿用上次轮差的错误。235154 第四障左摆编码器估计约 148°，目标 48°，真实角度待测。`TURN_RAW SD=-1/1 BY=VISION/RECHECK/SONAR/SCAN`。底层手段耗尽且全白才交 MAP，按进度与净空比较目标，转向检查近期经过的后方轨迹。首触制动、灰度验线、软失败不重置窗口。收到有效 MAP 后全窗 8 秒、轮均绝对里程 700 mm、累计定向轮差 600 mm，单次角度限 166°。未获 MAP 绕后仍为 2 秒/200 mm。普通丢线不计绕障。
- 测试新增 `tests/replay_map3.py`，改 `tests/replay_route.py`、`test_camera_link.py`、`test_dashboard.py`、`test_integrated.c`、`test_navigation.py`、`test_obstacle_avoidance.c`。`sh tests/run.sh --arm` 引脚保护、9 组主机、双 Cortex-M3 配置通过。`/opt/miniconda3/bin/python3 -B -m unittest tests/test_navigation.py tests/test_ribbon.py tests/test_dashboard.py tests/test_analyze_rescue.py tests/test_camera_link.py` 45 项通过，含模拟 UART、Python 与 C 往返和受控灰度失败后重新交接。`node --check rdk/map.js`、`git diff --check`、`tests/preview_dashboard.py` 本机 Chrome 五种模拟画面和模式切换通过。包内程序导入及标定加载通过。
- `python3 build_r08.py --toolchain <CubeIDE 14.3 工具 bin> --output-dir build/map3-candidate`，另编 `build/map3-verify` 逐字节相同。ISP `image()` 本地验证 HEX，SHA-256 `ab222a09fe76d4d5612094e9440961da7f358ad6e9e48f03836340155f8d90b6`，30852 字节，`[0x08000000,0x08007884)`，31 页，未触及 `0x0800FC00` 黑匣子。交付 ZIP 21 项，SHA-256 `f43dc3d0948d85eeaed8729513e766377655222324836171662fa70f9478b0c3`，包内容校验通过。包内 HEX 为 `R08-MAP3.hex`，配套 `vision_assist/`、标定和验收说明。
- `tests/replay_map3.py --calibration ../../联调/2026-12-13/相机标定/ground-arc2.json ../../联调/2026-12-13/*复盘/*jsonl` 汇总见 `联调/2026-12-14/MAP3/replay.jsonl`。11 趟中 5 趟有授权，233430 与 234301 用首帧记录位姿补缺失起点，建议左转。235154 建议前进纠偏，第四障判左可延续复核，二三障依旧走超声。230645 净空不足，231017 位置距进度附近中心线约 719 mm，均未发动作。旧降采样记录仅能开环重算。`tests/replay_route.py` 复盘 215702 目录的 998 包、330 帧，每帧有历史，148 帧未达到融合定位标准，重锁 10 次，末段仍有越界推算。结果见 `route.txt`，未测地面绝对精度。

### 2026-12-14 18:41 Codex · 用户已授权直接实施，开工前任务清单

1. 保留 astra 五项提速改动。修复 NAV2 PWM 420 接收、短断续定位与重新锚定，历史实线、推算虚线、断联冻结。核查旧录像。
2. RDK 局部赛道判侧与地图解耦，提供新鲜、同一障碍的独立判侧信号。STM32 保留超声确认与净空保护，可靠判侧直接异侧转出，漏检/观察/断连按原纯超声策略。
3. MAP 独占主动救援，摄像头可选，底层授权后定向转弯、接近、触线刹车、灰度验线并交还，软失败在统一时间和里程预算内重试。保留故障、终点和通信保护。
4. 更新看板、日志和协议说明，验证双端兼容、双模式与有无相机、C/Python/JS、双 ARM 构建及容量。记录离线结果与待实车项目，未经另行确认不烧录、不推送。


### 2026-12-14 18:39 Codex · 规划视觉判侧后免摇头

- 只读复核 `小组仓库_astra/小车最新版_R08-FT/src/obstacle_avoidance.c` 第 559–648、975–1156 行。现版 CHECK 可以直接转出，难以选边时 SCAN 约左 48°、右 48°、回正，兼顾测空间、复核误触发和灰度提示。接近记忆触发后失去当前回波也可能扫描。
- 主规划页已更新并回读至序号 8，旧说明页序号 0。拟在 CHECK 原有选边前使用本次可靠的视觉判侧，绕行侧有空间则直接 TURN_OUT，日志验证没有 SCAN。保留停车采样、超声确认与防撞，视觉缺失或失效时原样回退，不能拿历史标记单独触发。下一步整理实施、回归及实车验收顺序。
- 本轮三工作树 `git status -sb` 和 `git log -1` 与第一节相符，跟踪引用无领先或落后，未联网复核远端。只更新规划页和根交接文档，未改源码、测试、编译、提交、推送、连接或部署 RDK、烧录 STM32。实车耗时与选边改善均待验证，当前无需硬件操作。


### 2026-12-14 18:32 用户澄清避障分工（Codex）

- 规划页已更正，移除上一轮把超声左右与视觉判侧视为并行投票的二选一问题。超声未确认时不触发。确认后视觉有可靠左右结果就左障右绕、右障左绕，视觉不可用或没看到直接沿用原有纯超声策略，不等相机。既有近障保护独立保留。验收应覆盖视觉误标、漏检、拔相机、左右障碍及摇头后的同一目标。
- 已核对三工作树 `git status -sb`、`git log -1` 与第一节一致，未重查远端，未改源码、编译、测试、连接或同步 RDK、烧录、提交或推送。仍在规划，未获实施授权，无需现场动作。后续可梳理实施与验收，烧录仍需单独确认。


### 2026-12-14 18:27 确认局部判侧独立于全局定位（Codex）

- 已写入规划页，仅本次遇障有效。单视觉不触发，单超声、判侧不明确或证据过期时仍用底层逻辑。未实施。只读核对 `src/obstacle_avoidance.c`，`FREE_SIDE_MM` 现为 250 mm，直接选择与扫描后选择两处在仅一侧通过时均选该侧。待确认视觉持续确认左障而右侧复测仍受阻时，停机还是允许底层改绕左侧。
- `git status -sb`、`git log -1` 三树同第一节，未另查远端。未改源码、编译、测试、连接或同步 RDK、烧录、提交、推送。当前无需现场操作。后续验证需覆盖全局失准、摇头后遮挡、同一障碍判侧稳定性及建议侧受阻。


### 2026-12-14 18:24 确认网页模式与摄像头分开（Codex）

- 已更新规划页。观察模式下 RDK 只估算、记录、展示，辅助模式无相机仍可依靠编码器、灰度与地图在底层授权和定位可信时救援。无相机时禁用视觉判侧，沿用原超声避障。现版程序未改，拔摄像头仍不发 MAP。未来核验两个模式各自有无摄像头的四种组合，插拔不得重置重试额度或沿用陈旧判侧。
- 只读查看 `rdk/navigation.py`。`_line_contact()` 利用局部黑线和障碍物底点判断左右，`_obstacle()` 先要求全局定位有效。下一项请用户决定全局失准时是否允许本次超声匹配且连续稳定的局部判侧仅辅助选边。此项不会放宽 MAP 控制条件。
- `git status -sb` 和 `git log -1` 核对三树同第一节，未另查远端、未改源码、测试、编译、连接或同步 RDK、烧录、提交或推送。仍在规划，当前无现场操作要求。


### 2026-12-14 18:22 确认 MAP 持续重试（Codex）

- 已将用户选择写入规划页。转向、靠近、验线、重新规划共用同一轮时间和里程。短暂丢线或疑似图案导致验线失败后刹停复核，满足条件可再次尝试，直到交还灰度、任一额度耗尽或安全条件不允许。具体限值尚未定。上一轮的仅重试一次提议已被取代。
- 只读核对 `rdk/vision_pipeline.py` 无相机分支，当前断开相机停止发送引导，保留遥测和日志。下一步确认赛前拔相机是否继续作为纯底层对照，以及局部判侧与异侧受阻策略。无需现场操作，仍在规划阶段。
- `git status -sb`、`git log -1` 三树与第一节相同，未重新查远端。无代码、编译、测试、板端连接、部署、烧录、提交或推送。


### 2026-12-14 18:21 用户确认保留地图定向转向（Codex）

- 规划页已记录选择。若前方无合适接入点且定位、目标、转动空间可信，底层授权后可低速转到计算方向，停转复核再向前。与已取消的盲扫分开处理。没有授权开始实施。
- 只读复核 `src/obstacle_avoidance.c` 的 `reject_verify()` 及 `src/control.c` 的 `gate_search()`。现有救援验线失败会停车，地图指令当前不支持原地转向。建议区分短暂断线与近障、断联、编码器等异常，只在前者且条件满足时用剩余额度重试一次，未决。
- `git status -sb`、`git log -1` 三树仍同第一节，未另查远端，未修改代码、测试、编译、同步或重启 RDK、烧录、提交、推送。当前无现场操作要求。后续实车需核实转角、打滑与车身转动空间，三向超声未覆盖完整后方。


### 2026-12-14 18:02 改为只规划 MAP 主动救援（Codex）

- 只读复核 RDK 与 STM32 源码。当前 MAP 只在窗口第 0.3–0.8 s 可选，受强线、记忆冲突、相机循环、重锁及定位约束。摄像头断开时只收日志，地图引导无法发送。底层 MAP 只支持正向差速，默认救援 2 s / 200 mm，验线失败即停。单删四级无法实现持续地图回线。
- 用 Python 读取历史归档估计位姿并按当前 `course.json` 与 `_map_offset` 几何规则复算。233430 的 17 帧 UNLOCALIZED 中，固定目标在车后 256–263 mm，航向差约 117–118°。235154 同类 17 帧的候选点距离约 317–318 mm，超过 315 mm 限制。仅为旧位姿的几何推演，不能证明真实车位、最终停车原因或最新固件效果。
- 规划建议先修 PWM 兼容和断帧恢复，再按赛段与绕障前位姿推算，目标可达后持续引导，灰度验证交还。显示历史与推算轨迹分离。定向对正待用户选择，不恢复盲扫。已更新规划页及本交接。`git status -sb`、`git log -1` 核对三树与第一节相同，未另查远端，未改源码、测试、编译、连接或部署 RDK、烧录、提交、推送。


### 2026-12-14 17:17 五级救援现状说明（Codex）

- 已核对 `build_r08.py`、`rdk/navigation.py`、`rdk/vision_pipeline.py`、`src/control.c`、`src/vision_recovery.c` 和 `src/obstacle_avoidance.c`。详见[当前五级视觉救援如何工作](https://chatgpt.com/space/page_038dfd78826c819185154eaf73810131)。五种逐帧择优，普通丢线先 40 ms 确认和 3 s 探线，绕障回线失败转 RESCUE。常规救援 2 s / 净前进 200 mm，实际转扫后时间上限延至共 11 s。开始建议扫描后不再用 MEM/MAP/远线，已标定时 LIVE 需全局匹配（误差估计 ≤260 mm）。允许转扫不等于扫到就可引导。扩展搜索 `search.acquired` 可因触黑锁住续扫，救援 `reject_verify` 直接停机，通信中断也可能锁住当前窗口。
- Python 只读汇总本地 15 份含 `hands` 的历史 JSONL，只有 `234301` 的 `used=8`，起跑后 15.16 s 见 SWEEP、PWM `[190,-190]`，后续 HOLD，最终 STOP AVOIDANCE。无 `hands>0`，不据此推断最新版实车成功率。无新板端数据，未动硬件或改源码，未编译、测试、烧录、提交、推送。三树 `git status -sb` 和 `git log -1` 仍同第一节，未另查远端。下一步等待用户判断，暂不实施。


### 2026-12-14 17:10 视觉救援、连续定位与避障选边规划（Codex）

- 已阅读用户提供的旧复盘及交接记录。旧版 `233430` 的 260 mm 限制、`235154` 的重锁拦截已有后续修改。离线能输出 SWEEP 不等于实车完成回线。需按版本区分授权、建议、执行、退出与灰度接管。
- 用户希望看板不断轨并提升定位精度。拟分开处理历史轨迹、推算位置与控制可信度。用户提出仅超声触发避障，只有相机看到不触发，仅超声看到时保留原逻辑，两者确认同一障碍且记忆判侧稳定时由 RDK 指导异侧。待核实判侧是否有独立视觉证据和锁定时机。上述均在讨论中。
- 只读研究初报（下轮复核并写入规划页）　提速后 PWM 可达 420，`rdk/navigation.py:64–70` 仍按 340 限制，可能触发 `_jump()` 清锚，暂无提速后原始串口实证。`rdk/map.js` 失准时跳过历史轨迹。检查 `search.acquired` 假触线后无法续扫、扫中地图匹配依赖、短时断流。旧 `235154` 30.709 s 看板偏左，33.069 s 底层左转，建议保留本次相遇的短期证据，避免要求转向当帧仍同时看见。
- 本轮 `git status -sb`、`git log -1` 确认三树 HEAD、跟踪状态与未提交项同第一节，未重查远端。未编译、测试、连接或同步 RDK，未改代码、烧录、提交、推送。


### 2026-12-14 15:04 中断后复核（Codex）

- 核对三个工作树、远端分支及 `109e6aa`、`d9d3aea` 的文件差异。现有救援顺序为 `LIVE → MEM → MAP → SWEEP → SPIN`，有标定、授权、时间及净空等条件，网页区分建议与实际控制。异常停车后录像结束可切模式，复位后恢复。下文旧版计划和未部署状态仅作历史参考。
- 在 `小组仓库_astra/小车最新版_R08-FT` 复跑 `git diff --check`、`node --check rdk/map.js`、`sh tests/run.sh --arm` 通过（引脚保护、9 组 C 测试、两种 Cortex-M3 目标编译）。`/opt/miniconda3/bin/python3 -B -m unittest tests/test_navigation.py tests/test_ribbon.py tests/test_dashboard.py tests/test_analyze_rescue.py tests/test_camera_link.py` 首轮两项 HTTP 测试受沙箱端口绑定限制，获准重跑 39 项全部通过。用 `build_r08.py --toolchain <CubeIDE GNU 14.3 tools/bin> --output-dir <临时目录>` 独立重编，与原 `build/speed-boost-candidate/` HEX 逐字节一致，行校验通过，连续 30464 B，范围 `[0x08000000,0x08007700)`。未读取芯片。
- 复核 `联调/` 内有 `hands` 字段的 15 份不同趟次 JSONL，均为 12 月 13 日，`hands` 最大值均为 0。仅 `234301` 记录了 `used=8`，第 168 帧（从 0 编号）`ms=20579`、`source=SWEEP`、`pwm=[190,-190]`，随后回到 HOLD，最终 `STOP AVOIDANCE`。`used` 是累计位标记，不能视作持续控制。最近 `235154` 无实际引导。以上记录早于 00:00 进一步放宽扫描条件和 00:56 提速烧录，不能代替新版实测。

### 00:35 分段提速（第 2–3、3–4 障间及末障后弯道）（Antigravity）

- **改动文件**：[control.c](小车最新版_R08-FT/src/control.c)、[motor_stm32.h](小车最新版_R08-FT/src/motor_stm32.h#L12-L14)、[build.py](小车最新版_R08-FT/build.py#L95)、[run.sh](小车最新版_R08-FT/tests/run.sh#L6)、[test_integrated.c](小车最新版_R08-FT/tests/test_integrated.c)。
- **分段策略（基于 `230749` / `230906` 实跑数据：`byp=4` 末段均程 `1828 / 1893 mm`）**：
  - `completed_bypasses < 2`：维持 `28%` 基准 / `34%` 上限 / `20%` 弯道底速 / `28%` 急弯（`kp=0.20, kd=0.002`），保留起跑至前两障稳定性。
  - `completed_bypasses == 2, 3`（第 2–3 与 3–4 障间）：通过 `apply_track_profile()` 与 `corner_outer_percent()` 提至 `34%` 基准 / `42%` 上限（`MOTOR_PWM_LIMIT=420`）/ `26%` 弯道底速 / `33%` 急弯（`kp=0.24, kd=0.003`）；一旦 `post_bypass` 或超声进入 `APPROACH_MM (550 mm)` / `SIDE_SLOW_MM (300 mm)` 仍自动被 `track_limit=220` 压回 `22%` 准备避障。
  - `completed_bypasses >= 4`（末障后大弯道）：提至 `34%` 基准 / `42%` 上限 / `28%` 弯道底速 / `34%` 急弯；`finish_ready` 仍在 `FINISH_FINAL_GUARD_MS (1000 ms)` 正常武装以防短赛道漏停，但不再提前限速 `220`，仅在末障后已行进 `FINISH_FINAL_BOOST_MM (1350 mm)`（`final_slowdown`）或少障兜底 `long_approach` 时才降回 `FINISH_APPROACH_PWM (220)` 稳停终点线。
- **验证与构建**：`sh tests/run.sh --arm`（含更新的 `final_approach` 与新增 `test_mid_course_and_final_curve_boost`）、39 项 Python 单测、`git diff --check` 全部通过；`build_r08.py --output-dir build/speed-boost-candidate` 生成 HEX（`30464` 字节、SHA-256 `4034a7c88c9d2bf92fdcb22b477b3ca6462184de6a733b165f4caff8120578de`）。
- **00:56 实际烧录验收（Gemini）**：核实 `isp.lock` 空闲且用户完成 `BOOT0 + RESET` 后，经 RDK `/dev/ttyUSB0` 调用 `~/stm32-isp/isp.py --receive`（`stm32flash 0.5`，`57600 8E1`）识别 `Device ID: 0x0410`（Bootloader `0x22`），擦除前 `30` 页、写入 `30464` 字节并回读校验 `0x08007700 (100.00%) Done`，自 `0x08000000` 启动完成（退出码 `0`）；未改动源码与 Git 状态。

### 00:14 提交并推送 `d9d3aea` 至 `origin/astra`（Antigravity）

- 在 `小组仓库_astra`（`astra` 分支）显式暂存 `rdk/navigation.py` 与 `tests/test_navigation.py`，生成提交 `d9d3aea`（日志：`astra: 无视觉效果不错，加视觉后存在异常停车和救车失败症状（放开 SWEEP/SPIN 限制与异常停车模式切换）`），连同此前本地提交 `109e6aa` 一起推送至 `https://github.com/R0715/-project.git` `origin/astra`（`928ed6e..d9d3aea`）。工作区无多余暂存或清理，本地 `build/` 与 `rdk/__pycache__/` 保留。

### 00:07 异常停车后允许网页切换观察/视觉模式（Antigravity）

- **代码改动**：
  - [navigation.py](小车最新版_R08-FT/rdk/navigation.py#L255-L266)：`switch_status()` 移除 `elif self.fault_stop:` 拦截，并将 `idle_at` 时效检查限缩为 `not self.fault_stop and not 0 <= time.monotonic()-self.idle_at <= 1.1`（使 `arc2-quiet` 异常停车静默久置后仍保持可切模式；`recording=True` 与运行中锁定保持不变，`transmit()` 因 `self.finished=True` 仍禁止发控制帧，待 STM32 复位后按新模式运行）。
  - [test_navigation.py](小车最新版_R08-FT/tests/test_navigation.py#L141-L157)：更新 `test_silent_until_reset`，验证异常停车后录像结束即可切回 `observe` / `live`、期间 `transmit` 保持静默、日志仍暂停至 `RESET` 且复位后保留切换后的模式。
- **验证与部署**：`/opt/miniconda3/bin/python3 -B -m unittest tests/test_navigation.py tests/test_ribbon.py tests/test_dashboard.py tests/test_analyze_rescue.py tests/test_camera_link.py -v` 39 项全部 `OK`；`git diff --check`、`node --check rdk/map.js` 通过；已部署至 RDK（PID `96888`，SHA-256 `41cfc673...`）。

### 00:00 修改前提交 `109e6aa`，保持视觉标注不变并松开 `SWEEP/SPIN` 限制（Antigravity）

- **Git 提交**：按要求修改前先在 `小组仓库_astra` 提交 `109e6aa`（`astra: 优化扫描回波保留与避障探线恢复，升级视觉救援策略与判侧看板`，14 个文件 `+836/-112`，本地提交未推送）。
- **代码改动（未动 `rdk/vision_pipeline.py`）**：
  - [navigation.py](小车最新版_R08-FT/rdk/navigation.py)：
    1. `_room_reason()` 仅保留 `verified_on_mat` 校验、`route_end` 与实时三向超声 `min(ranges) >= 330 mm` 净空门槛；只有当位姿本身可信（`self._localized(320.) and not self.relock_pending`）时，才叠加检查场边留白、障碍排除半径与车后历史净空，不再在灰度重锁或误差漂移后卡死安全的原地 `SWEEP`/`SPIN`。
    2. 当 `MEM`（`bearing is None`）与 `MAP`（`not cal_ok or offset is None`）均不可用时，`SWEEP` 延时由 `0.85 s` 缩至 `0.45 s`、`SPIN` 由 `1.45 s` 缩至 `1.15 s`，在 STM32 `2 s` 空等超时前更早转动寻线。
  - [test_navigation.py](小车最新版_R08-FT/tests/test_navigation.py#L456-L476)：更新 `test_sweep_and_spin_unlock_when_error_exceeds_260`，覆盖 `relock_pending=True` + `clear` 清空 + 大误差下的 `SWEEP/SPIN` 解锁，以及 `dist=200 (CLEARANCE)` 与 `route_end=True (UNLOCALIZED)` 保护。
- **验证与部署**：`/opt/miniconda3/bin/python3 -B -m unittest tests/test_navigation.py tests/test_ribbon.py tests/test_dashboard.py tests/test_analyze_rescue.py tests/test_camera_link.py -v`（39 项全部 `OK`）、`git diff --check`、`node --check rdk/map.js` 全部通过；离线回放 `235154` 第 299–315 帧自 `dt=0.52 s` 起即稳定输出 `SWEEP (100 / -100)`；已同步部署至 RDK（PID `93836`，SHA-256 `96a3b24a...`）。

### 23:54 `235154` 跑车复盘与系统“阻止救车”根因汇总（Antigravity 只读诊断）

- **取证文件**：已从 RDK 拉取 `run-20261213-233656-4afe9f91.jsonl`、`run-20261213-234301-be9458c9.jsonl`、`run-20261213-235154-83d221fa.{jsonl,mjpg}` 至 `联调/2026-12-13/2351复盘/`，抽取 [frame_301.jpg](../联调/2026-12-13/2351复盘/frame_301.jpg)、[frame_305.jpg](../联调/2026-12-13/2351复盘/frame_305.jpg)、[frame_310.jpg](../联调/2026-12-13/2351复盘/frame_310.jpg)。
- **`234301` 对比**：第 167–171 帧曾短暂激活 `SWEEP (used=8)`，随后因视觉视野中检测到黄色障碍框 `obs!=0` 中断。
- **`235154` 整整 17 帧 `RESCUE (allow=True)` 零引导（`used=0`）的双重根因**：
  1. **`relock_pending=True`（`relock=5`）锁死 `MAP / SWEEP / SPIN`**：虽 `error=230` 且三路超声全空（`ranges=[65535, 65535, 65535]`），因之前第 5 次灰度位置重锁后尚未凑满 `4` 帧相机连续匹配清零 `relock_pending`，`navigation.py` `_room_reason()` 与 `_map_offset()` 直接把 3~5 档全标 `UNLOCALIZED`。
  2. **T 形终点岔路口黑线被 `is_calligraphy_component()` 误判为文字**：实测 `frame_301/305/310` 中 `lbl=1`（`area=1396..1489`, `w=284..310`, `pts=25..27`, `white=(True, 171)`）均返回 `cal=True`，`235154` `#299..#315` 中仅第 301、310 帧偶发输出 `rib=27`（`live='CONFIRM'`），其余 15 帧 `rib=0`，始终无法满足 3 帧 `RESCUE_RIBBON`。

### 23:48 修复 RDK 救援远线引导与 `MAP/SWEEP/SPIN` 误锁并部署（Antigravity）

- **代码改动（仅改 RDK，无需重烧 STM32）**：
  - [navigation.py](小车最新版_R08-FT/rdk/navigation.py)：
    1. 新增 `_rescue_ribbon_offset()` 与 3 帧一致性门控（`rescue_ribbon_streak >= 3`、`abs(diff) <= 25`），仅在 `RESCUE` 授权期（`n.window is not None and n.allowed`）、`not hard_ambig`、`not image.obs_side` 且常规 `strong` 未触发、`self.scan_start is None` 时，利用已通过线宽/白布/去字校验但未满足 `NEAR_ROW_MIN=158` 的连续黑线（`len(ribbon) >= 8`、`bottom >= 90`、`bottom - top >= 24`）生成保守 `LIVE` 引导（`reason='RESCUE_RIBBON'`、`speed_hint=24`、偏移限幅 `±85`）。
    2. `_map_offset()` 误差上界放宽至 `320.`（与 `dist > 315` 对齐）；新增 `_room_reason()`，将仅在超声 `>= 330 mm` 净空下执行的原地 `SWEEP`/`SPIN` 定位误差门槛放宽至 `420.`，场边安全留白误差项钳位为 `min(self.error, 200.)`（消除 `error=281, y=459` 误锁），同时不再把定位缺失显示为 `NO_NAV` / `CLEARANCE`，改为精确区分 `UNLOCALIZED` 与 `CLEARANCE`。
  - [test_navigation.py](小车最新版_R08-FT/tests/test_navigation.py#L428-L473)：新增 `test_rescue_ribbon_guides_far_track_under_calligraphy` 与 `test_sweep_and_spin_unlock_when_error_exceeds_260`。
- **验证与部署**：
  - `/opt/miniconda3/bin/python3 -B -m unittest tests/test_navigation.py tests/test_ribbon.py tests/test_dashboard.py tests/test_analyze_rescue.py tests/test_camera_link.py -v` 39 项全部 `OK`；`git diff --check`、`node --check rdk/map.js` 通过。
  - 离线回放 `233430` 第 109–125 帧救援窗口：第 112 帧起 `proposal='LIVE' (RESCUE_RIBBON), valid=True, off=+68, spd=24`，第 117 帧起 `sweep='READY'`，第 123 帧起 `spin='READY'`。
  - 已部署 `navigation.py` 至 RDK（SHA-256 `3ecefa49...`）并重启 `vision-assist.service`（PID `90197`）。

### 23:35 `233141` / `233430` 烧录后跑车未救车复盘（Antigravity 只读诊断）

- **取证文件**：已从 RDK 下载 `run-20261213-233141-9f1b4117.jsonl`、`run-20261213-233430-2d6de317.{jsonl,mjpg}` 及 `live_tail.log` 至 `联调/2026-12-13/2334复盘/`，并抽取 [frame_110.jpg](../联调/2026-12-13/2334复盘/frame_110.jpg)、[frame_115.jpg](../联调/2026-12-13/2334复盘/frame_115.jpg)、[frame_120.jpg](../联调/2026-12-13/2334复盘/frame_120.jpg)。
- **`233141`（18.58 s）**：第 147–157 帧处于 `RESCUE (why=GRAY, guide=LOCAL, allowed=False)`，尚未走到 STM32 视觉授权窗口即因超时进入 `STOP AVOIDANCE / LINE_TIMEOUT`。
- **`233430`（15.33 s）**：第 1 障走完 `CHECK -> SCAN (7215 ms) -> TURN_OUT -> SHIFT_OUT -> PASS -> REJOIN -> ALIGN -> REJOIN`，于 `13415..15255 ms`（第 109–125 帧，`1.84 s`）进入 `RESCUE` 且 **`allowed=True`**，仍未救车原因如下：
  1. **`LIVE` 拦掉眼前黑线**：实拍 `frame_110` / `frame_120` 中，赛道黑线横在画面中上部（`ribbon` 已稳定跟出 14~16 点，`y=65..107`），但 `rdk/vision_pipeline.py:378` 的 `_ribbon_anchors()` 要求 `bottom >= NEAR_ROW_MIN (158)` 且纵向跨度 `>= 40`、`dx <= 2.6 * dy`，直接返回 `valid=False (off=127)`；右下角汉字“库尔勒”像素又使 `ambiguous=True`（`hard_ambiguous=False`），因此 `LIVE` 显示 `AMBIG`。同时因为 `strong=False`，`_camera_fit()` 也未能拿这 16 个真线点收敛 `self.error`。
  2. **`MEM` 过期**：进 `RESCUE` 前小车在白布 `REJOIN` 阶段连续盲跑 `1.56 s`（`11855..13295 ms` 无有效线），超出 `0.62 s / 0.7 s` 短时记忆窗口，灰度与相机记忆双双 `EXPIRED`。
  3. **`MAP / SWEEP / SPIN` 三档被同一个 `error=281 > 260` 阈值卡死**：自 `7095 ms` 绕行积累的里程计误差在 `#104`（`12815 ms`）刚从 `254` 涨破 `262 > 260`，到 `RESCUE` 时达 `281 mm`。`_localized(260.)` 返回 `False` 后：
     - `MAP` 直接被拦截为 `UNLOCALIZED`；
     - `_room()`（`navigation.py:723`）同样检查 `not self._localized(260.)` 返回 `False`，导致仅依靠本机超声净空即可安全执行的第 4 档 `SWEEP` 与第 5 档 `SPIN` 也被一起锁死（`strategy` 内显示 `NO_NAV`，而第 977 行 `block_reason` 又误显示为 `CLEARANCE`，实际当时超声 `ranges=[65535, 472, 2915]` 全部 `>= 472 mm`）。

### 23:27 启动视觉救援与优化漏障碍问题（Antigravity）

1. **RDK X5 启动 5 级救援链（已生效）**：
   - 依据 `ground-arc2.json` `300 mm` 独立四点实测误差 `[5.83, 7.57, 5.65, 3.08] mm` 及 `230749`（`127` 次视觉匹配、终点距底图约 `53 mm`）/ `230906`（`107` 次视觉匹配、3 地标、四障全标）实车实证，按用户指令将本地 [ground-arc2.json](../联调/2026-12-13/相机标定/ground-arc2.json) 与 RDK `~/vision_assist/ground-arc2.json` 置为 `"verified_on_mat": true`。
   - 将 RDK `/etc/systemd/system/vision-assist.service.d/20-atlas.conf` 启动参数改为 `--mode live` 并重载重启服务（PID `79837`），复查 `/telemetry` 为 `mode=live`、`calibrated=True`，5 级救援链（`LIVE → MEM → MAP → SWEEP → SPIN`）已解除 `UNCALIBRATED`/`OBSERVE` 拦截并就绪（仍可通过看板切换回 `观察模式`）。
2. **STM32 漏障碍与脱线原地死等修复（已完成测试、编译并烧录上车）**：
   - `src/obstacle_avoidance.h` & `src/obstacle_avoidance.c`：
     - 新增 `scan_center_front_mm` 字段与 `enter_scan()` / `record_scan_echoes()` / `sensor_peek_mm()` / `min_recorded_u16()` 辅助函数。在 `AVOID_SCAN`（`scan_stage 0..7`）旋转途中与 `185 ms` 驻留全周期持续保留各扇区扫到的最小有效回波（合并 `mm` 与 `raw_mm`，避免 `reset_range_filters()` 清历史及驻留末拍斜角 `65535` 丢回波把 `-48°`/`0°`/`+48°` 已见障碍整段丢弃，并同步收紧传入 `enter_turn_out` 的 `pass_mm` 估算值）。
     - `check_obstacle()` 在 `CHECK` 三向读 `CLEAR` 时，若本次进入由 `APPROACH` 且 `approach_range_mm <= 320 mm` 触发（接近期斜角镜面丢波），改用 `enter_scan()` 摆头确认而不是直接退回 `AVOID_FOLLOW(280,280)`（不影响 `BLOCK_F` 触发的 `test_disappearing_obstacle`）。
   - `src/control.c`：
     - `avoidance_allows_track()` 仅在真实进入绕行控制时清零 `last_left_percent` / `last_right_percent`，被动 `AVOID_CHECK` / `AVOID_SCAN` 退回 `AVOID_FOLLOW` 时保留轮速记忆；同时在 `begin_probe()` 增加 `peak == 0u` 兜底至 `(PROBE_PWM_PERCENT, PROBE_PWM_PERCENT)`，杜绝再现 `0,0` 原地死等 3 s。
   - **验证与构建结果**：
     - 新增 3 项 C 单测（`tests/test_obstacle_avoidance.c`: `test_scan_retains_sweep_echo_across_specular_dwell`、`test_approach_specular_clear_enters_scan_not_follow`；`tests/test_integrated.c`: `test_check_cancel_preserves_nonzero_probe_pwm`）。
     - `sh tests/run.sh --arm`（pinout guards、9 组 C 测试、双 Cortex-M3 对象）、`node --check rdk/map.js`、`git diff --check`、`/opt/miniconda3/bin/python3 -B -m unittest`（37 项 Python 测试）全部通过。
     - `python3 build_r08.py --output-dir build/scan-retention-candidate` 生成候选 HEX，SHA-256 为 `669d44db39211d4bd65cbdad3c45dda504a43daf38a2115e7058884ca32a1bf9`。
     - **23:31 实际烧录验收**：用户确认烧录后，通过 `python3 -B 联调/RDK烧录/isp.py status/check/flash` 经 RDK `/dev/ttyUSB0` 识别 `Device ID: 0x0410`（Bootloader `0x22`），擦除 `30` 页（保留末尾 1 KiB 黑匣子）、写入 `30196` 字节并回读校验 `100.00% Done` 后自 `0x08000000` 启动；随后 RDK `/telemetry` 实测收到 STM32 数据帧（`mode='live'`, `calibrated=True`, `state='TRACK'`, `ranges=[438, 47, 1638]`, `mask='11111111'`）。

### 23:16 实车 6 趟复盘：第一障偶发撞障 & 末趟未进视觉兜底原因（Antigravity 只读分析）

- **取证文件**：已从 RDK 拉取 [live-430345-436790.log](../联调/2026-12-13/2310复盘/live-430345-436790.log) 及 `23:06–23:10` 全部 6 趟 `.jsonl`（末趟含 `.mjpg`）至 `联调/2026-12-13/2310复盘/`。`analyze_rescue.py` 检出 2 次救援窗口（`230645` 第 700–795 行、`231017` 第 6345–6441 行，均 `WHY=INVALID`、`RESCUE_EXIT=TIME`）。
- **6 趟分布（均在网页切换 `live` 下运行）**：
  - `230628`（1.20 s）：起跑前误判 `STOP LINE_AMBIGUOUS`。
  - `230645`（13.32 s）：第 1 障 `CHECK(APPROACH)` 误进 `SCAN` 后退回 `FOLLOW`，直至贴身 `CHECK_RAW=986/CLR/31 WHY=NEAR_R`、`TURN_RAW=983/CLR/27 SD=-1`，后续 `REJOIN` 超时 `RESCUE_EXIT=TIME`。
  - `230716`（12.96 s）：同样第 1 障 `CHECK(APPROACH)` → `SCAN(F=205)` 误退回 `FOLLOW`，贴身 `986/CLR/31 WHY=NEAR_R` 才绕，后续 `REJOIN` 超时 `STOP AVOIDANCE`。
  - `230749`（31.12 s）与 `230906`（35.28 s）：均 `STOP FINISH` 完赛（其中 `230906` 黑匣子显示 4 障绕行后 `VERIFY_EXIT=OK`）。
  - `231017`（16.80 s，末趟）：第 1 障 `BLOCK_F` 左绕通过，第 2 障 `CHECK(APPROACH)` 退回后由 `NEAR_L(144)` 右绕，`REJOIN` 未回线进 `RESCUE`（19 帧）后 `STOP AVOIDANCE`。
- **第一障偶发失败/撞障根因（`src/obstacle_avoidance.c:921-1023`）**：`230645` 第 269–368 行实证，车左弯进入第 1 障时在 `SCAN` 左扫 (`-48°`) 与右扫 (`+48°`) 旋转途中及停留前段明明分别扫到 `F=209 / R=194` 与 `F=228 / F=234 / F=229`，但 `scan_stage 1/3` 入口调用 `reset_range_filters()` 清空滤波历史，且仅在 `SCAN_DWELL_MS (185 ms)` 结束时采样当时固定角度的 `effective_range_mm`；若障碍恰好落在中间角度或光滑坡面斜角丢回波，定点末态读成 `65535`，`scan_in_place` 在 1013–1022 行把先前扫到的近距回波全部丢弃并误退回 `AVOID_FOLLOW(280,280)`，直至车擦到障碍右侧 `R=31->27 mm` 才触发 `NEAR_R`。
- **末趟（`231017`）未进视觉兜底根因（`231017.jsonl` 第 165–183 帧 + 实拍图）**：
  1. **第 1 档 `LIVE` (`NO_LINE`)**：第 165、175 帧实拍为纯白布区域，黑线完全在视野外（`valid=0, off=127`）。
  2. **第 2 档 `MEM` (`EXPIRED / UNCALIBRATED`)**：上次灰度见黑线在 `T=19098 ms`（`ALIGN`），之后白区 `REJOIN` 耗时 `1.14 s` 至 `20238 ms`，已超过 `0.62 s` 短时记忆有效期，纯灰度记忆必然过期；相机记忆因未标定核验被门控。
  3. **第 3/4/5 档 `MAP / SWEEP / SPIN` (`UNCALIBRATED`)**：板端 `~/vision_assist/ground-arc2.json` 仍为 `verified_on_mat: false`，按安全门控拦截 `MAP/SWEEP/SPIN`。故 19 帧只能输出无效心跳，`GUIDE=HOLD WHY=INVALID` 满 2 s 停机。
- **待统一修改与核验方案（暂未改代码）**：
  1. STM32 `scan_in_place()` 在 `-48°`/`0°`/`+48°` 扫描过程中保留各扇区扫到的最小有效近距回波，避免 `reset_range_filters` + 仅看 185 ms 末态放跑斜角第一障（可与此前 `CHECK -> PROBE 0,0` 修复合并）。
  2. 完成 `ground-arc2.json` 场地独立点实测复核后将其置为 `verified_on_mat: true`（或先在无障碍空场验证 `SWEEP/SPIN` 边界），即可在 `live` 视觉模式开放 `MAP / SWEEP / SPIN`。

### 23:05 视觉模式接入 5 级救援策略、WebUI 状态展示与 RDK 部署（Antigravity）

- **协议与固件核对（无需重烧 STM32）**：核对 `src/control.c`、`obstacle_avoidance.c`、`vision_recovery.c/.h`、`vision_uart.h`，确认当前 `21:37` 已烧录的 Atlas 固件已完整支持 `NAV2` 及 `LIVE (250 ms) / MEMORY / MAP / SWEEP / SPIN (130 ms)` 协议、2 帧递增序列号确认、灰度抢回、`SWEEP` 260 mm / `SPIN` 914 mm 轮差保护、`±35 mm` 漂移限制、`300 mm` 三向净空与 `11 s` 总救援上限。`pose_left_mm/pose_right_mm` 在 `control.c:636-637` 每拍更新。`928ed6e` 本地工作区未改动 `src/`，未生成新 HEX 或烧录。
- **RDK 算法与门控升级**：
  - `rdk/vision_pipeline.py`：保留 `VisionTracker.ambiguous` 语义以兼容既有单测，新增 `hard_ambiguous` 区分“终点横线/正中障碍/多分支冲突”与“背景印刷汉字（如‘陆’）或远端横线”。`Navigator.decide()` 对汉字等非硬冲突帧仅拒绝作为 `LIVE` 目标，不再清空 `self.gray`/`self.camera` 记忆，也不阻断 `MEM/MAP/SWEEP/SPIN`。
  - `rdk/navigation.py`：在 `observe` 与 `live`（视觉模式）均开启 `self.projected`（当 `geo.H` 存在时持续视觉拟合与投影记忆，并将 `self.gray` 改为基于连续纯粹编码器 `self.raw`）；`_camera_fit` 匹配时同步收紧 `self.error`；`_map_offset`/`_room`/`_camera_fit(救援窗口)` 放宽定位误差上界至 `260 mm`（原 `155 mm` 在单次绕障后 `err=219` 时过早锁定）。`live` 模式接入统一 5 级策略（`LIVE → MEM → MAP → SWEEP → SPIN`），其中 `LIVE` 与纯灰度里程 `MEM` 无需标定核验，`CAMERA MEM/MAP/SWEEP/SPIN` 仍严格要求 `verified_on_mat: true`（否则明确拦截 `UNCALIBRATED`）。`SWEEP` 上限余量提前至 `n.scan < 220`。`snapshot()` 新增 `strategy`（每档 `ACTIVE/READY/DISABLED/BLOCKED` 与原因）与 `block_reason`，自动写入 `runs/*.jsonl` 回放索引。
  - `rdk/dashboard.html`、`rdk/map.js`、`rdk/ATLAS.md`：看板“控制与交接”新增 **5 级门控策略可用性**、**主要拦截原因** 与 **授权 / RDK 建议 / STM32 实际控制** 对照，实时与历史回放共用展示逻辑。
- **验证与 223903 离线复盘（区分仿真与实车）**：
  - `sh tests/run.sh --arm`（pinout guards、9 组 C 用例、双 Cortex-M3 对象）、`node --check rdk/map.js`、`git diff --check`、`/opt/miniconda3/bin/python3 -B -m unittest` 37 项 Python 测试（含新增 `test_visual_mode_policy_and_calligraphy_preservation` 与 `test_unverified_calibration_gating_in_visual_mode`）全部通过；`tests/preview_dashboard.py` Chrome 无头截图（`联调/2026-12-13/视觉救援看板模拟/{overview,switch,...}.png`）通过。
  - 离线复跑 `联调/2026-12-13/障碍定位-223903` 36 帧救援窗口（纯离线回放，不代表实车动态闭环）：原版全部被汉字“陆上”触发 `AMBIG` 锁死；升级后 `observe` 标为 `OBSERVE`，`live`（未核验标定 `ground-arc2.json`）明确拦截为 `UNCALIBRATED`；临时仿真 `verified_on_mat=true` 时，因车头朝向 `-32.8°` 背离切线且 `[4995.6, 666.5]` 曾距车体 176 mm（`< 285 mm` 排除半径，对应 100 帧左后方骆驼障碍），安全门控明确拦截并报告 `CLEARANCE`，未盲转撞障。
- **部署状态**：仅同步修改上述 5 个 `rdk/` 文件至开发板（见第一节第 4 条），保持 `--mode observe`，未 git commit/push。

### 最新视觉救援核查（Codex，2026-12-13 22:43）

- 只读复核 RDK PID 51065，NRestarts=0，观察模式 tx=false，摄像头约 36.5 fps。最新完成趟为 22:39:03（更新前），实跑 73 个在线归档帧全为 live。三工作树分支、HEAD 和改动数与第一节一致，未改代码、未部署、未烧录、未提交推送。
- 对照 STM32 日志、NAV2、原 JPEG 与代码。约 5.36 秒横向赛道线可见，近处纵向延伸不足，valid=0，尚未授权。约 6.16、6.24 秒两次 ALIGN_STAGE，G=10000000 / 00001000。6.72 至 8.68 秒有 50 条授权 NAV2，执行源和 PWM 均为 0。同期 14 个授权归档帧全部 healthy、tx=true、AMBIG、valid=0。镜头前为“陆”字和空白。VIS=OK 但 spd=0、off=127，GUIDE=HOLD WHY=INVALID，USED=0 HANDOFF=0，RESCUE_EXIT=TIME，STOP AVOIDANCE。原始索引帧 92、100、105、112、118 已提取到 联调/2026-12-13/障碍定位-223903/救援帧*.jpg。
- live 仅做当前帧视觉救援，无记忆、地图或转扫。建议后续若获统一修改指示，在非干预前提下保存近时可信线及方向，底层授权后再用受限搜索重获有效线，不能把文字当线。尚无新实车验证，继续按约定仅汇总。

### 赛道左右判别与去重（Codex，2026-12-13 22:42）

- Git 三工作树复核，主仓库和视觉联调如上，astra 新 HEAD 如第一节。本轮未执行 Git 提交、合并或推送。已更新 rdk/ATLAS.md、dashboard.html、map.css、map.js、navigation.py、vision_pipeline.py 和 tests/replay_route.py、test_navigation.py、test_ribbon.py。仅同步 6 个 rdk 文件，无 STM32 改动。
- 新增仅用于地图的全高色块检测，取障碍底部相对同帧黑线局部切线的带符号横距，超声约束距离。缓存 1.9 秒，按沿线进度筛选，CHECK/SCAN 才发布，同一轮短时重复 CHECK 合并，转出后冻结。至少两帧且有效票数至少 75% 一致才首次判侧。橙色为估计，未知保留单个问号。原视觉控制检测框、转向和扫描净空点独立保留。老录像显示原版标记。
- 联调/2026-12-13/重算判侧.py 及同级 障碍定位-223052、障碍定位-223752、障碍定位-223903 目录保留原录像索引、MJPG、STM32 日志、抽帧、离线 障碍判侧对照.html 和重算预览.png。首趟 898 NAV2、297 行车帧，5 CHECK 共 4 TURN_OUT，7 点重算为左/右/右/左 4 点，STOP FINISH。另两趟 209/218 NAV2、70/73 帧，旧 2/3 点各归一到右侧，与画面吻合。串口启动的 LAST RUN BLACKBOX 来自上一趟，22:39:03 的回放中 BB 14 条对应 22:37:52；22:39:03 自身 live 右侧 130 mm 触发，SD=-1，HOLD INVALID、USED=0，RESCUE_EXIT=TIME、STOP AVOIDANCE，未对停车问题改控制。
- /opt/miniconda3/bin/python3 -B 测试 test_navigation 18 项、test_ribbon 7 项、test_dashboard 6 项、test_analyze_rescue 4 项、test_camera_link、preview_dashboard 模拟 Chrome、node --check rdk/map.js、git diff --check 均通过。Chrome 离线打开三份对照页并截图。

### 烧录必要性核对（Codex，2026-12-13 22:30）

- 用户询问是否需要烧录，未授权烧录。只读核对三工作树分支、HEAD、改动数量与上轮相同。核对两份本地 HEX 哈希及 src/telemetry.c、rdk/vision_pipeline.py 的静默逻辑。未改代码、未提交推送、未重新连接 RDK 或读写 STM32。硬件状态沿用上次实测。
- 建议先用现有 Atlas 验证 RESET 和网页功能。若要 STM32 串口源端停止周期发送则需要烧录，arc2-quiet 同时含终点逻辑变更。无新授权，物理复核及后续测试见第四节。

### 本轮看板切换与异常停车静默（Codex，22:29）

- 三工作树复核，主仓库 feat/rdk-vision a7ecdf1（16 项原工作区状态），视觉联调 feat/r08-ft-vision-uart d60f877 干净，均与跟踪引用一致。astra 55ab70d 仍 ahead 1 / behind 1，35 项原有与新增改动，未暂存、提交、推送。仅在小组仓库_astra/小车最新版_R08-FT 续改及项目根交接。
- RDK 更新 rdk/ATLAS.md、dashboard.html、map.css、map.js、mjpeg_server.py、navigation.py、vision_pipeline.py，SHA256 全通过。实时页可在灰度未全黑的待机或正常终点录像结束后切 observe/live，异常停车需 RESET。串口、同源、请求令牌、新鲜状态、录像和帧代次检查，回放与行驶锁定。服务重启恢复 observe，STM32 单独 RESET 保留选择。看板无登录认证，只在可信网络使用。同网设备也能操作。只开放实时视觉救援，有效建议要求新鲜 NAV2 及底层授权窗口。保留原状态码并追加中文解释、故障、引导事件和 STM32 视觉接收信息。
- src/telemetry.c 对异常停车只输出一组完整的停车诊断，然后静默至重新初始化。保留黑匣子、串口队列排空和正常终点周期输出。旧板由 RDK 接收端筛重并暂停高频运行日志，网页通过 log_id 跳过重复日志正文，视频与录像收尾保留。实测旧板在 STOP AVOIDANCE，停车灰度 11111111，FAULT=LINE_TIMEOUT，22:28:40 至 :46 四次 live.log 均 26714057 字节，seen 查询不重复回传，预览 39–41 fps。Mac 远程 GET 三个网页资源与本地字节一致，4 条停车记录，未实际向 RDK 切换 live。
- tests/test_navigation.py 16 项、test_dashboard.py 6 项、preview_dashboard.py 模拟 Chrome 切换和回放通过，截图在 联调/2026-12-13/模式切换看板模拟/。test_ribbon.py 6 项、test_analyze_rescue.py 4 项、test_camera_link.py、node --check rdk/map.js、git diff --check、sh tests/run.sh --arm（9 组及两套 Cortex-M3 对象）通过。build_r08.py 使用 STM32CubeIDE GNU 14.3 构建 build/arc2-quiet/ 唯一 HEX，SHA256 b706d1d3d1939f48d17f5a14e6619caa9cda0fa2930883707794f45ba5baba49。仅候选，未烧录。

### 本轮展示定位效果（Codex）

- 看板 /runs 和 /telemetry 只读复核，当前五趟，尚无 ARC2 新实跑。选用 21:57:02 的同一趟原车载录像，直接从 nav2.log 解析 999 个有效 NAV2 包，加载 ground-arc2.json 和 ARC2 重算 330 个行车帧，242 帧显示位置、88 帧隐藏，24 次视觉匹配。原轨迹越界部分裁去；新版不可靠帧不画车标。第 293 帧终点横线出现时，新旧估计轴心距底图终点分别约 168、918 mm，不能当作实际定位误差。
- 新增 联调/2026-12-13/定位对照/ 下 plot.py、positions.json、终点对照.png、第二障对照.png 和 定位对照.mp4。/opt/miniconda3/bin/python3 -B plot.py 已运行；ffprobe 确认 H.264、1440×900、40 秒、400 帧。三工作树分支与上节一致，未改代码仓库、未提交推送、未改 RDK 或 STM32。仍待独立实跑，保留现有 STM32。

### ARC2 改进、标定和验证（Codex，22:14）

- Git 复核三工作树 HEAD/分支如第一节，astra 55ab70d 上继续未暂存的 Atlas/ARC2 变更；其余两棵工作树未改动，无提交、推送。主要文件为 小组仓库_astra/小车最新版_R08-FT 下 rdk/vision_pipeline.py、navigation.py、mjpeg_server.py、run_archive.py、dashboard.html、map.js/css、ATLAS.md、新增 calibrate_ground.py；src/control.c、telemetry.c、README.md、tests/test_integrated.c、test_navigation.py、test_ribbon.py、preview_dashboard.py、新增 replay_route.py。
- 27 px 局部对比造成约 30 px 宽黑线中心断裂而被判文字，补 65 px 暗芯对比和宽线校验。按循迹和绕行分开推算进度，弯道航向序列局部匹配，连续窄线重定位，重定位后重新积累证据。位置不可信暂停标注。视觉检测仅观察。取帧时冻结邻近遥测、标明时差，原始 JPEG 由异步录像线程编码，回放先解码再画标注，支持原图、逐帧及旧索引，新增 /snapshot.jpg。历史录像已嵌入标注，无法还原原图。修复停机中重启服务后首趟可能不接收的问题。
- 用户提供 B5 活页纸 182×257 mm，近边距轮轴 0、200、300 mm，三组静态画面在 联调/2026-12-13/相机标定/。0 和 200 的六个交点拟合，最大残差 6.6 mm；300 mm 组独立核对四角为 5.83/7.57/5.65/3.08 mm。远端截面留一外推最差 60.4 mm，不代表整圈精度。ground-arc2.json 为只观察试标定，待实跑验证。轴向、居中、支架角度变更要重新测量。联调/2026-12-13/ARC2实测与验收.md 和同目录 R08-ARC2-候选版.zip（87 项，完整性已验证，含标定和唯一候选 HEX）。
- 新终点候选改为四次绕行或满 18 s 并且双轮各至少 6400 mm、平均至少 7300 mm 才开放斜穿识别；灰度仍须独立确认，视觉横线只提示。sh tests/run.sh --arm 引脚、9 组、两配置通过；node --check、git diff --check、test_camera_link.py、test_dashboard.py 5 项、test_ribbon.py 6 项、test_analyze_rescue.py 4 项、test_navigation.py 14 项通过。build_r08.py 构建 build/arc2-candidate/ 唯一 HEX SHA256 289ff734e9a61d2dae1db834d8c4334a4a6470285bc72bb8ea445acff0a157cc，未烧录。Chrome 临时模拟截图见 ARC2看板模拟/。
- Mac 取回 21:57:02 原记录 .mjpg 和串口采样，tests/replay_route.py 读取 lap.nav 有 998 条有效样本，叠字旧图上 330 行车帧有效线从 49 到 145，非准确率。Mac 启用试标定后重定位 10 次，隐藏 82 帧。RDK 实机临时回放通过直接分离 live.log 交错行取得 999 条样本，330 帧检出 145、隐藏 88、重定位 9、视觉匹配 24。第 293 帧估计轴心 [339,729.1] 距底图终点 168 mm，旧估计约 918 mm，不是精度真值。临时录像限频后 328 帧、队列丢帧 0、HTTP 首中末帧通过。Mac 访问 8080 校验地图资源、原图、MJPEG、5 趟旧回放和第 293 帧，实测 38–39 fps。没有重跑实车，未改变现有录像。

### 21:57:02 本趟录像与标注偏差复盘（Codex）

- 只读核对三工作树与第一节一致，板端部署未变。通过 /runs 读取 run-20261213-215702-68a26f30 全部 394 条索引，抽看 32 帧并通过 SSH 查 live.log 的 NAV2 和退出原因。保存联调/2026-12-13/run-20261213-215702-68a26f30/timeline.json 和 12 张原始标注 JPEG。仅新增分析资料及更新本文件，无代码变更、编译、烧录、部署、提交或推送。
- 两次右绕 10.31、18.14 秒交还循迹，第二次 WHEEL 后 EXT=1 BEND=1 通过。30.669 秒 293.jpg 可见终点 T 形横线、fin=1。NAV2 35753~35953 灰度 7/3/28/240/128/0（十进制掩码），在右转中转白。仅完成两次避障，control.c 要四次才启用增强终点判断；普通需至少七路黑持续 10 ms。25 Hz 无法证明 200 Hz 全部样本或增强判定必然成功。32.634 秒红色物体前 126 mm 触发 NEAR_F，左绕离开白布，38.095 秒进入 RESCUE，记录的 15 帧全黑、PWM 为零，39.985 秒 STOP AVOIDANCE / LINE_TIMEOUT / RESCUE_EXIT=TIME，无引导。
- 330 个 online 样本中 valid=1 仅 49 个（含无线画面，非准确率），103 个估计轴心越界；未标定，matches=0。27.156 秒 Y=-292.7，终点附近 30.669 秒估计 [393.2,-66.9]，终点中心 [456.3,848.8]，相距约 918 mm，不能直接当作精确误差。相对首帧的录像与 MCU 时间差 -68~50 ms，未测相机管线延迟。下一轮拟先做回放逐帧解码同步、原图与可切换图层、无定位隐藏绝对坐标、时钟与轴距标定、局部重定位，评估宽线和弯道漏检。终点识别独立评估，等用户统一授权再修改。

### 21:50 第一轮实车跑车复盘（Antigravity 只读分析，未改代码）

- **取证文件**：已从 RDK 拉取快照 [live-385939-391544.log](../联调/2026-12-13/live-385939-391544.log)（6128 行）以及本趟存档录像 `联调/2026-12-13/run-20261213-214245-ad57b2cd.{jsonl,mjpg}`；运行 `python3 -B 小组仓库_astra/小车最新版_R08-FT/rdk/analyze_rescue.py 联调/2026-12-13/live-385939-391544.log` 输出 `4725–4867 未见引导 状态 STALE 结果 GUIDE=STOP`。按多轮协作约定，未修改代码、未编译、未烧录、未提交或推送。
- **事故完整时间线（快照行 4434–4869；另 3795–3852 为更早起跑前 `STOP LINE_AMBIGUOUS` 并于 4386 复位）**：
  - `T=5032 ms`（4434 行）起跑，循迹通过多处弯道至 `T=7553 ms`（第 57 帧，`ENC=5676,4649`，`L/F/R=1106/1138/1329`）；录像第 57 帧显示右侧第一障黄色莫高窟模型，`obs=2`。
  - `T=7593..7673 ms`（第 58 帧）：左切过弯时前向超声扫到莫高窟 `F=231 mm <= APPROACH_MM (550)`（`L=CLEAR, R=1329`），触发 `approach_seen` 降速；同时车偏至黑线右外侧（`G=11000000`，`PWM10=110,220`→`0,280`）。
  - `T=7713..7873 ms`（第 59–60 帧）：`F` 由 `231` 跳变为 `CLEAR (65535)`，`approach_recheck` 触发 `CHECK_RAW=CLR/CLR/CLR WHY=APPROACH` 刹停。第 59–60 帧画面证实莫高窟就位于正前偏右贴脸处，但因其阶梯光滑斜面在近距呈大斜角，40 kHz 超声波发生镜面反射/近距失回波，三路在 `CHECK` 静止复测期间全读 `65535`，且 `231 mm > CLOSE_HOLD_MM (140)` 未保留近障锁存，导致 `check_obstacle()` 误判无障并于 `T=7873 ms` 退回 `AVOID_FOLLOW/TRACK`。
  - **固件死锁链**：`PH=CHECK` 期间 `src/control.c:676-677` 将 `last_left_percent`/`last_right_percent` 清零，刹车滑行（`ENC 6084,4817 -> 6180,4948`）使灰度脱线全白（`G=00000000`）。退回 `TRACK` 后于 `7913 ms` 进入 `begin_probe()`（`src/control.c:392-409`），直接使用清零后的 `0,0` 占空比，导致 `PROBE` 以 `PWM10=0,0` 原地静止空等 3 秒（`T=7933..10913 ms`）。`10926 ms` 转入 `WAIT_LINE`，因 RDK 当前为 `--mode observe`（`tx=OFF`），STM32 报 `CTRL=HOLD WHY=STALE` 满 3 秒后于 `T=13913 ms` 触发 `STOP LINE_LOST`。
- **待统一修改的备选方案（暂不改动）**：
  1. 修复 `control.c` 中 `CHECK`/避障短暂刹车退回 `FOLLOW` 时清零 `last_left/right_percent` 导致 `begin_probe()` 原地 `0,0` 卡死的问题（保留入 `CHECK` 前有效循迹轮速，或禁止 `begin_probe()` 使用 `0,0`）。
  2. 优化 `approach_recheck` 与 `check_obstacle()`：刚测得近距有效前向回波（如 `<= 300 mm`）转 `CLR` 进 `CHECK` 时，若三向瞬时全 `CLEAR`，不应直接放回 `TRACK`，改为触发一次 `AVOID_SCAN` 原地小幅摆头扫过斜面法向确认净空，防止被斜角镜面反射隐身骗回循迹。

### 本轮继续只读分析，已确认两趟真实回放

- HTTP /runs 和两趟索引、最新一趟 8 帧 JPEG 已读。21:41:51 共 76 帧，全黑、编码器 0/0，约 1.29 秒 STOP LINE_AMBIGUOUS。21:42:45 共 139 帧，灰度右端→左端→右端→左端，2.547 秒前向 231 mm，2.665 秒全白，CHECK WHY=APPROACH 三路 CLR，退回 FOLLOW，未进入 TURN_OUT。编码器基本停在 6180/4948，5.916 秒允许引导，observe 未发送，8.834 秒 STOP LINE_LOST。视频中金色物体近距离占据画面，无法确认碰撞。行驶期间录像采样仅 2 帧 valid=1，多帧可见黑线却 AMBIG，非全部原始帧统计。三路运行时均有数值回波。未改代码、板端模式或 Git。
- 优先固定车静测金色障碍近距回波，再同起点移开首障跑首弯对照。检查原始图像和相机角度，暂不启用 full。此前 21:41 空列表已过时。

### 21:41 Codex 只读复核及下一趟安排

- 三工作树同第一节，RDK 已同步，未更改配置、固件或 Git，更新根交接文档。看板 /telemetry 采样 observe、相机正常约 24 fps、tx=false、WAIT、三路 NO_ECHO、录像无报错；/runs 为空。
- 先在电机动力关闭时逐路放置已知距离的平板验证回波。通过后保持相机接入和 observe，固定第二障摆位跑一趟，停车后等约 5 秒再查看回放和遥测，核对触黑、验线、轨迹和停车结果。未标定前不启用 full。

### 21:39 Codex 部署 Atlas 到 RDK X5

- 本轮用户要求部署。核对三工作树分支、HEAD 与第一节一致，本地仅更新根交接文件，未 git 暂存、提交或推送。板端备份后只在待机时切换。已安装 ATLAS.md、README.md、analyze_rescue.py、build_course.py、camera_check.py、course.json、course.png、dashboard.html、map.css、map.js、mjpeg_server.py、navigation.py、requirements.txt、run_archive.py、uart_proto.py、vision_pipeline.py。sha256sum -c 校验临时目录与正式目录均成功。
- RDK Python 3.10.12、NumPy 1.26.4、OpenCV 4.11.0、pyserial 3.5，部署前可用空间 99G。在独立临时目录模拟 NAV2 与 STOP、写 2 帧、通过本机 HTTP 读取趟次、索引和 JPEG 成功。未向运行数据目录写入模拟趟次。systemctl daemon-reload、stop/start、is-active/is-enabled 和 show 已核验。fuser 显示同一 PID 12350 占用 /dev/ttyS1、/dev/video0。
- Mac 访问 8080 首页成功，map.css/js、course.json/png 与本地逐字节相同，stream.mjpg 返回有效 JPEG 流头。/telemetry 三次采样约 34.45–34.97 fps，camera 和 healthy 为真、tx 为假，录像未报告异常或丢帧。/runs 为空，尚未实跑。切换位置约 live.log 第 388230 行，STM32 待机 WAIT ALL_BLACK G=00111110，三路 NO_ECHO，ENC=0,0，VIS=TIMEOUT(rx=4334,bad=0)。observe 模式不会救车，NAV2 行车帧从发车后才开始，未验证实跑效果。

### 21:37 Codex 经 RDK 烧录 Atlas 成功

- 上一个 Agent 曾遇 Failed to init device，未写入。此次仅做 check、不单独 probe。已核对 /dev/ttyUSB0 空闲，Mac 与 RDK 的 isp.py SHA256 相同（15c1c544 开头）。用户确认电机断电、JP1 断开、车轮架空、按住 BOOT0 点按 RESET 后再松开 BOOT0。重进下载模式后握手成功，不能据此确定此前失败根因。
- 对 build/atlas-candidate/ 唯一 HEX 执行 python3 -B 联调/RDK烧录/isp.py check <HEX> 后 flash <HEX>。两端 SHA256 378b12f9afb55d97a5a61031c330526f711e3459bee60bae7c547c62ccbdc8f5。stm32flash 0.5，57600 8E1，芯片 0x0410，Bootloader 0x22，前 29 页，29552 B，区间 [0x08000000,0x08007370)，Wrote and verified 100.00% Done，Starting execution at address 0x08000000... done，退出码 0。
- 21:37:11 核验 ~/vision_assist/live.log 第 386969 行 SONAR AVOIDANCE | R08-FT | NAV2，随后连续 WAIT ALL_BLACK G=00111110 ST=AMBIG、AVOID=FOLLOW FAULT=-、ENC=0,0，三路 NO_ECHO，VIS=OK rx 从 244 增到 294，off=127。仅证明通信与启动，未试跑、未核实正常供电时测距。SSH 检查旧 vision_pipeline.py、mjpeg_server.py 摘要和服务 active。未改服务及工程，三工作树状态同第一节，未提交、推送，仅同步根交接文件。

### 前轮交付的本地候选（本轮已烧录 STM32）

- 小组仓库_astra/小车最新版_R08-FT 内修改 src 的 control.c/h、obstacle_avoidance.c/h、vision_recovery.c/h、vision_uart.h、telemetry.c、blackbox.c。PASS 早触线有条件延长至 56 mm，限幅纠偏、收敛检查、笔画抑制，保留侧别和预算。NAV2 约 25 Hz。仅普通探测耗尽或绕后手段耗尽时允许引导。实时线、短时记忆、地图、局部摆头、一次末级扫描区分来源。全白两帧同源确认，额外来源 130 ms，实时 250 ms，灰度见黑撤销引导。局部与全周各限轮差 260/914 mm，约 101°/356°，旋转漂移限 35 mm，获准旋转才可扩展至救援阶段共 11 s。普通救援不加绕障计数。
- 修改 rdk 下 vision_pipeline.py、mjpeg_server.py、uart_proto.py、analyze_rescue.py，新增 navigation.py、run_archive.py、build_course.py、course.png/json、dashboard.html、map.js/css、ATLAS.md，更新两处 README。用原图提取约 7762 mm 主线、红点地标和分段。里程、灰度、相机及超声融合估计，按趟障碍、记忆与扫描，10 图层、局部图、视频与遥测回放、容量上限。默认 live 仅实时，observe 不发送，full 需实测标定。测试图 联调/2026-12-13/新版看板模拟/ 为合成数据。
- 更新 tests 下 sim_bend.c、test_dashboard.py、test_integrated.c、test_rejoin.c，新增 test_navigation.py、test_ribbon.py、preview_dashboard.py。git diff --check、node --check rdk/map.js、sh tests/run.sh --arm 均通过（含主机测试和两套 Cortex-M3 对象）。/opt/miniconda3/bin/python3 -B 运行 tests/test_camera_link.py、test_dashboard.py 5 项、test_ribbon.py 5 项、test_analyze_rescue.py 4 项、test_navigation.py 10 项通过，含本机 HTTP、无相机、录制容量、断线、反向、关闭辅助。Chrome 模拟预览通过。历史 live-366458-371635.log 仍为一次 LIVE、无交接、TIME。旧标注视频仅做 200 帧流程检查。
- build_r08.py --toolchain STM32CubeIDE 自带 GNU tools/bin --output-dir build/atlas-candidate 构建成功，唯一 HEX 的 SHA256 为 378b12f9afb55d97a5a61031c330526f711e3459bee60bae7c547c62ccbdc8f5。ZIP 82 项，完整性检查通过。未改其他两工作树，无硬件测试。
- sim_bend.c 按文件头示例用 git show 55ab70d 取旧源码，两边均加 --pass --cases。71820 组理想主线首次通过 55167 → 68476，新增 14142、退化 833。stroke50 误接 8421 → 0，其他三种短笔画仍为 0。普通 REJOIN 对比逐例相同，主线通过 70853，stroke50 仍误接 8425。只统计首轮验线，不能推断完赛率。以下计划和历次记录为历史。

### 前轮保存本地基线

- 仅暂存小组仓库_astra/小车最新版_R08-FT 下现有 21 个相关文件，分别为 README.md、rdk 下 mjpeg_server.py / vision_pipeline.py / analyze_rescue.py、src 下 blackbox.c / control.c 和 .h / debug_uart.c / obstacle_avoidance.c 和 .h / telemetry.c / vision_recovery.c 和 .h / vision_uart.c，以及 tests 下 run.sh / sim_bend.c / test_analyze_rescue.py / test_blackbox.c / test_dashboard.py / test_integrated.c / test_rejoin.c。1258 行新增，99 行删除。无新增功能改写，未包含生成物、缓存、日志、赛道图或根交接文件。另更新本交接文件。其他两个工作树未改动。未连接硬件、部署、烧录或推送。
- 从暂存树 d8e835b9db795c1762fdbd91847c414eb529f7ff 在临时目录导出工程，sh tests/run.sh --arm（引脚、9 组主机、两种 Cortex-M3 配置）、Python -B tests/test_camera_link.py、test_dashboard.py 5 项、test_analyze_rescue.py 4 项全部通过。用 build_r08.py 和同一 GNU 工具链重建，cmp 比对与上车 HEX 逐字节一致，SHA-256 bd51dd509a071b1465f10287d9dd08827ce6dfafe2954793d095ce2bb8a152d9。提交树一致，git diff HEAD^ HEAD --check 通过。日志注明首趟完赛和第二趟第二障 OFFSET 退出、救援超时，黑色对象待确认。

### 前次新增第八部分：网页实时地图与地图辅助回线（仅提案）

- 资料核查。根目录 赛道图.png 为 2548×834，右下西安起点，左侧罗马终点。只读查看图像并用 OpenCV 对原图做连通域统计，灰度阈值 50、110、160 下最大暗色连通域均跨越全路线，包围框宽约 2280 px、高约 646 px。支持离线提取后复核，尚未生成路线或完成定位。PPT 第 8–14、17、20–21 页及附件 1 确认广告布标称 6200×2000 mm，黑线宽 20 mm，起终线 500×20 mm，有光电门，印刷有误差。四段为西安→敦煌→喀什→巴格达→罗马，每段一件金色障碍，按段依次为莫高窟、阿凡提、自由纪念塔、大教堂，每轮由裁判在主线任意一侧随机摆放。另有立体骆驼赛段标识。启动后全自动，不加标记、不远控、禁止逆行，地图只辅助找回主线，不脱线抄近路。
- **地图准备**　校正图边框和横纵比例，结合实物标定。分出有方向的主线中心、弧长、切向和曲率，拆出起终横线，单独记录印刷图案、地名红点等可辨认地标。分开管理固定底图、本趟动态障碍和历史回放。
- **位置与障碍估计**　以起点对齐初始化车头、轴心与灰度板偏移。新增时间对齐的双轮编码器、灰度、超声遥测，当前 DRIVE 约 100 ms 而 ENC 主要在约 500 ms 或事件时回传，须提高时序一致性。标定相机内外参、地面投影与超声方向。RDK 用里程推算结合灰度、相机可见线形和可靠地标局部匹配修正位置/朝向；绕行允许真实离线，不强行吸附主线或跳到邻段。显示误差范围，失配降级。视觉框底部与匹配方向的超声及多帧位置验证、去重，区分印刷图案、立体标识、光电门和障碍。可信不足仅画相对方向或候选区域，换趟重置动态层。
- **网页可选图层**　全场总览、车头朝上局部放大、轨迹回放。区分静态参考线、相机实测线、短时记忆、纯编码器轨迹与融合轨迹、车头及不确定范围、障碍、期望回线点、360° 扫描扇区。显示视觉是否定位修正、是否授权、是否实际下发视觉指令及交接，与视频和黑匣子统一时间。比赛中网页只读，开关仅影响显示，车端运行模式起跑前设定，不依赖网页在线。
- **辅助回线**　仅底层失败后，结合原进度、行进方向、可通行性与实时感知筛选前方主线候选，优先定向找线，排除印刷笔画、来路和邻段。地图置信度低时放弃绝对位置；确认方向不可靠则不盲走。保留灰度验线、超声与停车保护，360° 仍为受限末级。拔相机关闭视觉与记忆操车，观察模式只估计记录；先回放和实测对比地标位置、障碍侧别及误差、误关联、交接后稳定性，再考虑开放引导。此前第二障 PASS 黑色区域身份仍不确定，不能用底图单独反推。
- 本轮只读核对三工作树、赛道图、两份项目 PDF、视觉和遥测源码，仅写根交接文件。分支、改动、推送和板端同步见第一节，未联机、修改工程、编译、跑固件测试、部署、烧录、提交或推送。

### 上轮修改计划汇总（含用户新增 360° 搜索，待实施）

- 只读复核三工作树与第一节一致，检查 src/obstacle_avoidance.c、src/control.c 和 README.md。当前有轮距 147 mm、编码器差动测角、约 ±48° 避障扫描和原地对正，尚无整周视觉搜索。当前绕障救援上限 2 s / 轮均 200 mm，原地反转时有符号轮均行程会抵消，不能用来限制转角。仅同步根 SESSION_CONTEXT.md，未接板、改代码、编译、测试、提交或推送。
- 一次集成、独立开关、分组验证。① 录像黑匣子、对齐传感器及指令、按趟回放和限容量。② PASS 触黑防误判、弯道/斜穿对正、失败保留绕行方向和预算，不放宽统一交接标准。③ RDK 用带时间戳的编码器、灰度和图像记短时局部轨迹，淘汰过期或矛盾证据。④ 底层手段耗尽才允许实时视觉、可信记忆辅助和有限摆头。⑤ 仍无法恢复时，才在最终锁停之前允许一次低速原地视觉搜索，最多一圈。⑥ 看板与日志区分控制源、角度、候选、交接和失败原因，支持无相机、仅观察和完整救援对照。
- 扫描需实时画面持续更新、驱动和测距健康、旋转范围有可信净空。三路超声存在后方盲区，结合近期观测与车体扫过范围评估，净空无把握则放弃。STM32 独立限累计角度、时间、漂移、卡轮和全程总预算；掉线或受阻即制动，终点/故障/已锁停不启动。不能通过反复接触或重连重置预算。转角按编码器估计，实测标定打滑和制动余量。
- RDK 按角度记录多帧稳定的线段，结合入障前行进方向、近远连续性和局部轨迹排除图案、邻道及逆行。可信则可提前停扫，灰度见黑先停车验线；满圈仍无可信方向则停。任何回正和接近另有小额上限，禁止二次兜圈。记录有没有执行、交接后是否稳定。先离线回放和观察，受控场地核验断连、受阻、无候选、逆向、打滑及触线交接，再测完整救援。详细前案见下。

### 上轮对一次性实施的建议（提案，未实施）

- 只读核对三工作树、vision_pipeline.py 摄像头断开及重连分支、vision_recovery.c、vision_uart.h 和 obstacle_avoidance.c。RDK 当前无相机时停止发送视觉帧，继续收 STM32 日志，约每 1.5 秒尝试重连。STM32 现有帧时效 250 ms，绕障救援上限 2 s / 200 mm。没有做实物插拔测试。仅更新项目根交接文件，工程、Git 与板端沿用第一节状态，未联机、修改工程、测试、编译、烧录、部署或推送。
- 可在同一版本开发视频回放、PASS 触黑鉴别与恢复绕行、短时局部记忆和有限搜索，各项独立开关。保留当前版本的对照和回退能力。正常循迹、避障、触黑鉴别与验线不依赖相机；RDK 仅在底层救援窗口有权引导。未确认几何及可靠性前，记忆与搜索先输出预测供核对，不直接驱动。整圈建图不在本轮提案内。
- 推荐趟间停车后插拔。未接相机时纯底层且保留串口诊断；接相机时可在“只录像观察”和“允许救援”间切换，默认支持用户插拔对照；允许救援时可独立关闭记忆/搜索，对比实时视觉。看板记录每趟配置、相机状态、实际控制来源、交接及后续稳定性。摄像头掉线要清空记忆并撤销授权，禁用残留指令和主动搜索；画面实时更新但暂时看不到线才考虑可信短时记忆。重新接入需新帧重建，跨趟清空，禁止自动解除停车。验证同一路径、同一摆位多次交替复跑，区分误跟图案、底层恢复和视觉参与。

### 上轮拟议修改顺序（尚未实施）

- 用户要求给方案。只读核对三工作树、src/obstacle_avoidance.c 的 PASS、ALIGN 和 VERIFY 分支，更新本交接文件。Git 状态同第一节。未连接或改动 RDK，未录制、改工程、测试、编译、烧录、提交或推送。
- 先解决取证。建议 RDK 复用预览帧，滚动缓冲，按避障编号保存首次触黑前约 5 秒到回线成功或停车后约 3 秒的短片，对齐接收时间、灰度、编码器、超声、控制方和退出原因。异步、限容量，录制异常不影响视觉串口。当前未开启。车头相机有近场盲区，应查看触黑前的画面。
- 依据新证据决定控制改法。PASS 可由提前接触进入 ALIGN/VERIFY，增强纠偏仅限 REJOIN/RESCUE。保留现有成功路径，拟对 PASS 的可疑黑段降速短验。连续单段、绕行进度和净空满足且朝目标转动后偏差收敛，才允许有限纠偏，仍需居中及覆盖率达标。若从一侧横扫向另一侧且偏差不收敛，保留斜穿主线对正机会；失去支持再按原绕行方向与剩余预算继续，避免反复被同一笔画吸引。不按左右侧或单帧判假，不统一放宽 ±18 mm。
- 验证时对照真弯道、斜穿、同侧反复入线、长笔画和图案贴线，比较交还后稳定循迹、误跟图案、四障完赛及终点停车。视觉只记录观察，底层失败后才接管。第三阶段短时记忆另行讨论，不凭最后一次画面盲走。

### 上轮核查第二趟录像（只读）

- STM32 的 src/blackbox.c 只存 42 条、每条 24 B 的状态与传感器记录，未存图像。SSH 只读核对 RDK vision-assist 服务自 12 月 13 日 20:23:31 起运行，PID 8024，参数为 --device 0 --serial /dev/ttyS1 --preview-port 8080 --print-stm32，未启用 --save-video 或 --save-debug。板端 ~/vision_assist 中最新视频 track_run_latest.mp4 日期为 12 月 11 日 21:58，本地根目录旧视频为 12 月 4 日，联调目录未发现本趟视频。没有用旧画面推断本次现场。
- 第二趟 14.714–15.414 s 只确认灰度扫到黑色区域并随后丢失，VERIFY_EXIT=OFFSET 没有指明黑色对象的身份。单段长笔画也可能符合这些观测。若当时为图案，延长纠偏可能反而增加误跟风险。暂不将 PASS 未开启增强纠偏定性为本次跑偏根因。
- 三工作树状态复核同第一节。本轮仅更新根 SESSION_CONTEXT.md，无工程改动、测试、编译、部署、服务重启、录像设置更改、烧录、提交或推送。

### 上轮两趟实车日志对照（只读，无代码改动）

- 只读 SSH 留存 RDK live.log 第 366458–371635 行至项目根 `联调/2026-12-13/live-366458-371635.log`（5178 行，原行号 = 文件行号 + 366457）。运行 `python3 -B 小组仓库_astra/小车最新版_R08-FT/rdk/analyze_rescue.py 联调/2026-12-13/live-366458-371635.log` 并核对 DRIVE、黑匣子、RDK 帧及源码。排除早先两次全黑原地锁停和黑匣子回放。三个工作树状态见第一节，未改工程、跑测试、编译、烧录、部署、重启、提交或推送。此次只写日志快照和根交接文件。
- **第一趟**　原行 369362–370324，左、左、左、右，四次 VERIFY_EXIT=OK，第二障 REJOIN→ALIGN_STAGE=1→VERIFY，第四障 EXT=1 BEND=1 LR_MM=37,59，实际使用弯道纠偏，终点八黑 STOP FINISH，黑匣子 t=40570，起跑 t≈5032，净用时约 35.5 秒。USED=0 HANDOFF=0，未执行视觉引导。
- **第二趟**　原行 370770 起，第一障右绕验线通过；第二障 370984 行 CHECK_RAW=CLR/143/158 WHY=NEAR_F，左绕。下列时间为 STM32 启动后时间。14.714 s 尚在 PASS 就从 CH8 触线，进入 ALIGN_STAGE=0 后直接 VERIFY，14.914 s G=00110000，15.014 s G=01100000（-24 mm）。371030 行 VERIFY_EXIT=OFFSET EXT=0 BEND=0 LR_MM=23,37，轮均恰好 30 mm，返回 PASS。再对正时 G=11000000→10000000→全白。15.514 s 已在 REJOIN，至 17.614 s 进入救援的采样均全白。src/obstacle_avoidance.c 的 remember_search、begin_verify、verify_stripe 保留来源；PASS 能提前验线，有常规差速，但 783–798 行将增强纠偏限定在 REJOIN 或 RESCUE，偏差超过 ±18 mm 到 30 mm 时直接退出。不能断定碰到的就是主线，退出记录没有 SPLIT 或 MASK。
- **救援**　原行 371088–371199，一个窗口，371101 和 371125 两次 GUIDE=LIVE（SEQ=101 和 110，左/右 PWM 18/22% 和 20/22%），随后 HOLD INVALID。RDK 3951–3991 连续 41 帧 valid=0 off=127，期间一次 VIS=TIMEOUT，随后 VIS=OK 仍无有效线。救援开始至停车 ENC 25832,23852→26161,24174，轮均约 56 mm，含制动滑行。RESCUE_EXIT=TIME，USED=1 HANDOFF=0，371201 行 STOP AVOIDANCE，FAULT=LINE_TIMEOUT。最后一次确认仍锁停，未查询快照以后的状态。
- **待统一修改的备选方案**　优先补 PASS 提前触线的可靠性判断，在已离开原线、有足够绕行距离、障碍侧与转向侧净空、连续可信窄线等条件下允许同等纠偏。保留居中、覆盖率、双轮、断线、文字和超声保护。对照两趟同障和新样本评估，勿全局放宽 ±18 mm 或仅加长救援时间。视觉连续无有效线另列为后续记忆方案的验证样本，仍仅在底层失效时介入。

### 上轮部署新版 RDK 看板并确认自启

- 核对三个工作树与第一节一致。Mac 仅改项目根 SESSION_CONTEXT.md，未改源码、编译、烧录、提交或推送。RDK 校验旧版和暂存新版摘要，板端 Python 3.10.12 导入检查通过。确认 STM32 在 WAIT，备份两个旧脚本及 unit 后切换运行脚本，执行 `sudo -n /usr/bin/systemctl restart vision-assist.service`。原服务已 enabled，实际自启路径已覆盖新版，不额外创建服务。未改 unit、端口、串口、启动参数或历史日志。
- 板端本机 HTTP 健康检查通过。Mac 经热点直接验证首页 200（含控制方、交接、触发、验线及结果等新版字段）、/telemetry 数据更新、/stream.mjpg 200 且截取到完整 33544 B JPEG。两次采样发送序号 236→5，STM32 VIS=OK rx 2974→2994，camera/tx 为真。服务重启时有一次 VIS=TIMEOUT(rx=2743,bad=0)，下一次报告恢复 VIS=OK。未执行新的 STM32 操作。
- **现场记录**　新版服务重启前 live.log 为 367649 行。第 367667 行起多次 WAIT ALL_BLACK G=11111111，367723–367746 见 DRIVE T=156403..157603 PH=FOLLOW G=11111111 CTRL=LOCAL PWM10=280,280 USED=0 HANDOFF=0，367748 首次 STOP LINE_AMBIGUOUS。读至 367996 仍报锁停、STOP GRAY CH1-8=11111111、ENC=0,0、VIS=OK。页面显示已停车，JSON 的 pwm 为最后一次行车指令，fresh=false。未观察到视觉接管，不能据此判定电机供电或实际跑动。未改算法，等待后续跑次。

### 上轮通过 RDK 烧录第一、二阶段 STM32 固件

- 核对三工作树与第一节一致，仅更新根目录 SESSION_CONTEXT.md，工程和服务代码未改动，未重新编译、提交或推送。用户确认电机断电、JP1 断开、驱动轮架空，重新按 BOOT0 + RESET 进入下载模式。
- Mac 与 RDK 的 isp.py 摘要一致。对下述 27708 B、SHA-256 `bd51dd509a071b1465f10287d9dd08827ce6dfafe2954793d095ce2bb8a152d9` 的 HEX 执行 `python3 -B 联调/RDK烧录/isp.py check <HEX>` 通过，再执行 `python3 -B 联调/RDK烧录/isp.py flash <HEX>`。RDK /dev/ttyUSB0，stm32flash 0.5，识别 0x0410、Bootloader 0x22，擦写前 28 页，写入 [0x08000000,0x08006C3C)，Wrote and verified 100.00%，0x08000000 启动 done，退出码 0。
- RDK `~/vision_assist/live.log` 第 366458 行出现 `SONAR AVOIDANCE | R08-FT | BEND DIAG`，366460–366487 为上一趟黑匣子回放。读取至 366555 时 `WAIT ALL_BLACK G=00000000 ST=LOST`，`AVOID=FOLLOW FAULT=- L=CLEAR F=136 R=CLEAR ENC=0,0`，`VIS=OK` rx 135→172，画面偏移有 -36 和 127。当前仅证实启动、等待及通信，不能推断视觉参与控制或回线效果。

### 上轮第一、二阶段实现与离线验证（对应本次烧录）

- **范围**　仅改动 `小组仓库_astra/小车最新版_R08-FT` 的工程及项目根交接文件。先把上轮试稿的 tracked.patch 和新增文件备份到项目根 `联调/2026-12-13/阶段拆分前试稿/`。本轮恢复 527359e 的视觉识别、引导算法和串口帧格式，保留原视觉介入门槛。未启用赛道记忆、主动摆头或新的视觉控制。
- **第一阶段**　`src/obstacle_avoidance.c/.h` 在 REJOIN 边缘初触减速、连续接触后制动对正。两侧均可入线，验线连续见窄线行进 8 mm 后可依据同侧偏移提前转向。通常至少验证 30 mm，上限 50 mm / 纠偏 200 ms。编码器确认朝目标侧产生至少 8 mm 轮差时，放宽到总长 80 mm / 纠偏 450 ms，曾达到该轮差则至少验证 48 mm。仍要求覆盖率 ≥85%、每轮 ≥15 mm，纠偏后连续两次居中 ±18 mm，保留断线、突跳、多段、超声和卡轮保护。沿用一次 150 mm / 1.2 s 宽限，耗尽时允许有接触证据且净空足够的当前 ALIGN 收尾，自进入 ALIGN 起最多 96 mm / 1.5 s。
- **第二阶段 STM32**　`src/control.c/.h`、`vision_recovery.c/.h`、`telemetry.c`、`blackbox.c`、`debug_uart.c`、`vision_uart.c` 记录实际非零引导指令和交接，扩大发送缓冲。启动标识 `BEND DIAG`，约 100 ms 一帧 DRIVE（PWM10 为千分比），另看 CHECK_RAW 的 WHY、VERIFY_EXIT 的 EXT/BEND、GUIDE 的 WHY/SEQ/PWM 与 RESCUE_EXIT。救援失败先报细因再停车，避免看板丢失细因。黑匣子 A6 兼读 A5，42 条含末条停车位，记录 GUIDE_SRC、WINDOW_PWM、LAST_GUIDE、HANDOFF 和触发或退出原因。满后无法还原所有过程。
- **第二阶段 RDK**　`rdk/vision_pipeline.py`、`rdk/mjpeg_server.py` 更新看板和 /telemetry，区分相机偏移与画面前方走向、发送建议、STM32 授权、轮速指令与结果。画面走向仅展示，未做记忆定位。执行回报超过 350 ms 标记过期。离线视频不向车辆发串口。新增 `rdk/analyze_rescue.py` 按窗口分析 live.log，忽略黑匣子回放。判读见工程 README.md。旧记录 VISION_GUIDE 不足以证明非零 PWM，交接也不能证明后续跟住主线。
- **验证**　修改 `tests/run.sh`、`test_integrated.c`、`test_rejoin.c`，新增 `tests/test_blackbox.c`、`test_dashboard.py`、`test_analyze_rescue.py`、`sim_bend.c`。本轮 `git diff --check`、`sh tests/run.sh --arm`（引脚保护、9 组主机用例、两种 Cortex-M3 配置）、`/opt/miniconda3/bin/python3 -B` 分别运行 tests/test_camera_link.py、test_dashboard.py（5 项）、test_analyze_rescue.py（4 项）通过。模拟 C 串口到 Python 看板和分析器验证了引导交接、纯灰度恢复、超时、引导后验线失败等。Node 语法和模拟 DOM 渲染通过，未实机浏览。
- **仿真对照**　按 tests/sim_bend.c 文件头命令用 cc -O2 比较 527359e 和候选。连续直线及弯道 71820 组中两版 71798 组进入验线，首次通过 57395 → 70853，新增通过 13458，旧通过转失败 0，仍有 LIMIT 618、MASK 327。孤立矩形笔画 30/40/50 mm 均无误接管，70 mm 同宽长笔画误接管 10178 → 8425 / 10257。理想模型不含打滑、光照和真实文字，无法推断实车成功率。
- **编译**　`python3 build_r08.py --toolchain <STM32CubeIDE GNU ARM 14.3 tools/bin> --output-dir build/bend-diag-stages12` 通过。目录内唯一 HEX 的 SHA-256 为 `bd51dd509a071b1465f10287d9dd08827ce6dfafe2954793d095ce2bb8a152d9`。Intel HEX 行校验、地址连续性与诊断字符串核对通过，27708 B，地址 [0x08000000, 0x08006C3C)，未写入硬件。

### 双板协同回线与视觉救援计划（已完成前两阶段离线实现）

**目标与控制权**

以 `astra@527359e` 为实车基线，保留原有循迹、超声避障和动态选边，不采用队友 V3 的固定绕行方向或满四障才判终点。优先解决弯道已触线却因验线退出而重新盲找，以及刚开始对正就耗尽找线距离的问题。利用现有硬件提高救回概率，不能保证每次都能找回主线。

STM32 始终负责电机输出和最终制动。RDK X5 全程观察、估计车身相对赛道的位置并准备引导。正常循迹、绕障、前探、对正、灰度纠偏或验线仍可工作时，RDK 不影响轮速。只有底层手段用尽、继续丢线即将停车时，STM32 才能开启一次受限的引导窗口。终点、卡轮、传感器故障等停车不得触发救援，锁停后禁止自动重启。

**实施顺序与当前进度**

1. **灰度主动锁线（最高优先级）**。触线先减速，结合连续灰度与左右轮差判断黑线的移动和车身转向。左右绕后都允许黑线从任一侧进入。只在单段线连续、编码器确认转向有效且有净空时延长纠偏，给已开始的对正留出有限时间和距离。保留多段笔画、跳变、断线、覆盖率与居中交接检查。已完成离线实现与对照，待实车验证。
2. **黑匣子与看板（最高优先级）**。区分相机看到线、RDK 发出建议、STM32 授权、实际下发非零左右轮 PWM、灰度重新接管和最终停车。记录验线退出子原因、二次触发避障的依据、引导来源、救援失败原因和交接次数。看板显示当前控制方、黑线及预测方向、灰度、轮速指令和救援结果。已完成本地诊断与看板。前方走向取自当前画面，记忆位置预测留至后续阶段。
3. **RDK 短时局部赛道记忆（高优先级）**。用带时间戳的左右编码器推算位移与转角，结合八路灰度接触点、相机近端和前瞻黑线位置，计算最近可信赛道相对车身的方向。超声负责检查可通行空间。限制记忆的时间、行程与转角，丢帧、跨趟、定位跳变、方向冲突或疑似文字时放弃不可靠记忆。原试稿已归档，几何参数仍需实测。
4. **联合救援与有限搜索（高优先级）**。进入救援先制动，确认链路、有效新帧与净空。优先实时视觉，结合可信记忆校验方向。画面短暂看不到线且定位可靠时，可低速向记忆位置修正。再考虑朝预测方向有限摆头搜索。灰度一触线立即暂停 RDK 转向，由底层纠偏、验线并恢复循迹。接触或短暂中断不能反复刷新救援时限。超限、受阻或引导失效时制动。相关试稿已归档，实时融合和主动摆头仍是提案。
5. **完整绕障轨迹预测（后续）**。从入障前记录赛道切向与车身位置，贯穿绕行过程估计原赛道方位、是否已经越线及优先搜索方向。先量化打滑、累计漂移和相机投影误差，可靠性不足就退回短时局部记忆。尚未实施，不假设已有整圈地图。

**后续决定**　先核验第一、二阶段实车表现。第三阶段起另行确认，需先量化打滑、相机与车身几何误差，再讨论记忆可信条件与有限搜索边界。

### 暂停前的症状、试改与离线验证（历史记录）


- 用户提供 26 条黑匣子记录的摘要，第二次左绕后 16.63 VRFY（CH3–4，-12 mm）→16.92 REJN（CH6–7，+24 mm）→17.49 ALGN→17.56 RSCU→19.56 LINETO。两端都是单簇，不足以认定被当作字，47 mm 退出不能单凭端点认定 LIMIT。右侧 167 mm 单独不足以解释第二次 CHECK，需区分前向回波消失后的接近复查、先前侧面锁存或其他判据。历史交接有旧版 211985/89/93 VISION_GUIDE→211999 PROBE→212002 TRACK，证实旧版介入后恢复循迹，无法证明因果或 527359e 本次救车。
- 最新用户暂停指令之前，已在 小组仓库_astra/小车最新版_R08-FT 中试改 src/obstacle_avoidance.c/.h、control.c/.h、vision_recovery.c/.h、vision_uart.c/.h、telemetry.c、debug_uart.c、blackbox.c，rdk/vision_pipeline.py、uart_proto.py、mjpeg_server.py，tests/run.sh、test_integrated.c、test_rejoin.c。新增未跟踪 rdk/track_memory.py、analyze_rescue.py、tests/sim_bend.c、test_analyze_rescue.py、test_blackbox.c、test_ribbon.py、test_track_memory.py。仅本地试验：弯道连续见线且轮差方向正确时有界纠偏，保留末次 ALIGN，检查触发原因，约 20 ms NAV1 里程和灰度，近远视觉取线，短时局部轨迹记忆，救援授权/交接、看板与黑盒。没有修改其他工作树。参数未定案。
- 暂停前离线进度：sh tests/run.sh --arm 在加入短时超声中断保护和记忆测试后通过，随后又改了视觉突变复核与 STOP 日志，未再完整回归。/opt/miniconda3/bin/python3 -B tests/ 下 test_camera_link.py、test_ribbon.py（5项）、test_track_memory.py（6项，含 C NAV→Python→C UART）均曾通过；test_analyze_rescue.py（4项）在修改 LOCKED 文案前通过。黑匣子 mock 与 UBSan 通过，ASan 环境连空程序也超时。python3 build_r08.py --toolchain <GNU ARM tools/bin> --output-dir build/bend-memory-candidate 中途编译成功。tests/sim_bend.c 用 cc -O2 与 git show 527359e 提取的旧版做相同合成输入，连续线下 71798 组进入 VERIFY，首次通过从 57395 到 70853；极端 70 mm 长同宽笔画也会误通过，10178→10211 / 10257。没有实车结论。暂停后只更新项目根交接文件。

### 上轮回退到实车版本

- 确认本地 astra 无已跟踪改动、与 origin/astra 一致且父提交正是目标后，执行 git reset --keep 527359e。git rev-parse HEAD 与目标完整哈希一致，git diff --exit-code 527359e -- 通过。仅保留原有 build/ 与 rdk/__pycache__/ 未跟踪目录。其他工作树未改动。
- 核对本地 build/rejoin-fallback-candidate/ 下 HEX 的 SHA-256 为 31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291，与上次烧录记录一致。本轮未重新编译、跑测试、烧录、连接 RDK 或推送。

### 上轮拉取队友分支记录

- 已执行 git fetch origin，唯一新增的远端分支为 feature/r08-ft-avoidance-finish-v3。git branch --track 后 git rev-list --left-right --count 本地与远端跟踪分支结果为 0 0。三个现有工作树分支均与各自上游一致，保留全部本地改动。未推送、编译、测试、烧录或操作 RDK。
- 队友 V3 相对共同祖先改动 15 个文件，包括四障碍直接绕行、回线接弯、斜入终点停车和仿真测试。核对说明及源码，第一障固定左绕、第三障固定右绕，计数满 4 才允许判终点。队友仿真结果本轮未复测。

### 先前实车版提交与验证记录

- 用户随后告知已经手动推送、无需再推。收到该消息前 Codex 已按先前授权完成推送并核验远端为 527359e。收到消息后未再推送，仅更新本文件。用户手动推送的内容及其后的远端状态未另行核查。

- **Antigravity 12:28 复核结果**：`小组仓库_astra` 本地 `HEAD` 与 GitHub 远端 `refs/heads/astra`（`git ls-remote origin astra`）均已指向 `527359e2c54e529082d9e4bf75e9ccc8d7978450`（提交信息为 `astra: 优化弯道回线纠偏与丢线视觉救援（实车测试效果好）`），工作区已跟踪文件无剩余改动；`小组仓库`（`feat/rdk-vision`）仍保留昨日 `mjpeg_server.py` / `vision_pipeline.py` 未提交改动（未擅自提交/推送），`小组仓库_视觉联调` 工作区干净。
- 用户反馈「这一版效果贼好」，明确要求提交推送并在提交日志注明效果好。已按要求在 astra 提交并推送至 origin/astra，git ls-remote 与本地完整哈希一致，git rev-list --left-right --count origin/astra...HEAD 返回 0 0。未推送其他分支。只暂存上列 11 个文件，未纳入 build、缓存、根目录 SESSION_CONTEXT.md 或其他工作树文件。
- 本轮重新执行 git diff --check、git diff --cached --check、sh tests/run.sh --arm（8 组、引脚检查、双 Cortex-M3 配置）、PYTHONDONTWRITEBYTECODE=1 /opt/miniconda3/bin/python3 tests/test_camera_link.py，全部通过。使用 build_r08.py 和原 GNU 工具链在临时目录重新生成 HEX，cmp 与板上对应 rejoin-fallback-candidate 的 HEX 逐字节相同，24752 B，SHA-256 `31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291`。未修改源码、再次烧录或操作 RDK，仅更新此交接文件并提交、推送上轮已验证的改动。
- 本轮实车表现来自用户反馈，没有据此推定跑圈次数、各障通过率或视觉实际介入情况。

### 上次烧录与启动核验（约 12:11）

- 用户明确「确认烧录」，已完成。核对三个 Git 工作树同上，检查 Intel HEX 校验和、连续地址、复位向量、REJOIN_GRACE/RESCUE 和 SHA-256。写入 `小组仓库_astra/小车最新版_R08-FT/build/rejoin-fallback-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，24752 B，SHA-256 `31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291`。仅修改项目根目录交接文件，未再编译、改源码、部署 RDK、提交或推送。
- 本轮串口 /dev/cu.wchusbserial1130，/opt/homebrew/bin/stm32flash 识别 STM32F10xxx ID 0x0410、Bootloader 0x22。续接 `stm32flash -c -e 25 -w <上述HEX> -v -g 0x0 /dev/cu.wchusbserial1130` 退出码 0，写入 [0x08000000,0x080060b0)，100.00% verified，0x08000000 启动 done。
- Mac 115200 8N1 只读监听约 2.4 秒 614 字节，少量残字节后连续 5 组 WAIT ALL_BLACK G=00110110 ST=AMBIG、AVOID=FOLLOW FAULT=-、L/F/R 均 NO_ECHO、ENC=0,0、VIS=TIMEOUT(rx=0,bad=0)。RDK live.log 244033 有完整 R08-FT 200 Hz 启动，至 244614 仍等待、灰度 00111110、超声与视觉未恢复。
- 补证上次 224592–224749 第一障右绕停车。黑匣子 241426–241443 的 CHECK、TURN 及停车编码器匹配。11380 ms REJN E=8492,7655 → 14210 VRFY → 14330 REJN E=13027,12919 G=11000000 → 14380 ALGN → 14470 REJN → 14520 LINETO E=13319,13234。轮均 900.2 mm，耗时 3.14 s，确认碰到旧版 900 mm 限制，验线退出后只余约 52.5 mm。这是旧记录，不用来评估新固件。

### 前轮统一修改与验证（本次已烧录）

- 用户明确“这几个问题一并修改吧”。在 astra 原有未提交改动上，修改 README.md、src/obstacle_avoidance.c/.h、src/control.c、src/telemetry.c、src/blackbox.c、tests/test_rejoin.c、tests/test_obstacle_avoidance.c、tests/test_integrated.c 及本交接文件。沿用已有 src/vision_recovery.c/.h 和 RDK，不改接线。未烧录、提交或推送。
- 弯道允许从任一侧入线。模拟 224738 的 LR_MM=19,17 和 G=11000000，合成中间采样，在旧逻辑复现 EDGE 退出。现绕后连续验线至少 8 mm、无断线及突跳时，偏到边缘用灰度朝线修正，内轮停、外轮 22%，最外单路需上拍同侧边缘。纠偏限 200 ms、总验线最多 50 mm。仍需轮均至少 30 mm、每轮至少 15 mm、覆盖率和居中达标才交还循迹。
- REJOIN 延续。原 900 mm 只在搜索时判断，不中断已在进行的对正或验线。900 mm 或 9 秒到达时，最近 250 ms 有连续窄线证据可获一次 REJOIN_GRACE，最多再找线 150 mm 或 1200 ms，先到为准，反复碰线不续期。已开始的验线可按自身限制完成。
- 原普通丢线时序保留。绕后非视觉手段用尽才进入 AVOID=RESCUE（黑匣子 RSCU，新增枚举附在旧值之后），先制动，超声有效且有净空、灰度全白、制动后两帧新有效递增序号才允许 VISION_GUIDE，最高 22% PWM、2000 ms 或轮均 200 mm。见黑暂停视觉，稳定单段灰度纠偏，居中 20 ms 后独立 VERIFY。接近截止时已在制动居中确认的可完成确认再验线。验线通过才计绕障，失败不循环开启视觉。普通绕行、PASS 及其保护、终点、卡死、超声故障等不授权视觉启动，锁停不可重启。
- 实跑 `sh tests/run.sh --arm` 8 组主机测试、引脚检查、双配置 Cortex-M3 编译通过，含两种绕行与两侧入线、重复触线、临界验线、视觉无效/过期、同拍帧拒绝、超声中断、救援里程/时间和失败锁停。`PYTHONDONTWRITEBYTECODE=1 /opt/miniconda3/bin/python3 tests/test_camera_link.py` 合成画面串口测试及 `git diff --check` 通过。
- `python3 build_r08.py --toolchain <STM32CubeIDE 14.3.rel1 tools/bin> --output-dir build/rejoin-fallback-candidate` 成功。**本次已烧录** `小组仓库_astra/小车最新版_R08-FT/build/rejoin-fallback-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，24752 B，范围 [0x08000000,0x080060b0)，复位向量 0x08004799，SHA-256 `31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291`。HEX 校验、连续地址、向量、REJOIN_GRACE/RESCUE 标记通过。旧版 HEX 完好，当时板上为 23496 B 的 directional-rescue-candidate。

### 前轮确定视觉原则（当时未改代码）

- 本轮用户进一步明确视觉只能在非视觉手段用尽时救场。已记录在文件顶部，核对三个工作树状态同上。只更新本交接文件，未访问板端、改源码、编译、测试、烧录、提交或推送。现有板上固件仅普通丢线有视觉保底，绕后丢线仍直接锁停。后续等统一修改指令。

### 前轮对视觉介入范围及弯道入线的复核

- 用户强调弯道影响入线侧，右绕后从最右端进入完全可能，不可据此判错。希望临近回线成功时不要过快锁停，并希望视觉也能兜底绕障后本来要因丢线停车的情况。未发出新的统一修改指令。本轮只读 SSH、核对源码/测试和三工作树状态，仅更新根目录交接文件。未改代码、重编、运行测试、烧录、部署、提交或推送。板上仍是 directional-rescue-candidate。至 live.log 228932 仍是上一轮 LINE_TIMEOUT 锁停，无新黑匣子。
- 复查 src/control.c 的 avoidance_allows_track 和 line_ready_to_track。普通丢线 RECOVERY_WAIT 才调用 VisionRecovery_Step。避障 LINE_TIMEOUT 直接走 AVOID_STOPPED → stop(AVOIDANCE_ERROR)，无视觉保底入口。tests/test_integrated.c 的 test_camera_cannot_restart_failed_bypass 也专门验证锁停后不能重启。224743–745 有 valid=1，224749 VIS=OK off=-31，说明当时有数据，但控制分支不允许使用。不能据此保证视觉一定能救回。
- 候选方案（未实施）：不按入线侧判错，连续可信的单段线走到边缘时先减速循线纠偏，再验证；给临近上限的有效触线或验线一次有总时限及里程上限的延续机会，不能靠反复碰线无限重置。仅在原本会因绕后找线失败而锁停的节点，先刹车等新帧，超声净空且视觉连续有效才限时低速辅助，灰度恢复后回验线。正常循迹、正常避障、对正与验线阶段视觉保持被动，其他故障不走此分支，已经锁停不得自动重启。待用户统一修改时再确定参数和测试。

### 上轮第一障右绕后异常停车的证据

- 用户询问新版为何又异常停车。本轮只读 SSH、核对三个 Git 工作树及源码、折算编码器，仅更新根目录交接文件。未改代码、编译、烧录、提交、推送或更改 RDK。板上仍为 23496 B 的 directional-rescue-candidate。
- 最新一轮为 224592–224749。第一障 224635 CHECK_RAW=1084/215/2711，224680 TURN_RAW=CLR/233/2730 SD=1 LF/RF=200/1881 TRIMS=2 右绕。224701 首条 REJOIN ENC=8574,7891。224708、718、727 三次 ALIGN_STAGE=0 依次 G=00000001、00000011、00000001（右端），224713、731 两次 STAGE=1（全白、00001100），未见 STAGE=2。224733 进入 VERIFY，224738 VERIFY_EXIT=EDGE EXT=0 LR_MM=19,17 G=11000000。均程约 18 mm 就到最左两路（约 -36 mm，超过 ±30 mm），未满足 30 mm 验线距离，退回 REJOIN。224742 再从左端触线，224746–9 STOP AVOIDANCE，G=00000000，FAULT=LINE_TIMEOUT，L/F/R=CLEAR/318/CLEAR，ENC=13323,13238，VIS=OK off=-31；无 VISION_GUIDE。至 225764 停车，未见新黑匣子。
- 依据 src/obstacle_avoidance.c:639–656、746–749、1214–1215，验线失败后保留原找线起点和时限。首次 REJOIN 遥测到首次 STOP 轮均里程约 873 mm，验线退出后约 53 mm，最符合触及 900 mm 上限。首条遥测晚于实际进入时刻，待黑匣子复核。停车后编码器另有增长，不能用最后静止读数替代首条 STOP。
- 对照上一轮 224527–550 黑匣子，三次右绕对正入口均 G=10000000（左端），验线通过，最后 FIN；对应 VERIFY_EXIT=OK 见 223948、224089、224257。最新一轮从右端多次进入。弯道可以导致此差异，不能用入线侧判断姿态或线是否正确。暂不改参数。

### 上轮已烧录及启动检查（11:53）

- 用户已明确确认本次烧录。复核三工作树、候选 HEX 记录校验、地址连续性、复位向量、ALIGN_STAGE 及 SHA-256 匹配。板上新版本 `小组仓库_astra/小车最新版_R08-FT/build/directional-rescue-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，23496 B，SHA-256 `35b01509a8337ca375e3b3f850ae85057336b30db9d1464725da5aa8ee42d0fe`。仅更新根目录交接文件，未再编译、改源码、提交或推送。
- 本次串口为 /dev/cu.wchusbserial1110。/opt/homebrew/bin/stm32flash 识别 STM32F10xxx ID 0x0410 Bootloader 0x22。续接 `stm32flash -c -e 23 -w <上述HEX> -v -g 0x0 /dev/cu.wchusbserial1110` 返回 0，写入 [0x08000000,0x08005bc8)，100.00% verified，0x08000000 启动 done。
- 115200 8N1 只读监听 2.4 s 共 717 字节，开头少量残字节后连续 5 组 WAIT ALL_BLACK G=00011110 ST=TRK、AVOID=FOLLOW FAULT=- L/F/R 全部 NO_ECHO、ENC=0,0，VIS=OK off=127 rx=403→480。RDK 日志此前有断续启动片段，221179–180 出现完整 200 Hz 启动信息。至 221495 仍 WAIT ALL_BLACK G=00011010 ST=AMBIG、ENC=7,1、三路 NO_ECHO、VIS=OK off=127 rx=1167。尚未跑新版。
- 221181–194 为旧版上轮黑匣子，和 211923–212100 的 CHECK 及 TURN 数据吻合，停止编码器 20132,18371 与实时 20137,18376 各差 5 计数。补正前轮判断：左绕后两次短暂 ALGN，14760 ms G=00000001，到 14920 ms G=01010000 返回 REJN；14980 ms G=11000000，到 15040 ms 全白返回 REJN。未进 VRFY，16710 ms 全白 LINETO。不能据此断定已触真赛道或反扫导致偏离。本轮未再调整逻辑。

### 上轮已完成统一修改和测试（本轮已烧录）

- 用户明确“一起修改”。在 astra 现有未提交改动之上更新第一节所列十个文件和本交接文档，无接线改动，未烧录、提交或推送。
- `control.c`、`vision_recovery.c/.h`：正常循迹、40 ms 确认、原 3000 ms PROBE 和避障均不接受视觉差速。持续普通丢线约 3040 ms 后先发制动，进入原 3000 ms WAIT 窗口。只允许全白时两帧严格晚于制动时刻的有效递增序号接管，最高 25%，无效或超过 250 ms 无更新制动。灰度见黑先停止视觉，连续两次有效则交还循迹。等待总时限不延长，约 6040 ms 仍丢线锁存 LINE_LOST。四障后 WAIT 也保留终点优先。AVOID_LINE_TIMEOUT 独立停车，不自动重启。
- `obstacle_avoidance.c/.h`：向内收回赛道轨迹保留。原地对正左绕左转、右绕右转，白底 215、触黑 190，越过中心制动。通常约 77°，大角度斜切按航向缺口扩展、封顶约 137°。取消原约 120° 盲反扫。仅连续至少两拍居中又转过线且失去居中可低速回找，最多约 20°。对正失败依当前航向继续搜索，保留原里程/时限、35 ms 居中及 30 mm VERIFY。首次尝试触中心即刹导致弯道仿真失败，改为越过中心制动后通过。`telemetry.c` 新增 ALIGN_STAGE=0/1/2（向前/同向转正/小幅回找）和 SD、G，去掉宽线暂停误报 VISION_HOLD。README.md 更新实车说明。
- 三个 C 测试文件新增或适配两侧对正、限制反扫、斜切、视觉延后、制动同拍帧拒绝、失效/重放、灰度切换、持续视觉下避障超时停机及末段终点优先。实跑 `sh tests/run.sh --arm` 8 组主机测试、引脚限制和双配置 Cortex-M3 编译全部 PASS。`PYTHONDONTWRITEBYTECODE=1 /opt/miniconda3/bin/python3 tests/test_camera_link.py` 合成画面和模拟串口通过。`git diff --check` 通过。
- `python3 build_r08.py --toolchain <STM32CubeIDE 14.3.rel1 tools/bin> --output-dir build/directional-rescue-candidate` 成功。新 HEX 数据 23496 B，地址 [0x08000000,0x08005bc8)，SHA-256 `35b01509a8337ca375e3b3f850ae85057336b30db9d1464725da5aa8ee42d0fe`。新旧 HEX 校验和、地址连续性、复位向量检查通过。上次烧录 11:31 的 scan-finish-candidate 23028 B，SHA-256 `4af3c3be3f92e8626674ab9a5f4e21c8c5719e0be6db6bfc0e9f301aaa40bc40` 未被覆盖。

### 前轮板上旧版逻辑核对（下述历史均早于本次修改）

- 用户明确设计意图：只有无视觉方案已经要因丢线停车时才允许视觉辅助回线，其他阶段不干预。本轮只读检查 astra 固件代码、构建参数及既有集成测试断言，核对 23028 字节候选 HEX 的 SHA-256 与前次烧录一致。仅更新本文件；三工作树状态同上，未编译、运行测试、改代码、烧录、提交或推送，未操作 RDK。
- **当前实现与预期不完全一致**。build_r08.py 5 ms 调度。control.c:368–428 普通循迹丢线确认 40 ms 后进入 RECOVERY_PROBE，此时 vision_recovery.c:12–53 允许两帧有效新序号的视觉数据接管差速（限 25%）。无视觉时同一阶段沿先前轮速比例前探。连续 2 拍有效灰度交还循迹。若一直全白，约 3040 ms 进入 RECOVERY_WAIT 刹停并清空视觉状态，再等 3000 ms 才锁存 LINE_LOST。WAIT 期间视觉不接管。正常循迹、避障动作、避障回线和终点判定不依赖摄像头决策，AVOID_LINE_TIMEOUT 不进普通丢线恢复。tests/test_integrated.c:263–328 覆盖此时序。
- 前轮 211979 PROBE→211985/89/93 VISION_GUIDE（AVOID=FOLLOW）→211999 PROBE→212002 TRACK 是提前干预的实例，无法据此断定视觉导致出界。候选方向：保持原有非视觉前探动作不变，持续丢线到本应进入 WAIT 的时刻再考虑限时视觉救援，避障超时等故障保护独立保留，等待用户统一修改指令。

### 前轮异常偏离实车记录

- 用户反馈「最新的一次，异常偏离赛道」。仅更新本文件，SSH 只读 RDK 日志、核对代码和 Git、折算编码器，未改源码、编译、烧录、推送或操作服务。板上仍为 23028 字节 scan-finish-candidate。三工作树状态同第一节。
- 对应 211923–212100 这轮。RDK 已出现图像分析和发帧，STM32 实际收到 VIS=OK，不能再按纯日志模式分析。211967/73 右测距 222→164 mm，未见此处进入 CHECK。211976 TURN_RIGHT → 211979 PROBE → 211985/89/93 VISION_GUIDE（off=+81/+7/+6）→ 211999 PROBE → 212002 TRACK。按两轮编码器均值，前探至重回 TRACK 约 508 mm，三条引导记录首尾约 368 mm，非精确轨迹。是否误识别或已偏离主线尚无现场证据。
- 随后 212023 CHECK_RAW=CLR/221/2961，212061 TURN_RAW=CLR/CLR/255 SD=-1 LF/RF=65535/222 TRIMS=2，超声选左绕。212077–94 多次 REJOIN，未见 ALIGN、VERIFY 及退出遥测。212098–100 STOP AVOIDANCE，G=00000000、LINE_TIMEOUT，首条 REJOIN 至首条 STOPPED 编码器均程约 887 mm，接近 900 mm 上限。避障阶段 TURN_LEFT 字样可保留先前转弯状态，不能据此判断摆头。11:40:33 读至 212869 仍停车，待下次复位黑匣子补证。
- 前轮 207995–208062 已配对黑匣子 209591–209604，确有两次 ALGN，分别 G=10000000、00000011，最终全白。另有 211869–211881 为上一跑旧记录，不与本轮混用。候选排查：区分避障前灰度丢线/视觉前探走偏和绕后搜索轨迹未碰线，暂不假定视觉导致出线，不改参数。

### 前轮第一障左绕记录

- **新版赛道采样：第一障左绕后触线摆头、出线停车**。用户提出「往哪方向绕就往哪方向回线」。本轮只读 SSH、核对源码与 Git、折算编码器并更新根目录 SESSION_CONTEXT.md，未改代码、未编译/烧录/推送、未改 RDK。三工作树状态如第一节。板上仍为 23028 字节 scan-finish-candidate。
- 最近一次实时段 207995–208062：208020 CHECK_RAW=959/CLR/190，208024 TURN_RAW=940/CLR/119 SD=-1，左绕。208035 在 PASS 中提前校验因 GAP 退出，208039 REJOIN。208049/52/55 的 ALIGN→ALIGN→REJOIN 编码器分别为 13520,11324 → 13147,12128 → 13946,11113。按轮周 151、869/876 计数、轮距 147 mm 折算，相邻遥测间先左转约 79°、后右转约 122°，只能作为趋势，非精确车头实测。208060–62 STOP AVOIDANCE、G=00000000、LINE_TIMEOUT。11:35:36 读到 209339 仍停车，尚无本次复位黑匣子，首次触线灰度和精确超限分支待查。
- 前一次 207759–207830，复位后黑匣子 207950–207963，同为左绕。三次 ALGN 入口 G=10000000、00011100、00001100，未进 VRFY，最终全白 LINETO。不要将这些掩码套在后一轮。
- 现有 src/obstacle_avoidance.c 1041–1062 已按绕行方向做第一段约 77° 扫描，未锁线后反扫约 120°。候选方案（未实施）：接近原线时仍向内收，触线对正时左绕优先左转、右绕优先右转；按黑线位置趋势减速锁线，先抑制大幅反扫，必要时只在最近有效位置附近小幅回找，保留避障、里程、时间和丢线停车。摆头与失锁的先后关系尚需更多轮次验证。

### 前轮已烧录及启动验证（11:31）

- 用户明确要求「烧录吧」，已执行本次授权。**当时板上版本** `小组仓库_astra/小车最新版_R08-FT/build/scan-finish-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（选边、接近障碍减速复测、终点识别与回线纠偏），23028 字节。SHA-256 `4af3c3be3f92e8626674ab9a5f4e21c8c5719e0be6db6bfc0e9f301aaa40bc40`，Intel HEX 记录校验和、地址连续性、SP 0x20005000、复位向量 0x080041a5 与 CHECK_RAW/TURN_RAW/VERIFY_EXIT 标记已核实。
- `/opt/homebrew/bin/stm32flash /dev/cu.wchusbserial1130` 识别 STM32F10xxx ID 0x0410、Bootloader 0x22。续接 `/opt/homebrew/bin/stm32flash -c -e 23 -w <上述HEX> -v -g 0x0 /dev/cu.wchusbserial1130` 退出码 0，写入 [0x08000000, 0x080059f4)，100.00% verified，0x08000000 启动成功。
- Mac 115200 8N1 只读监听 2.4 秒共 627 字节，开头少量残字节后连续 5 组 WAIT ALL_BLACK G=00011110 ST=TRK、AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0、VIS=TIMEOUT(rx=0,bad=0)。RDK X5 live.log 206382–206383 出现 R08-FT 200 Hz 启动信息，206427 END BLACKBOX 及之前是旧轮次回放。11:31:02 读至 206529，等待起跑。新版数据请从此后首次 TRACK 配对。
- 本轮仅写入已编译的固件和更新根目录 SESSION_CONTEXT.md，未改源码、未重编译、未改接线、未改 RDK、未提交或推送。三工作树已复核，状态见第一节。

### 前轮协作约定（以下为历史状态）

- 本轮只更新项目根目录 SESSION_CONTEXT.md，复核三个 Git 工作树状态与上节一致。未更改源码、编译、烧录、提交或推送，未操作 RDK。板上仍为 22048 字节回线纠偏版，23028 字节本地候选暂存，方案未定稿。
- 采样待汇总项包括第二障同侧绕行、末障碰撞、终点出界后才停，以及另几轮不同障碍后的 LINE_TIMEOUT。后续用日志行号和本轮首次 TRACK、停止及下次启动导出的黑匣子配对，区分用户观察、日志事实和推断。上次已读至 live.log 204465 行。

### 前轮分析和本地候选（现已按用户要求烧录）

- 用户反馈第二障偏左却向左绕、末障先撞后避、越过终点未刹停，冲出赛道后自行停车。重点分析 RDK `~/vision_assist/live.log` 200899–201239 及对应复位后黑匣子 202757–202799。只读 SSH，RDK 未修改。板上仍为上轮 22048 字节回线纠偏版，本轮无烧录授权，未擦写、commit、push。
- 该轮四次校验均最终回 FOLLOW。第一障 200949 `VERIFY_EXIT=OK EXT=1`。第二障 t=27390 SCN F=193 E=14360,14457，t=28960 T_OUT SD=-1 R=238 E=13971,14297，按轮周、编码器及 147 mm 轮距估算相对扫描起点仍偏左约 15°。238 < 250 会使右侧不满足通行条件。扫描过程两次遥测见 R184、L216，未记录最终 LF/RF，不可当作最终值。末障实时 F486→CLEAR，t=45130 CHK 右37，t=45290 T_OUT 右27，正前均 CLR。第四障先 OFFSET、LIMIT 再 OK。t=57820 FIN G=11111111 为用户确认的出界后停车，真实过线时灰度未记录。
- 后续不同轮次也有回线超限（203026–203040 第一障，203487–203506 第二障，203665 后第三障前两次已回线但最后 LINE_TIMEOUT 全白，11:26:07 已读至 204465）。不与上述四障轮次混用。
- 本轮改动 astra 下 `src/obstacle_avoidance.c/.h`、`src/control.c`、`src/telemetry.c`、`tests/test_integrated.c`、`tests/test_obstacle_avoidance.c` 及本文件。未更改超声轮询或接线。回正刹停 75 ms，偏航轮差超过 18 mm 时最多两次短修正，等三路新样本后选边；两前扇区均 ≤250 mm 且可通行时比较差值门槛由 80 调至 25 mm，保留侧方净空判定。新增 CHECK_RAW、TURN_RAW、SD、LF/RF、TRIMS 诊断。
- 常规 FOLLOW 前向 ≤550 mm 限速，回波转 CLEAR 且航向变化小则保留最多 1100 ms，侧向 ≤200 mm 或按里程推算剩余 ≤180 mm 刹停复测，不凭推算直接绕行。四次 AVOID_RESUME_TRACK 后，在满足起跑 10 s、累计跟线 300 ms、避障结束 1 s 等条件时，普通循迹 PWM 限 220，允许 PROBE 辨线，新增连续 6 路黑 10 ms 或 10–60 ms 相邻重叠宽黑段扫过中间并覆盖八路；保留原 7/8 逻辑与前段保护。
- `git diff --check`、`sh tests/run.sh --arm` 全部通过（引脚检查、8 组、双 Cortex-M3 配置）。含镜像回正、瞬断减速/里程复测/真空旷释放、斜过终点及弯道/分裂干扰。临时 C 程序验证新增遥测格式。用下文同一 GNU 工具链 `python3 build_r08.py --toolchain .../tools/bin --output-dir build/scan-finish-candidate` 成功。**本地暂存，未定稿** `小组仓库_astra/小车最新版_R08-FT/build/scan-finish-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex` 23028 字节，HEX 校验通过，SHA-256 `4af3c3be3f92e8626674ab9a5f4e21c8c5719e0be6db6bfc0e9f301aaa40bc40`。11:27 Mac 未见 CH340。

### 前轮烧录记录（Codex 11:18）

- 用户明确确认本次烧录。已完成回线纠偏版写入和启动检查。板上为 `小组仓库_astra/小车最新版_R08-FT/build/rejoin-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，非 build 根层旧版。SHA-256 `bfd45eca0fb6685305c5ed2df0c4b3ebc246a2270738a8539f954a1ff9a91234` 与上轮一致，已核对 Intel HEX 校验和、地址连续性、初始 SP 0x20005000、复位向量 0x08003ec1、VERIFY_EXIT 标记。
- Mac 识别 `/dev/cu.wchusbserial1130`，最初握手失败，提示 BOOT0 + RESET 后重试成功。沙箱外运行 `/opt/homebrew/bin/stm32flash /dev/cu.wchusbserial1130`，识别 STM32F10xxx Medium-density ID 0x0410，Bootloader 0x22。续接命令 `/opt/homebrew/bin/stm32flash -c -e 22 -w <上述HEX> -v -g 0x0 /dev/cu.wchusbserial1130` 返回 0，22048 字节，写入区间 [0x08000000, 0x08005620)，100.00% verified，启动 0x08000000 done。
- 只读串口 115200 8N1 监听 2.4 秒收到 627 字节，开头少量残字节后 5 组 WAIT ALL_BLACK G=00011110 ST=TRK、AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0、VIS=TIMEOUT(rx=0,bad=0)。RDK X5 live.log 第 199455–199456 行确认 SONAR AVOIDANCE | R08-FT 和 200 Hz，199481 行 END BLACKBOX 是旧数据结束，199578–199580 行与 Mac 一致（11:18:03）。本次新固件尚无跑车验收。
- 本轮仅更新根目录 SESSION_CONTEXT.md，三工作树分支、提交及未提交改动如第一节，无 commit/push，RDK 脚本及服务未改，无新接线修改。未重新编译，使用上轮通过测试的同一候选文件。

### 回线纠偏版开发与测试（Codex 11:14）

- 用户补充：现场大概已经回到赛道，未注意具体姿态。针对日志可复现的偏差退出路径，已做本地候选修复，**未烧录、未改接线、未更改 RDK、未提交或推送**。11:11:47 只读复查 RDK 至 198009 行仍为 WAIT ALL_BLACK，未发现新一轮跑车。11:14 Mac 未列出 cu.wch 或 cu.usb 串口。
- 本轮修改 astra 下 `src/obstacle_avoidance.c`、`src/obstacle_avoidance.h`、`src/telemetry.c`、`tests/test_rejoin.c` 及根目录本文件。其余两个测试文件是接手前已有改动。超声时序不变。
- 仅在 REJOIN 来源的 VERIFY 满足原有 30 mm 距离、覆盖率、单轮各 ≥15 mm 等要求，且滚动期间未丢线、偏差绝对值在 (18,24] mm 时，继续原有差速纠偏至总计 50 mm 或额外 200 ms（先到即退回）。额外段须连续两帧回到 ±18 mm 才恢复循迹。丢线、分裂、宽线、超声近障等仍中止；原 900 mm 搜线里程与 9 s 时限不重置。该修复只针对一种可能原因，实车有效性未验证。
- 新增退出遥测 `VERIFY_EXIT=<原因> EXT=<0/1> LR_MM=<左右轮> G=<CH1..8>`，在实时串口日志查看，未改变黑匣子格式。OK 表示成功，LIMIT 表示额外纠偏到限，WHEEL 表示单轮行程不足，OFFSET 表示偏差未获额外纠偏，INTERRUPT 表示采样中断，RANGE 表示近障。
- 先在原逻辑执行新增的模拟回线测试，late_stripe 断言失败，修改后 `git diff --check` 和 `sh tests/run.sh --arm` 通过（引脚保护、8 组测试、双配置 Cortex-M3 编译）。临时 C 模拟串口实测 OK EXT=1 LR_MM=32,32 G=00011000、LIMIT EXT=1 LR_MM=50,50 G=00000110。以上皆为软件测试。
- 在 `小组仓库_astra/小车最新版_R08-FT` 运行 `python3 build_r08.py --toolchain /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.macosaarch64_1.0.0.202602081740/tools/bin --output-dir build/rejoin-candidate` 成功。**候选文件** `build/rejoin-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex` 数据 22048 字节，HEX 记录校验通过，SHA-256 `bfd45eca0fb6685305c5ed2df0c4b3ebc246a2270738a8539f954a1ff9a91234`。原 21480 字节版本保留，注意路径不同。

### 交接及赛道日志分析（Codex 11:10）

- 用户要求接手调试并读取**最新一次赛道异常停车**。本轮只更新根目录 `SESSION_CONTEXT.md`，未改仓库源码、接线、板端服务，未擦写 STM32、未 commit、未 push。Git 状态按本地跟踪引用核对，未 fetch。
- `小组仓库_astra/小车最新版_R08-FT` 执行 `git diff --check`、`sh tests/run.sh --arm` 通过（引脚检查、8 项单测、两种 Cortex-M3 对象编译）。`pa6_sonar.c` 已是 40000/37500 µs、4000 mm。10:58 生成的 HEX 校验和有效，数据 21480 字节，SHA-256 为 `5a7ec71aa4404a3449cac4dea37b2a4021417ac16a00f251c292fe03dde913e3`。烧录成功来自上轮交接记录，本轮未读回比对。
- 用户确认早先 STM32 尚未上电，`live.log` 172068 后大量启动横幅截断仅见于该时段。上电后恢复正常遥测。196403–196422 黑匣子是前一轮（起步 L/F=34/46），不要混作用户指定的最新赛道轮次。
- **最新赛道实测**：RDK `~/vision_assist/live.log` 196454–196567 从 TRACK 到首次 STOPPED 共 37 条 AVOID 遥测，未记录 F=NO_ECHO。196690–196714 是随后启动时导出的本轮黑匣子。截至 11:09:26（197138 行）无更新的跑车记录，正在 WAIT ALL_BLACK，RDK 为 NO-CAM 模式。
  - 5.13 s 起跑，首次绕障 10.27 s VRFY → 10.46 s FLW 成功。第二次绕障 16.36 s REJN E=15984,16346，18.78 s ALGN G=00000011，19.34 s VRFY G=00110000 E=21709,20899，19.55 s REJN G=00000110 E=21800,21130，19.56 s STOP F=LINETO G=00000110 E=21809,21135，L/F/R=1727/2276/CLR。时间为启动后黑匣子时间，量化至 10 ms。
  - 按 control.c 轮周 151 mm 及 build_r08.py 每转 869/876 计数，左右轮分别整除再取平均，进入校验时约 890 mm，退回时约 918 mm，停车时 919 mm。`resume_search()` 保留原始里程，`obstacle_avoidance.c` REJOIN 达 900 mm 即触发 LINE_TIMEOUT。仅过约 3.2 s，未到 9 s 时限。
  - 本轮用临时 C 程序包含 tests/test_rejoin.c 并链接 src/line_follow.c、src/obstacle_avoidance.c，调用真实灰度解码与状态机。模拟校验累计 29 mm 后再走 1 mm，偏差 +24 mm（00000110）退回 REJOIN，在 918 mm 后下一拍停车；对照 +12 mm 则 FOLLOW，+24 mm 但仅 888 mm 则仍 REJOIN。该实验验证可行路径，不能还原每个 5 ms 周期，校验退出具体分支尚未记录。

### 前序工作记录（Antigravity，截至 11:01）

1. **已完成 `origin/astra`（`9af7c2a`）与本地优化（`fcc5ffb` + 3 项改动→`a530ed9`）的增量合并，生成 `e0ba785`（未推送）**；
   - **保留我方全部实车优化**：[control.c](小车最新版_R08-FT/src/control.c) 的 `PROBE_PWM_PERCENT = 25`、`FINISH_ARM_AFTER_MS = 10000`、`FINISH_POST_AVOID_MS = 2500`、`FINISH_CONFIRM_MS = 10`、`finish_bar_seen()`（`>= 7/8` 路黑）；[obstacle_avoidance.c](小车最新版_R08-FT/src/obstacle_avoidance.c) 的侧向近障记忆（`SIDE_NEAR_MEM_MM = 240` / `SIDE_MEMORY_MS = 450` / `SCAN_SIDE_SKIP_MM = 220`）、`SCAN_MIN_FRONT_MM = 115` 与实车提速档位（`REJOIN_PWM = 235`、`ALIGN_ADVANCE_PWM = 220`、`SHIFT_OUT_PWM = 230`、`DRIVE_PWM = 255`、`OPEN_PASS_PWM = 265`、`REJOIN_HEADING_PWM_LIMIT = 85`、`HEADING_GAIN = 7`）。
   - **吸收队友 `9af7c2a` 核心改进**：统一移除旧版 `PA6`/`R03`/`CH1_IS_LEFT=0` 引脚代码；[line_follow.c](小车最新版_R08-FT/src/line_follow.c) 引入 `line_mask_split()` + `nearby_run()`；[obstacle_avoidance.c](小车最新版_R08-FT/src/obstacle_avoidance.c) 引入 `TEXT_BLANK_MS = 45 ms` 消隐、斜切横线 `BAND_MIN_MM = 12`..`BAND_MAX_MM = 36`、居中稳态 `centered_long_enough()` 与 `AVOID_VERIFY` 滚动 30 mm 校验+`resume_search()` 回退（取代原先的 `AMBIGUOUS_REJOIN_FRAMES` 与 `retry_rejoin_from_align()`），并同步将 `VERIFY_PWM` 由 `180` 调至 `220` 以防实车垫上校验段拖滞。
   - **完整验证通过**：
     - `sh tests/run.sh --arm`：pinout guards、全部 8 项单测（`auto`、`integrated`、`line_follow`、`obstacle_avoidance`、`rejoin`、`vision_uart`、`pwm`、`pin_check`）以及两种 Cortex-M3 clang 目标编译全部 `PASS`。
     - `python3 build_r08.py --toolchain .../tools/bin`：0 警告编译生成新版 [line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex](小车最新版_R08-FT/build/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex)（`59K`）。
2. **合并版新固件已完成烧录并运行验证通过**：
   - 使用 `/opt/homebrew/bin/stm32flash` 通过 `/dev/cu.wchusbserial1140` 写入 `21324` 字节，`0x08000000`–`0x0800534c` **100.00% 校验通过**，并从 `0x08000000` 启动。
   - 串口 `115200 8N1` 只读监听 2 秒，确认持续输出：`WAIT ALL_BLACK G=00111110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`。
3. **RDK X5 开机自启与网页看板已配置并验收通过**：
   - 在开发板端创建并启用 `vision-assist.service`（`systemd`，`enabled`），以 `sunrise`（附加 `dialout video` 组）运行 `vision_pipeline.py --device 0 --serial /dev/ttyS1 --preview-port 8080 --print-stm32`，监听 `0.0.0.0:8080` 并追加输出到 `~/vision_assist/live.log`；实测已接收 STM32 遥测（`WAIT ALL_BLACK`、`AVOID=FOLLOW`、`VIS=TIMEOUT`）。
   - 已在浏览器中打开 `http://172.20.10.2:8080/` 实时联调看板并核验页面正常显示与刷新。
4. **已完成两轮实车问题的代码修复、全套测试、重编译与烧录验证（未 commit/未 push）**：
   - **防止无障碍误避障出线**（[obstacle_avoidance.c](小车最新版_R08-FT/src/obstacle_avoidance.c)）：`check_obstacle()` 在中值三向均通畅（`front_now > 275 && left >= 250 && right >= 250`）时不进 `AVOID_SCAN`；`scan_in_place()` 回正后若 5 扇区全通畅且无近期近障记忆，直接退回 `AVOID_FOLLOW` 取消避障。
   - **修正 `SCAN` 侧向超声几何防止同侧避障**（[obstacle_avoidance.c](小车最新版_R08-FT/src/obstacle_avoidance.c)）：`-48°` 左扫时不再把 `-78°` 左后杂波写入 `scan_left_side_mm`，改用此时指向 `-18°` 的右超声增强 `scan_left_front_mm`；`+48°` 右扫同理，避免扫漏柱子或侧后方干扰选错边。
   - **修复 `AVOID_VERIFY` 惯性秒退与弱纠偏**（[obstacle_avoidance.c](小车最新版_R08-FT/src/obstacle_avoidance.c)）：新增 `VERIFY_SETTLE_MS = 45 ms` 刹车静置期后再锁定起点里程，并允许单拍 `1 mm` 微抖；同时将校验期纠偏改为对称加减（`error_mm * 4.0f`，限幅 `±100`）。
   - **测试与编译结果**：`sh tests/run.sh --arm` 全部 8 项单测（含新增 3 项针对性回归用例）+ pinout guards + 双配置 Cortex-M3 编译全部 `PASS`；`python3 build_r08.py --toolchain .../tools/bin` 0 警告编译生成新版 [line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex](小车最新版_R08-FT/build/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex)（`59K`）。
   - **烧录与串口启动验证**：通过 `/dev/cu.wchusbserial1130` 使用 `/opt/homebrew/bin/stm32flash` 写入 `21488` 字节（`0x08000000`–`0x080053f0` **100.00% 校验通过**）并从 `0x08000000` 启动；串口 `115200 8N1` 只读监听 2 秒确认持续输出 `WAIT ALL_BLACK G=00011110 ST=TRK`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=-14,13`、`VIS=TIMEOUT(rx=0,bad=0)`。
5. **已分析最新两轮上赛道日志（`153010..153179` 撞后避障+`ALIGN` 摆头停机，以及 `154263..155050` 第 1 障成功通过、左弯侧回波触发与 `60 ms` 反转滑行秒退）并完成针对性修复与重编译（该加速版随后已被第 6 项稳定版替代）**：
   - **提速超声波轮询防撞后才避**：[pa6_sonar.c](小车最新版_R08-FT/src/pa6_sonar.c) 将 `SLOT_US` 由 `40000` 降至 `22000`、`ECHO_TIMEOUT_US` 由 `37500` 降至 `16000`、`MAX_RANGE_MM` 设为 `2500`，使正前采样周期由 `80 ms -> 44 ms`、左右侧向由 `160 ms -> 88 ms`。
   - **升级 `AVOID_VERIFY` 自适应刹停静置与 `ALIGN` 锁线窗口**：[obstacle_avoidance.c](小车最新版_R08-FT/src/obstacle_avoidance.c) 在 `travel_twice == 0` 阶段允许 `45..100 ms` 自适应等待倒转轮真正停稳（消除 `t=27340..27390` `-245` 反转惯性滑行 `-18 mm` 在 50 ms 时触发 `dl < 0` 秒退）；`ALIGN_TURN_PWM` 由 `245 -> 230`、`ALIGN_CURVE_LOCK_YAW_MM` 由 `2200 -> 2500`（`~143°`，消除 `126°..137°` 弯道锁线死区）。
   - **测试与编译**：`sh tests/run.sh --arm` 全部 8 项单测（含新增 `test_verify_waits_for_65ms_reverse_inertia_settle`）+ pinout guards + 双配置 Cortex-M3 编译全部 `PASS`；`python3 build_r08.py --toolchain .../tools/bin` 0 警告生成新版 `.hex`（`59K`）。
   - **烧录与串口启动验证**：通过 `/dev/cu.wchusbserial1130` 使用 `/opt/homebrew/bin/stm32flash` 写入 `21480` 字节（`0x08000000`–`0x080053e8` **100.00% 校验通过**）并从 `0x08000000` 启动；串口 `115200 8N1` 只读监听 2 秒确认持续输出 `WAIT ALL_BLACK G=00111110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`。
6. **已定位「轮子一卡一卡」根因并立即恢复稳定超声时序（上轮记录已烧录）**：
   - **日志实证**：`live.log` `168849..168889` 在跑车过程中连续 7 次出现 `F=NO_ECHO`（`PA6_SONAR_FAULT`），`168493..168502` 亦有同样现象。原因是上一版把 [pa6_sonar.c](小车最新版_R08-FT/src/pa6_sonar.c) 的 `SLOT_US` 压到 `22000`（前向超声每 `44 ms` 重触发一次），低于 HC-SR04 硬件无回波保持/复位周期（`~38–50 ms`），导致频繁报 `F=NO_ECHO`，进而触发 `ranges_ready() == false` 整车急刹卡顿，并顺带在 `AVOID_VERIFY` 期间触发 `interrupted` 误回退 `PASS`。
   - **修复与验证**：已将 [pa6_sonar.c](小车最新版_R08-FT/src/pa6_sonar.c) 完整恢复为经验证的原版稳定时序（`SLOT_US = 40000`、`ECHO_TIMEOUT_US = 37500`、`MAX_RANGE_MM = 4000`），保留 `obstacle_avoidance.c` 中的自适应 `AVOID_VERIFY` 刹停静置、`ALIGN_TURN_PWM = 230`、`ALIGN_CURVE_LOCK_YAW_MM = 143°` 等修复；`sh tests/run.sh --arm` 全部 8 项单测与 Cortex-M3 编译 `PASS`，`python3 build_r08.py --toolchain .../tools/bin` 0 警告生成新版 `.hex`（`59K`）。
   - **烧录与串口启动验证**：通过 `/dev/cu.wchusbserial1130` 使用 `/opt/homebrew/bin/stm32flash` 写入 `21480` 字节（`0x08000000`–`0x080053e8` **100.00% 校验通过**）并从 `0x08000000` 启动；串口 `115200 8N1` 只读监听 2 秒确认持续输出 `WAIT ALL_BLACK G=00111110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`。

---

## 三、当前未解决的问题 / 阻塞点

- STM32 已烧录 MAP3.1 并回读通过，RDK 已配套更新至 MAP3.1，辅助模式，待机。 尚未验证带载转角、后方包络、定位误差及整圈效果。

## 四、下一步待办与物理核验项

1. 保持电机断电，车轮架空，灰度离开全黑，拔掉 USB 下载线后恢复 JP1 和正常供电。先核实三路超声、灰度、编码器和车尾净空。连续全黑 5 秒会发车。无需再次烧录。
2. 以 联调/2026-12-14/MAP3.1/验收说明.md 为准。先观察，再空场测试辅助的断通信制动、近障复测、13% 至 19% 起转、分段转角、灰度优先和验线重试。测有无相机，固定摆位和电量复跑三趟，核实第四障、四障与少障终点，记录同趟侧拍、遥测、录像和交还后至少 0.8 秒。新症状先汇总。
3. 以下为历史资料，旧五级救援与早期部署待办已失效。

- **历史核验参考（以下为更早轮次留存记录）**：
  1. 刷新实时看板 `http://172.20.10.2:8080/`，确认当前启动为 `观察模式`、5 级门控栏与主要拦截原因正常显示；保持动力关闭、车轮架空、灰度离开全黑区域后按 STM32 `RESET`，确认 `WAIT` 恢复、开关解锁。
  2. **架空方向核验**：切到网页 `视觉模式`，仅触发授权条件或对照观察建议，核对左右偏差时轮差转向与编码器计号方向正确，且切回/灰度触黑立即停发。
  3. **地面标定独立复核**：实测核对 `ground-arc2.json` 的独立地面点误差与车体几何参数（轮距 `147`、灰度前伸 `71`、起跑轴心 `110`、超声前伸 `95`），确认无误后再决定是否将 `verified_on_mat` 置为 `true` 开放 `MAP/SWEEP/SPIN`。
  4. **无障碍空场分段实测**：先停障外空场测试 `SWEEP`（19% 转速、101° 限位）与 `SPIN`（356° 限位、漂移与旋转净空中断）、通信断线停刹与灰度抢回，通过后再恢复赛道四障联调。

- 刷新实时页，确认观察模式和相机机位未动。保持动力关闭、驱动轮架空、离开全黑区域复位，确认 WAIT 恢复。下一趟记录沿行驶方向真实摆位，核对每次绕行只有一个点、四段左右是否正确，尤其第三个暗色障碍及摇头。保留同趟侧拍、地面实测位置，按症状先汇总，不自行改控制或烧录。以下为历史核验清单。

- 先保持动力关闭、驱动轮架空、灰度离开全黑，再按 STM32 RESET。复核启动和 WAIT 日志恢复、模式开关解锁、默认观察，不要误起跑。按用户选择测试视觉模式，检查授权前无有效建议、授权后 GUIDE / PWM、HANDOFF，故障后仅保留末组，正常终点不静默。后续若用户明确确认烧录，先说明 arc2-quiet 同时包含之前尚未上车的 ARC2 终点判定，核对目标版本后再操作。

- 最新安排优先。先移走纸和尺，保持相机固定，刷新看板，按同摆位复跑一趟，终点外留足缓冲和人工停机余地，本次仍为纯底层操车。停车等约 5 秒后检查新录像的 raw_frame、age_ms、切换标注、定位断点、弯道、障碍侧别和终点。用户说症状只汇总，后续再决定是否授权烧录。下列为历史计划。

1. STM32 已烧录，无需再刷。保持电机断电、架空、灰度远离全黑起线，拔 USB 下载线后再恢复 JP1 和正常供电。用已知距离的目标分别复核左前右测距、灰度和编码器，再做行车测试。全黑 5 秒会起跑。RDK 已部署。下一步维持 observe，确认发车后 NAV2 帧率、起点定位、录像及回放，冷启动时复核自启。live 可在网页切换。full 不通过网页开放。
2. 固定机位实测至少 6 组地面点，独立点复核。检查左右轮方向、轮周 151、轮距 147、每转 869/876、灰度前伸 71、起点轴心偏置 110、超声前伸 95 mm 和方向，以上均须核实。对照起点、三段门、终点的实际误差，图案、金色障碍、骆驼、门架误报与去重，换趟清空。核实后才用 verified_on_mat=true，禁止使用测试标定上车。
3. 同一摆位趟间停车拔插，依次无相机、observe、live、full 分项 --disable 对照。看第二障前 5 秒至停车后 3 秒，左右绕、同侧边缘反复入线、斜穿、长笔画、真弯、833 退化样本、重复避障、四障和终点。记录 CHECK_RAW、VERIFY_EXIT、GUIDE、NAV2、RESCUE_EXIT、HANDOFF 后 0.8 秒及更长循迹，另拍侧面验证盲区。对齐录像、重放事件跳转，核查无相机、存储满、掉电恢复。
4. 受控空场单独验证旋转，测 19% 能否起转、打滑、真实角度、制动余量、漂移和后方盲区，模拟掉帧/拔线、超声受阻、错误方向、卡轮、无候选、灰度抢回、反复触线不重置上限、停车不自启。通过后才完整实跑。新症状先汇总，STM32 Atlas 从 live.log 第 386969 行起，新 RDK 服务从约 388230 行起，排除 BB 重放，未经要求不逐次改、不推送。

### 2026-12-13 20:18 Codex 侧会话 · RDK 下载链路补充
- 小组仓库 feat/rdk-vision a7ecdf1，视觉脚本及本地设计、缓存等改动保留。小组仓库_视觉联调 feat/r08-ft-vision-uart d60f877 干净。两者与本地跟踪引用一致，未推送。本侧未同步视觉代码。
- 新增联调/RDK烧录/isp.py 和 README.md，scp 部署至 RDK ~/stm32-isp/isp.py。stm32flash 只读识别 ttyUSB0，ID 0x0410，Bootloader 0x22。isp.py check 对 rejoin-fallback-candidate 的 HEX 两端 SHA256 一致，24752 字节，25 页。
- 该侧会话当时仅只读识别。随后本会话经用户确认完成实际烧录，见第二节。
