# 会话上下文同步（SESSION_CONTEXT）

- **最后更新时间**：2026-12-13 12:55（CST / UTC+8）
- **当前执行 Agent**：Gemini（按用户要求将 `./Agents.md` 与 `./SESSION_CONTEXT.md` 纳入 `astra` 分支 Git 追踪并转换为相对路径，供队友与各 Agent 共用；同时已完成 RDK X5 双热点 `HUAWEI Mate 50 Pro` / `荣耀Magic8 Pro` 开机自动连接配置）

> **当前协作约定（用户明确要求）**：多轮跑车期间，每次收到症状只读日志、按轮次汇总现象与证据、分析原因并提出备选方案，不逐次修改代码、编译或催促烧录。等用户明确表示可以统一修改后，再综合处理。烧录仍需单独明确确认。


> **用户确认的视觉介入原则（已实现、烧录并推送，用户反馈实车效果好）**　普通循迹和绕障后回线都应先用尽非视觉手段。只有在拔掉摄像头就只能因丢线停车的节点，才可让视觉救场。仍能靠灰度、编码器找线、纠偏、对正或验线时，视觉不得影响控制。找回线即交还灰度。终点和其他故障停车不触发救援。

---

## 一、代码与 Git 状态

- **项目根目录**：`<项目工作目录>`
- **远程仓库**：`https://github.com/R0715/-project.git`

### 1. `astra` 工作树（`小组仓库_astra`）
- **当前分支** `astra`，本地 HEAD、origin/astra 和 GitHub `refs/heads/astra` 一致，均为 `527359e2c54e529082d9e4bf75e9ccc8d7978450`。本次快进推送 9af7c2a..527359e，包含前置 fcc5ffb、a530ed9、e0ba785 及本次新提交 527359e。无已跟踪文件改动，未暂存其他文件。
- **实车版本** `527359e` 的提交标题为「astra: 优化弯道回线纠偏与丢线视觉救援（实车测试效果好）」。本次提交 11 个文件，包括小车最新版_R08-FT 下的 README.md、src/blackbox.c、control.c、obstacle_avoidance.c/.h、telemetry.c、vision_recovery.c/.h 和 tests/test_integrated.c、test_obstacle_avoidance.c、test_rejoin.c。
- **未追踪生成目录**：`小车最新版_R08-FT/build/`（根层保留 10:58 旧版，build/rejoin-candidate/ 为上版，build/scan-finish-candidate/ 为前版，build/directional-rescue-candidate/ 为上次 23496 B 版本，**当前板上为 build/rejoin-fallback-candidate/**）、`小车最新版_R08-FT/rdk/__pycache__/`。

### 2. 主仓库（`小组仓库`）
- **当前分支**：`feat/rdk-vision`（基线 `a7ecdf1`，与本地跟踪引用一致，本地含 `算法/视觉辅助/vision_pipeline.py` 与 `mjpeg_server.py` 同步改动，未 commit）。
- **已原样保留的无关本地文件**：`.DS_Store`、`车架/.DS_Store`、`车架/3D打印/README.md`、`固件/`、`算法/视觉辅助/__pycache__/`、`车架/3D打印/*.3mf`、`车架/3D打印/.DS_Store`、`车架/3D打印/V18支架装配示意.png`、`车架/车架装配.dwg`、`采购调研/`。

### 3. STM32 联调工作树（`小组仓库_视觉联调`）
- **当前分支**：`feat/r08-ft-vision-uart`，最新提交 `d60f877`（已推送），工作区干净。

### 4. RDK X5 板端同步与运行状态（`sunrise@172.20.10.2:~/vision_assist`）
- **自启服务**：已配置 `/etc/systemd/system/vision-assist.service`（`enabled`，`After=network-online.target NetworkManager.service`，`Restart=always`，监听 `0.0.0.0:8080`，日志追加到 `~/vision_assist/live.log`）。
- **上轮只读核验（烧录调试时的历史状态）**：vision-assist active，参数含 `--device 0 --serial /dev/ttyS1 --preview-port 8080 --print-stm32`。板端沿用已同步脚本，未改动或重启服务。12:12 无 /dev/video*，lsusb 只有 Hub，live.log 明确 NO-CAM，仅收日志未发引导帧；脚本支持相机重连自动恢复。
- **代码版本**：已同步 `vision_pipeline.py`（汉字滤波+收紧终点阈值+无摄像头保底）与 `mjpeg_server.py`。

---

## 二、本轮已完成工作与验证结果

- **Antigravity 12:28 复核结果**：`小组仓库_astra` 本地 `HEAD` 与 GitHub 远端 `refs/heads/astra`（`git ls-remote origin astra`）均已指向 `527359e2c54e529082d9e4bf75e9ccc8d7978450`（提交信息为 `astra: 优化弯道回线纠偏与丢线视觉救援（实车测试效果好）`），工作区已跟踪文件无剩余改动；`小组仓库`（`feat/rdk-vision`）仍保留昨日 `mjpeg_server.py` / `vision_pipeline.py` 未提交改动（未擅自提交/推送），`小组仓库_视觉联调` 工作区干净。
- 用户反馈「这一版效果贼好」，明确要求提交推送并在提交日志注明效果好。已按要求在 astra 提交并推送至 origin/astra，git ls-remote 与本地完整哈希一致，git rev-list --left-right --count origin/astra...HEAD 返回 0 0。未推送其他分支。只暂存上列 11 个文件，未纳入 build、缓存、根目录 SESSION_CONTEXT.md 或其他工作树文件。
- 本轮重新执行 git diff --check、git diff --cached --check、sh tests/run.sh --arm（8 组、引脚检查、双 Cortex-M3 配置）、PYTHONDONTWRITEBYTECODE=1 /opt/miniconda3/bin/python3 tests/test_camera_link.py，全部通过。使用 build_r08.py 和原 GNU 工具链在临时目录重新生成 HEX，cmp 与板上对应 rejoin-fallback-candidate 的 HEX 逐字节相同，24752 B，SHA-256 `31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291`。未修改源码、再次烧录或操作 RDK，仅更新此交接文件并提交、推送上轮已验证的改动。
- 本轮实车表现来自用户反馈，没有据此推定跑圈次数、各障通过率或视觉实际介入情况。

### 上次烧录与启动核验（约 12:11）

- 用户明确「确认烧录」，已完成。核对三个 Git 工作树同上，检查 Intel HEX 校验和、连续地址、复位向量、REJOIN_GRACE/RESCUE 和 SHA-256。写入 `./小车最新版_R08-FT/build/rejoin-fallback-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，24752 B，SHA-256 `31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291`。仅修改项目根目录交接文件，未再编译、改源码、部署 RDK、提交或推送。
- 本轮串口 /dev/cu.wchusbserial1130，/opt/homebrew/bin/stm32flash 识别 STM32F10xxx ID 0x0410、Bootloader 0x22。续接 `stm32flash -c -e 25 -w <上述HEX> -v -g 0x0 /dev/cu.wchusbserial1130` 退出码 0，写入 [0x08000000,0x080060b0)，100.00% verified，0x08000000 启动 done。
- Mac 115200 8N1 只读监听约 2.4 秒 614 字节，少量残字节后连续 5 组 WAIT ALL_BLACK G=00110110 ST=AMBIG、AVOID=FOLLOW FAULT=-、L/F/R 均 NO_ECHO、ENC=0,0、VIS=TIMEOUT(rx=0,bad=0)。RDK live.log 244033 有完整 R08-FT 200 Hz 启动，至 244614 仍等待、灰度 00111110、超声与视觉未恢复。
- 补证上次 224592–224749 第一障右绕停车。黑匣子 241426–241443 的 CHECK、TURN 及停车编码器匹配。11380 ms REJN E=8492,7655 → 14210 VRFY → 14330 REJN E=13027,12919 G=11000000 → 14380 ALGN → 14470 REJN → 14520 LINETO E=13319,13234。轮均 900.2 mm，耗时 3.14 s，确认碰到旧版 900 mm 限制，验线退出后只余约 52.5 mm。这是旧记录，不用来评估新固件。

### 前轮统一修改与验证（本次已烧录）

- 用户明确“这几个问题一并修改吧”。在 astra 原有未提交改动上，修改 README.md、src/obstacle_avoidance.c/.h、src/control.c、src/telemetry.c、src/blackbox.c、tests/test_rejoin.c、tests/test_obstacle_avoidance.c、tests/test_integrated.c 及本交接文件。沿用已有 src/vision_recovery.c/.h 和 RDK，不改接线。未烧录、提交或推送。
- 弯道允许从任一侧入线。模拟 224738 的 LR_MM=19,17 和 G=11000000，合成中间采样，在旧逻辑复现 EDGE 退出。现绕后连续验线至少 8 mm、无断线及突跳时，偏到边缘用灰度朝线修正，内轮停、外轮 22%，最外单路需上拍同侧边缘。纠偏限 200 ms、总验线最多 50 mm。仍需轮均至少 30 mm、每轮至少 15 mm、覆盖率和居中达标才交还循迹。
- REJOIN 延续。原 900 mm 只在搜索时判断，不中断已在进行的对正或验线。900 mm 或 9 秒到达时，最近 250 ms 有连续窄线证据可获一次 REJOIN_GRACE，最多再找线 150 mm 或 1200 ms，先到为准，反复碰线不续期。已开始的验线可按自身限制完成。
- 原普通丢线时序保留。绕后非视觉手段用尽才进入 AVOID=RESCUE（黑匣子 RSCU，新增枚举附在旧值之后），先制动，超声有效且有净空、灰度全白、制动后两帧新有效递增序号才允许 VISION_GUIDE，最高 22% PWM、2000 ms 或轮均 200 mm。见黑暂停视觉，稳定单段灰度纠偏，居中 20 ms 后独立 VERIFY。接近截止时已在制动居中确认的可完成确认再验线。验线通过才计绕障，失败不循环开启视觉。普通绕行、PASS 及其保护、终点、卡死、超声故障等不授权视觉启动，锁停不可重启。
- 实跑 `sh tests/run.sh --arm` 8 组主机测试、引脚检查、双配置 Cortex-M3 编译通过，含两种绕行与两侧入线、重复触线、临界验线、视觉无效/过期、同拍帧拒绝、超声中断、救援里程/时间和失败锁停。`PYTHONDONTWRITEBYTECODE=1 /opt/miniconda3/bin/python3 tests/test_camera_link.py` 合成画面串口测试及 `git diff --check` 通过。
- `python3 build_r08.py --toolchain <STM32CubeIDE 14.3.rel1 tools/bin> --output-dir build/rejoin-fallback-candidate` 成功。**本次已烧录** `./小车最新版_R08-FT/build/rejoin-fallback-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，24752 B，范围 [0x08000000,0x080060b0)，复位向量 0x08004799，SHA-256 `31be097d2b3fb6338cd85c0622795327cb38fa569f9c91f2424a36f10ebb8291`。HEX 校验、连续地址、向量、REJOIN_GRACE/RESCUE 标记通过。旧版 HEX 完好，当时板上为 23496 B 的 directional-rescue-candidate。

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

- 用户已明确确认本次烧录。复核三工作树、候选 HEX 记录校验、地址连续性、复位向量、ALIGN_STAGE 及 SHA-256 匹配。板上新版本 `./小车最新版_R08-FT/build/directional-rescue-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，23496 B，SHA-256 `35b01509a8337ca375e3b3f850ae85057336b30db9d1464725da5aa8ee42d0fe`。仅更新根目录交接文件，未再编译、改源码、提交或推送。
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

- 用户明确要求「烧录吧」，已执行本次授权。**当时板上版本** `./小车最新版_R08-FT/build/scan-finish-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`（选边、接近障碍减速复测、终点识别与回线纠偏），23028 字节。SHA-256 `4af3c3be3f92e8626674ab9a5f4e21c8c5719e0be6db6bfc0e9f301aaa40bc40`，Intel HEX 记录校验和、地址连续性、SP 0x20005000、复位向量 0x080041a5 与 CHECK_RAW/TURN_RAW/VERIFY_EXIT 标记已核实。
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
- `git diff --check`、`sh tests/run.sh --arm` 全部通过（引脚检查、8 组、双 Cortex-M3 配置）。含镜像回正、瞬断减速/里程复测/真空旷释放、斜过终点及弯道/分裂干扰。临时 C 程序验证新增遥测格式。用下文同一 GNU 工具链 `python3 build_r08.py --toolchain .../tools/bin --output-dir build/scan-finish-candidate` 成功。**本地暂存，未定稿** `./小车最新版_R08-FT/build/scan-finish-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex` 23028 字节，HEX 校验通过，SHA-256 `4af3c3be3f92e8626674ab9a5f4e21c8c5719e0be6db6bfc0e9f301aaa40bc40`。11:27 Mac 未见 CH340。

### 前轮烧录记录（Codex 11:18）

- 用户明确确认本次烧录。已完成回线纠偏版写入和启动检查。板上为 `./小车最新版_R08-FT/build/rejoin-candidate/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex`，非 build 根层旧版。SHA-256 `bfd45eca0fb6685305c5ed2df0c4b3ebc246a2270738a8539f954a1ff9a91234` 与上轮一致，已核对 Intel HEX 校验和、地址连续性、初始 SP 0x20005000、复位向量 0x08003ec1、VERIFY_EXIT 标记。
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
   - **保留我方全部实车优化**：[control.c](./小车最新版_R08-FT/src/control.c) 的 `PROBE_PWM_PERCENT = 25`、`FINISH_ARM_AFTER_MS = 10000`、`FINISH_POST_AVOID_MS = 2500`、`FINISH_CONFIRM_MS = 10`、`finish_bar_seen()`（`>= 7/8` 路黑）；[obstacle_avoidance.c](./小车最新版_R08-FT/src/obstacle_avoidance.c) 的侧向近障记忆（`SIDE_NEAR_MEM_MM = 240` / `SIDE_MEMORY_MS = 450` / `SCAN_SIDE_SKIP_MM = 220`）、`SCAN_MIN_FRONT_MM = 115` 与实车提速档位（`REJOIN_PWM = 235`、`ALIGN_ADVANCE_PWM = 220`、`SHIFT_OUT_PWM = 230`、`DRIVE_PWM = 255`、`OPEN_PASS_PWM = 265`、`REJOIN_HEADING_PWM_LIMIT = 85`、`HEADING_GAIN = 7`）。
   - **吸收队友 `9af7c2a` 核心改进**：统一移除旧版 `PA6`/`R03`/`CH1_IS_LEFT=0` 引脚代码；[line_follow.c](./小车最新版_R08-FT/src/line_follow.c) 引入 `line_mask_split()` + `nearby_run()`；[obstacle_avoidance.c](./小车最新版_R08-FT/src/obstacle_avoidance.c) 引入 `TEXT_BLANK_MS = 45 ms` 消隐、斜切横线 `BAND_MIN_MM = 12`..`BAND_MAX_MM = 36`、居中稳态 `centered_long_enough()` 与 `AVOID_VERIFY` 滚动 30 mm 校验+`resume_search()` 回退（取代原先的 `AMBIGUOUS_REJOIN_FRAMES` 与 `retry_rejoin_from_align()`），并同步将 `VERIFY_PWM` 由 `180` 调至 `220` 以防实车垫上校验段拖滞。
   - **完整验证通过**：
     - `sh tests/run.sh --arm`：pinout guards、全部 8 项单测（`auto`、`integrated`、`line_follow`、`obstacle_avoidance`、`rejoin`、`vision_uart`、`pwm`、`pin_check`）以及两种 Cortex-M3 clang 目标编译全部 `PASS`。
     - `python3 build_r08.py --toolchain .../tools/bin`：0 警告编译生成新版 [line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex](./小车最新版_R08-FT/build/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex)（`59K`）。
2. **合并版新固件已完成烧录并运行验证通过**：
   - 使用 `/opt/homebrew/bin/stm32flash` 通过 `/dev/cu.wchusbserial1140` 写入 `21324` 字节，`0x08000000`–`0x0800534c` **100.00% 校验通过**，并从 `0x08000000` 启动。
   - 串口 `115200 8N1` 只读监听 2 秒，确认持续输出：`WAIT ALL_BLACK G=00111110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`。
3. **RDK X5 开机自启与网页看板已配置并验收通过**：
   - 在开发板端创建并启用 `vision-assist.service`（`systemd`，`enabled`），以 `sunrise`（附加 `dialout video` 组）运行 `vision_pipeline.py --device 0 --serial /dev/ttyS1 --preview-port 8080 --print-stm32`，监听 `0.0.0.0:8080` 并追加输出到 `~/vision_assist/live.log`；实测已接收 STM32 遥测（`WAIT ALL_BLACK`、`AVOID=FOLLOW`、`VIS=TIMEOUT`）。
   - 已在浏览器中打开 `http://172.20.10.2:8080/` 实时联调看板并核验页面正常显示与刷新。
4. **已完成两轮实车问题的代码修复、全套测试、重编译与烧录验证（未 commit/未 push）**：
   - **防止无障碍误避障出线**（[obstacle_avoidance.c](./小车最新版_R08-FT/src/obstacle_avoidance.c)）：`check_obstacle()` 在中值三向均通畅（`front_now > 275 && left >= 250 && right >= 250`）时不进 `AVOID_SCAN`；`scan_in_place()` 回正后若 5 扇区全通畅且无近期近障记忆，直接退回 `AVOID_FOLLOW` 取消避障。
   - **修正 `SCAN` 侧向超声几何防止同侧避障**（[obstacle_avoidance.c](./小车最新版_R08-FT/src/obstacle_avoidance.c)）：`-48°` 左扫时不再把 `-78°` 左后杂波写入 `scan_left_side_mm`，改用此时指向 `-18°` 的右超声增强 `scan_left_front_mm`；`+48°` 右扫同理，避免扫漏柱子或侧后方干扰选错边。
   - **修复 `AVOID_VERIFY` 惯性秒退与弱纠偏**（[obstacle_avoidance.c](./小车最新版_R08-FT/src/obstacle_avoidance.c)）：新增 `VERIFY_SETTLE_MS = 45 ms` 刹车静置期后再锁定起点里程，并允许单拍 `1 mm` 微抖；同时将校验期纠偏改为对称加减（`error_mm * 4.0f`，限幅 `±100`）。
   - **测试与编译结果**：`sh tests/run.sh --arm` 全部 8 项单测（含新增 3 项针对性回归用例）+ pinout guards + 双配置 Cortex-M3 编译全部 `PASS`；`python3 build_r08.py --toolchain .../tools/bin` 0 警告编译生成新版 [line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex](./小车最新版_R08-FT/build/line_follow_auto_r08_ft_ch1_left_corner_200hz_loss40ms_probe3000ms_wait3000ms_avoidance.hex)（`59K`）。
   - **烧录与串口启动验证**：通过 `/dev/cu.wchusbserial1130` 使用 `/opt/homebrew/bin/stm32flash` 写入 `21488` 字节（`0x08000000`–`0x080053f0` **100.00% 校验通过**）并从 `0x08000000` 启动；串口 `115200 8N1` 只读监听 2 秒确认持续输出 `WAIT ALL_BLACK G=00011110 ST=TRK`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=-14,13`、`VIS=TIMEOUT(rx=0,bad=0)`。
5. **已分析最新两轮上赛道日志（`153010..153179` 撞后避障+`ALIGN` 摆头停机，以及 `154263..155050` 第 1 障成功通过、左弯侧回波触发与 `60 ms` 反转滑行秒退）并完成针对性修复与重编译（该加速版随后已被第 6 项稳定版替代）**：
   - **提速超声波轮询防撞后才避**：[pa6_sonar.c](./小车最新版_R08-FT/src/pa6_sonar.c) 将 `SLOT_US` 由 `40000` 降至 `22000`、`ECHO_TIMEOUT_US` 由 `37500` 降至 `16000`、`MAX_RANGE_MM` 设为 `2500`，使正前采样周期由 `80 ms -> 44 ms`、左右侧向由 `160 ms -> 88 ms`。
   - **升级 `AVOID_VERIFY` 自适应刹停静置与 `ALIGN` 锁线窗口**：[obstacle_avoidance.c](./小车最新版_R08-FT/src/obstacle_avoidance.c) 在 `travel_twice == 0` 阶段允许 `45..100 ms` 自适应等待倒转轮真正停稳（消除 `t=27340..27390` `-245` 反转惯性滑行 `-18 mm` 在 50 ms 时触发 `dl < 0` 秒退）；`ALIGN_TURN_PWM` 由 `245 -> 230`、`ALIGN_CURVE_LOCK_YAW_MM` 由 `2200 -> 2500`（`~143°`，消除 `126°..137°` 弯道锁线死区）。
   - **测试与编译**：`sh tests/run.sh --arm` 全部 8 项单测（含新增 `test_verify_waits_for_65ms_reverse_inertia_settle`）+ pinout guards + 双配置 Cortex-M3 编译全部 `PASS`；`python3 build_r08.py --toolchain .../tools/bin` 0 警告生成新版 `.hex`（`59K`）。
   - **烧录与串口启动验证**：通过 `/dev/cu.wchusbserial1130` 使用 `/opt/homebrew/bin/stm32flash` 写入 `21480` 字节（`0x08000000`–`0x080053e8` **100.00% 校验通过**）并从 `0x08000000` 启动；串口 `115200 8N1` 只读监听 2 秒确认持续输出 `WAIT ALL_BLACK G=00111110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`。
6. **已定位「轮子一卡一卡」根因并立即恢复稳定超声时序（上轮记录已烧录）**：
   - **日志实证**：`live.log` `168849..168889` 在跑车过程中连续 7 次出现 `F=NO_ECHO`（`PA6_SONAR_FAULT`），`168493..168502` 亦有同样现象。原因是上一版把 [pa6_sonar.c](./小车最新版_R08-FT/src/pa6_sonar.c) 的 `SLOT_US` 压到 `22000`（前向超声每 `44 ms` 重触发一次），低于 HC-SR04 硬件无回波保持/复位周期（`~38–50 ms`），导致频繁报 `F=NO_ECHO`，进而触发 `ranges_ready() == false` 整车急刹卡顿，并顺带在 `AVOID_VERIFY` 期间触发 `interrupted` 误回退 `PASS`。
   - **修复与验证**：已将 [pa6_sonar.c](./小车最新版_R08-FT/src/pa6_sonar.c) 完整恢复为经验证的原版稳定时序（`SLOT_US = 40000`、`ECHO_TIMEOUT_US = 37500`、`MAX_RANGE_MM = 4000`），保留 `obstacle_avoidance.c` 中的自适应 `AVOID_VERIFY` 刹停静置、`ALIGN_TURN_PWM = 230`、`ALIGN_CURVE_LOCK_YAW_MM = 143°` 等修复；`sh tests/run.sh --arm` 全部 8 项单测与 Cortex-M3 编译 `PASS`，`python3 build_r08.py --toolchain .../tools/bin` 0 警告生成新版 `.hex`（`59K`）。
   - **烧录与串口启动验证**：通过 `/dev/cu.wchusbserial1130` 使用 `/opt/homebrew/bin/stm32flash` 写入 `21480` 字节（`0x08000000`–`0x080053e8` **100.00% 校验通过**）并从 `0x08000000` 启动；串口 `115200 8N1` 只读监听 2 秒确认持续输出 `WAIT ALL_BLACK G=00111110 ST=AMBIG`、`AVOID=FOLLOW FAULT=- L=NO_ECHO F=NO_ECHO R=NO_ECHO ENC=0,0`、`VIS=TIMEOUT(rx=0,bad=0)`。

---

## 三、当前未解决的问题 / 阻塞点

- 本次提交推送无阻塞。12:12 调试供电时 NO-CAM、三路 NO_ECHO 仅为历史快照。此后用户反馈实车效果好，本轮未查询新的板端传感器或串口状态。

## 四、下一步待办与物理核验项

1. 后续调试以 `astra@527359e` 为实车反馈好的基线。若需配对上次烧录后的实车记录，从 RDK live.log 244614 之后查找 TRACK、VERIFY_EXIT、REJOIN_GRACE、AVOID=RESCUE、VISION_GUIDE、STOP，区分黑匣子回放。
2. 下次上车核对相机、超声、供电和起跑条件。八路全黑持续 5 秒会自动起跑。
3. 按约定后续症状先只读汇总，用户明确统一修改时再改代码。再次烧录、推送分别需要明确授权。
