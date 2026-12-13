#!/usr/bin/env python3
"""轻量级 MJPEG 网页推流与 STM32 遥测看板服务，用于在局域网浏览器实时查看 RDK X5 画面与 STM32 日志。"""

from collections import deque
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import re
from socketserver import ThreadingMixIn
import threading
import time
from typing import Any, Deque, Dict, Optional

import cv2
import numpy as np


class _ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


_DASHBOARD_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>RDK X5 + STM32 实时联调看板</title>
<style>
  body { margin:0; background:#0f172a; color:#e2e8f0; font-family:ui-monospace,SFMono-Regular,Menlo,monospace; }
  .wrap { display:grid; grid-template-columns:minmax(320px,1.2fr) minmax(320px,1fr); gap:12px; padding:12px; min-height:100vh; box-sizing:border-box; }
  @media (max-width:900px) { .wrap { grid-template-columns:1fr; } }
  .card { background:#1e293b; border:1px solid #334155; border-radius:10px; padding:12px; display:flex; flex-direction:column; gap:10px; }
  .title { font-size:14px; font-weight:700; color:#38bdf8; display:flex; justify-content:space-between; align-items:center; }
  img { width:100%; border-radius:6px; background:#020617; }
  .grid { display:grid; grid-template-columns:repeat(2,minmax(0,1fr)); gap:8px; font-size:13px; }
  .kv { background:#0f172a; padding:8px 10px; border-radius:6px; border:1px solid #263244; }
  .k { color:#94a3b8; font-size:11px; }
  .v { color:#f8fafc; font-weight:600; margin-top:2px; word-break:break-all; }
  .logs { flex:1; min-height:260px; max-height:58vh; overflow:auto; background:#020617; border:1px solid #263244; border-radius:6px; padding:8px 10px; font-size:12px; line-height:1.45; white-space:pre-wrap; }
  button { background:#334155; color:#e2e8f0; border:none; border-radius:6px; padding:4px 10px; cursor:pointer; font-size:12px; }
  button:hover { background:#475569; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <div class="title"><span>相机实时标注画面</span><span id="vis-badge">--</span></div>
    <img src="/stream.mjpg" alt="camera stream"/>
    <div class="grid">
      <div class="kv"><div class="k">画面黑线位置 / 前方走势</div><div class="v" id="v-line">--</div></div>
      <div class="kv"><div class="k">视觉障碍 / 弯道 / 终点</div><div class="v" id="v-obs">--</div></div>
      <div class="kv"><div class="k">RDK 串口发送</div><div class="v" id="v-source">--</div></div>
      <div class="kv"><div class="k">控制方 / 左右轮 PWM 指令</div><div class="v" id="s-active">--</div></div>
      <div class="kv"><div class="k">本趟执行过的引导</div><div class="v" id="s-used">--</div></div>
      <div class="kv"><div class="k">引导后交还循迹</div><div class="v" id="s-hand">--</div></div>
    </div>
    <div class="kv"><div class="k">最近一次引导状态</div><div class="v" id="s-guide">--</div></div>
  </div>
  <div class="card">
    <div class="title">
      <span>STM32 实时状态 &amp; 日志</span>
      <span><button onclick="togglePause()" id="pause-btn">暂停滚动</button> <button onclick="clearLogs()">清屏</button></span>
    </div>
    <div class="grid">
      <div class="kv"><div class="k">运行状态 / 灰度</div><div class="v" id="s-state">--</div></div>
      <div class="kv"><div class="k">避障相位 / 故障</div><div class="v" id="s-avoid">--</div></div>
      <div class="kv"><div class="k">超声波 L / F / R</div><div class="v" id="s-sonar">--</div></div>
      <div class="kv"><div class="k">编码器 / VIS 接收</div><div class="v" id="s-vis">--</div></div>
    </div>
    <div class="kv"><div class="k">最近一次避障触发</div><div class="v" id="s-trigger">--</div></div>
    <div class="kv"><div class="k">最近一次验线</div><div class="v" id="s-verify">--</div></div>
    <div class="kv"><div class="k">最近一次救援结果</div><div class="v" id="s-result">--</div></div>
    <div class="logs" id="logs">等待 STM32 串口数据...</div>
  </div>
</div>
<script>
let paused = false;
let clearedAt = 0;
function togglePause() {
  paused = !paused;
  document.getElementById('pause-btn').textContent = paused ? '恢复滚动' : '暂停滚动';
}
function clearLogs() {
  clearedAt = Date.now() / 1000;
  document.getElementById('logs').textContent = '';
}
async function poll() {
  try {
    const r = await fetch('/telemetry', { cache: 'no-store' });
    const d = await r.json();
    const v = d.vision || {};
    const s = d.stm32 || {};
    const put = (id, val) => document.getElementById(id).textContent = val;
    const dirs = {left:'向左',right:'向右',straight:'直行',unknown:'不确定'};
    const ctrl = {LOCAL:'STM32 自主',HOLD:'已允许视觉，等待有效帧',LIVE:'视觉引导中'};
    const why = {STALE:'无新鲜帧',INVALID:'引导帧无效',CONFIRM:'等待第二帧',
      DRIVING:'已下发视觉差速',GRAY:'灰度接管',BLOCKED:'超声保护',IDLE:'本地控制',LOCKED:'已停车'};
    const events = {LIVE:'视觉执行',HANDOFF:'交还循迹',HOLD:'等待引导',LOCAL:'底层控制',STOP:'停车'};
    const results = {TIME:'绕障救援超时', DISTANCE:'救援里程用尽', CLEARANCE:'超声净空不足',
      HANDOFF:'引导后已交还循迹', ACTIVE:'正在救援', LINE_LOST:'普通丢线等待超时',
      VERIFY:'救援后验线失败',LOCAL:'灰度自行恢复',INTERRUPTED:'已转入其他控制状态'};
    const check = {APPROACH:'接近后丢失前向回波，重新测距',POST_F:'回线后前方',
      POST_NEW:'回线后新侧',POST_OLD:'回线后原障碍侧',BLOCK_R:'右侧连续近距',
      BLOCK_L:'左侧连续近距',BLOCK_F:'前方连续近距',NEAR_L:'左侧近距',
      NEAR_R:'右侧近距',NEAR_F:'前方近距'};
    const exits = {OK:'已通过',RANGE:'净空不足',SPLIT:'分离黑段',STEP:'里程异常',
      LOST:'纠偏时断线',GAP:'断线超限',MASK:'线宽或形态异常',JUMP:'位置突跳',
      EDGE:'边缘证据不足',OFFSET:'偏差过大',LIMIT:'纠偏到限',COVER:'覆盖不足',
      WHEEL:'单轮行程不足',INTERRUPT:'采样中断',TIMEOUT:'验线超时',STOP:'中断'};
    const describe = (labels, value) => value ? (labels[value] || value) + ' · ' + value : '--';
    const camera = v.stale ? '画面无更新' : !v.camera ? '相机离线' : '';
    const side = v.off < -5 ? '左' : v.off > 5 ? '右' : '居中';
    put('vis-badge', camera || v.fps.toFixed(1) + ' fps');
    put('v-line', camera || (v.valid ? side + ' (' + v.off + ') / ' + dirs[v.ahead] : '未识别到线'));
    put('v-source', camera || (!v.tx ? '仅预览，未发送' :
      '#' + v.seq + (v.valid ? ' · 速度建议 ' + v.speed + '%' : ' · 无有效线')));
    put('s-active', s.stopped ? '已停车' : s.state === 'WAIT' ? '等待起跑' :
      !s.fresh ? '无新鲜执行回报' : ctrl[s.owner] + ' · ' + s.pwm);
    put('s-used', s.used === undefined ? '--' : s.used ? '实时视觉' : '无');
    put('s-hand', s.handoffs === undefined ? '--' : s.handoffs + ' 次');
    put('s-guide', s.guide ? (events[s.guide] || s.guide) + ' · ' + (why[s.why] || s.why) +
      (s.guide === 'LIVE' ? ' · #' + s.seq : '') : '--');
    put('s-trigger', describe(check, s.trigger));
    put('s-verify', describe(exits, s.verify) + (s.bend ? ' · 弯道验线' : s.correction ? ' · 已纠偏' : ''));
    put('s-result', describe(results, s.result));
    document.getElementById('v-obs').textContent =
      !camera && v.obs !== undefined ? `obs=${v.obs}  curve=${v.curve}  fin=${v.fin}` : '--';
    document.getElementById('s-state').textContent =
      `${s.state || '--'}  ${s.gray ? 'G=' + s.gray : ''}`;
    document.getElementById('s-avoid').textContent =
      `${s.avoid || '--'}  ${s.fault ? 'FAULT=' + s.fault : ''}`;
    document.getElementById('s-sonar').textContent = s.sonar || '--';
    document.getElementById('s-vis').textContent =
      `${s.enc ? 'ENC=' + s.enc + '  ' : ''}${s.vis || '--'}`;
    if (!paused) {
      const box = document.getElementById('logs');
      const lines = (d.logs || []).filter(x => x.ts >= clearedAt).map(x => `[${x.t}] ${x.line}`);
      if (lines.length) {
        box.textContent = lines.join('\\n');
        box.scrollTop = box.scrollHeight;
      }
    }
  } catch (e) {
    document.getElementById('s-active').textContent = '看板连接中断';
    document.getElementById('v-source').textContent = '无更新';
  }
  setTimeout(poll, 200);
}
poll();
</script>
</body>
</html>
"""


class MjpegStreamServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 8080, quality: int = 75) -> None:
        self.host = host
        self.port = port
        self.quality = quality
        self._lock = threading.Condition()
        self._jpeg: Optional[bytes] = None
        self._server: Optional[_ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._telem_lock = threading.Lock()
        self._vision: Dict[str, Any] = {}
        self._stm32: Dict[str, Any] = {}
        self._logs: Deque[Dict[str, Any]] = deque(maxlen=80)
        self._last_drive = self._last_image = float("-inf")

    def update(self, frame: np.ndarray) -> None:
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if not ok:
            return
        data = buf.tobytes()
        with self._lock:
            self._jpeg = data
            self._lock.notify_all()

    def update_vision_status(self, status: Dict[str, Any]) -> None:
        with self._telem_lock:
            self._vision = dict(status)
            self._last_image = time.monotonic()

    def push_stm32_line(self, line: str) -> None:
        now = time.time()
        t_str = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int((now % 1) * 10)}"
        with self._telem_lock:
            s = self._stm32
            if line.startswith("DRIVE "):
                match = re.fullmatch(
                    r"DRIVE T=-?\d+ PH=([A-Z_]+) G=([01]{8}) CTRL=(LOCAL|HOLD|LIVE) "
                    r"PWM10=(-?\d{1,3}),(-?\d{1,3}) USED=([01]) HANDOFF=(\d{1,3})", line)
                if match:
                    phase, mask, owner, left, right, used, hands = match.groups()
                    self._last_drive = time.monotonic()
                    s.update(gray=mask, owner=owner, avoid=phase, stopped=False,
                             pwm=f"{int(left)/10:g}% / {int(right)/10:g}%",
                             used=int(used), handoffs=int(hands))
                    if s.get("state") == "WAIT":
                        s["state"] = "DRIVING"
                return  # Keep frequent PWM samples out of the scrolling event log.
            self._logs.append({"ts": now, "t": t_str, "line": line})
            fields = dict(re.findall(r"(\w+)=([A-Z_0-9]+)", line))
            if line.startswith(("SONAR AVOIDANCE", "=== LAST RUN BLACKBOX")):
                s.clear()
                self._last_drive = float("-inf")
            elif line.startswith(("WAIT CENTERED LINE ", "WAIT ALL_BLACK ")):
                s.clear()
                self._last_drive = float("-inf")
                s.update(state="WAIT", gray=fields.get("G"))
            elif line.startswith("CHECK_RAW="):
                s["trigger"] = fields.get("WHY")
                if s.get("result") == "ACTIVE":
                    s["result"] = "INTERRUPTED"
            elif line.startswith("VERIFY_EXIT="):
                s.update(verify=fields.get("VERIFY_EXIT"), correction=fields.get("EXT") == "1",
                         bend=fields.get("BEND") == "1")
                if s.get("result") == "ACTIVE":
                    s["result"] = "LOCAL" if s["verify"] == "OK" else "VERIFY"
            elif line.startswith("RESCUE_EXIT="):
                s["result"] = fields.get("RESCUE_EXIT")
            elif line.startswith("GUIDE="):
                event = fields.get("GUIDE")
                if event != "STOP":
                    s.update(guide=event, why=fields.get("WHY"), seq=fields.get("SEQ"))
                if event == "HANDOFF":
                    s["result"] = "HANDOFF"
                elif event in ("HOLD", "LIVE"):
                    s["result"] = "ACTIVE"
                for key, name in (("USED", "used"), ("HANDOFF", "handoffs")):
                    if re.fullmatch(r"[0-9]{1,3}", fields.get(key, "")):
                        s[name] = int(fields[key])
            elif line.startswith("STOP GRAY CH1-8="):
                self._stm32["gray"] = line.split("=")[-1]
            elif (
                line in ("TRACK", "PROBE", "WAIT_LINE", "TURN_LEFT", "TURN_RIGHT", "VISION_GUIDE", "VISION_HOLD", "VISION_RESCUE")
                or line.startswith("STOP ")
            ):
                s.update(state=line, stopped=line.startswith("STOP "))
                if line == "WAIT_LINE":
                    s["result"] = "ACTIVE"
                if s["stopped"] and s.get("result") == "ACTIVE":
                    s["result"] = "LINE_LOST" if line == "STOP LINE_LOST" else "INTERRUPTED"
            elif line.startswith("AVOID="):
                if (s.get("result") == "ACTIVE" and fields.get("AVOID") == "FOLLOW"
                        and s.get("state") in ("TRACK", "TURN_LEFT", "TURN_RIGHT")):
                    s["result"] = "LOCAL"
                parts = line.split()
                sonar_parts = []
                for tok in parts:
                    if tok.startswith("AVOID="):
                        self._stm32["avoid"] = tok[6:]
                    elif tok.startswith("FAULT="):
                        self._stm32["fault"] = tok[6:]
                    elif tok.startswith(("L=", "F=", "R=")):
                        sonar_parts.append(tok)
                    elif tok.startswith("ENC="):
                        self._stm32["enc"] = tok[4:]
                if sonar_parts:
                    self._stm32["sonar"] = " ".join(sonar_parts)
            elif line.startswith("VIS="):
                self._stm32["vis"] = line

    def get_telemetry_json(self) -> bytes:
        with self._telem_lock:
            payload = {
                "vision": dict(self._vision, stale=time.monotonic() - self._last_image > 0.5),
                "stm32": dict(self._stm32, fresh=time.monotonic() - self._last_drive <= 0.35),
                "logs": list(self._logs),
            }
        return json.dumps(payload, ensure_ascii=False).encode("utf-8")

    def start(self) -> None:
        parent = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                if self.path in ("/", "/index.html"):
                    body = _DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if self.path == "/telemetry":
                    body = parent.get_telemetry_json()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if self.path == "/stream.mjpg":
                    self.send_response(200)
                    self.send_header("Age", "0")
                    self.send_header("Cache-Control", "no-cache, private")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                    self.end_headers()
                    last_jpeg: Optional[bytes] = None
                    try:
                        while True:
                            with parent._lock:
                                while parent._jpeg is None or parent._jpeg is last_jpeg:
                                    parent._lock.wait(timeout=1.0)
                                    if parent._server is None:
                                        return
                                data = parent._jpeg
                                last_jpeg = data
                            self.wfile.write(b"--FRAME\r\n")
                            self.wfile.write(b"Content-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(data)}\r\n\r\n".encode("ascii"))
                            self.wfile.write(data)
                            self.wfile.write(b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        return

                self.send_error(404)

            def log_message(self, format: str, *args) -> None:
                return

        self._server = _ThreadingHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        srv = self._server
        self._server = None
        with self._lock:
            self._lock.notify_all()
        if srv is not None:
            srv.shutdown()
            srv.server_close()
