#!/usr/bin/env python3
"""轻量级 MJPEG 网页推流与 STM32 遥测看板服务，用于在局域网浏览器实时查看 RDK X5 画面与 STM32 日志。"""

from collections import deque
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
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
      <div class="kv"><div class="k">视觉偏移 / 线有效</div><div class="v" id="v-line">--</div></div>
      <div class="kv"><div class="k">视觉障碍 / 弯道 / 终点</div><div class="v" id="v-obs">--</div></div>
    </div>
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
    document.getElementById('vis-badge').textContent =
      v.fps !== undefined ? `${v.fps.toFixed(1)} fps | ${v.dt_ms ? v.dt_ms.toFixed(1) : '--'} ms` : '--';
    document.getElementById('v-line').textContent =
      v.valid !== undefined ? `valid=${v.valid}  off=${v.off}` : '--';
    document.getElementById('v-obs').textContent =
      v.obs !== undefined ? `obs=${v.obs}  curve=${v.curve}  fin=${v.fin}` : '--';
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
  } catch (e) {}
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

    def push_stm32_line(self, line: str) -> None:
        now = time.time()
        t_str = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int((now % 1) * 10)}"
        with self._telem_lock:
            self._logs.append({"ts": now, "t": t_str, "line": line})
            if line.startswith("WAIT CENTERED LINE ") or line.startswith("WAIT ALL_BLACK "):
                self._stm32["state"] = "WAIT"
                for tok in line.split():
                    if tok.startswith("G="):
                        self._stm32["gray"] = tok[2:]
            elif (
                line in ("TRACK", "PROBE", "WAIT_LINE", "TURN_LEFT", "TURN_RIGHT", "VISION_GUIDE", "VISION_HOLD", "VISION_RESCUE")
                or line.startswith("STOP ")
            ):
                self._stm32["state"] = line
            elif line.startswith("AVOID="):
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
                "vision": dict(self._vision),
                "stm32": dict(self._stm32),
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
