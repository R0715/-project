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
from urllib.parse import parse_qs, urlsplit

from pathlib import Path
from run_archive import RUN
from navigation import WEB_MODES
from speed_profile import FIELDS, PRESETS, STEP
import secrets
import cv2
import numpy as np


class _ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 32


_DASHBOARD_HTML = Path(__file__).with_name("dashboard.html").read_text(encoding="utf-8")


class MjpegStreamServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 8080, quality: int = 75) -> None:
        self.navigator = self.archive = self.sender = None
        self.host = host
        self.port = port
        self.quality = quality
        self._lock = threading.Condition()
        self._jpeg: Optional[bytes] = None
        self._raw = None
        self._server: Optional[_ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._telem_lock = threading.Lock()
        self._vision: Dict[str, Any] = {}
        self._stm32: Dict[str, Any] = {}
        self._log_id = time.time_ns()
        self._logs: Deque[Dict[str, Any]] = deque(maxlen=80)
        self._last_drive = self._last_image = float("-inf")

    def update(self, frame: np.ndarray, raw=None) -> bytes:
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if not ok:
            return b""
        data = buf.tobytes()
        with self._lock:
            self._jpeg = data
            self._raw = raw
            self._lock.notify_all()
        return data

    def update_vision_status(self, status: Dict[str, Any]) -> None:
        with self._telem_lock:
            self._vision = dict(status)
            self._last_image = time.monotonic()

    def push_stm32_line(self, line: str) -> None:
        if line.startswith(("NAV2 ", "BUDGET ")):
            return
        now = time.time()
        t_str = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int((now % 1) * 10)}"
        with self._telem_lock:
            s = self._stm32
            if line.startswith("DRIVE "):
                match = re.fullmatch(
                    r"DRIVE T=-?\d+ PH=([A-Z_]+) G=([01]{8}) CTRL=(LOCAL|HOLD|LIVE|MEM|MAP|SWEEP|SPIN) "
                    r"PWM10=(-?\d{1,3}),(-?\d{1,3}) USED=(\d{1,2}) HANDOFF=(\d{1,3})", line)
                if match:
                    phase, mask, owner, left, right, used, hands = match.groups()
                    self._last_drive = time.monotonic()
                    s.update(gray=mask, owner=owner, avoid=phase, stopped=False,
                             pwm=f"{int(left)/10:g}% / {int(right)/10:g}%",
                             used=int(used), handoffs=int(hands))
                    if s.get("state") == "WAIT":
                        s["state"] = "DRIVING"
                return  # Keep frequent PWM samples out of the scrolling event log.
            self._log_id += 1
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
                    s["result"] = "RETRY" if "RETRY" in fields else "LOCAL" if s["verify"] == "OK" else "VERIFY"
            elif line.startswith("RESCUE_EXIT="):
                s["result"] = fields.get("RESCUE_EXIT")
            elif line.startswith("GUIDE="):
                event = fields.get("GUIDE")
                if event != "STOP":
                    s.update(guide=event, why=fields.get("WHY"), seq=fields.get("SEQ"))
                if event == "HANDOFF":
                    s["result"] = "HANDOFF"
                elif event in ("HOLD", "LIVE", "MAP", "MEM", "SWEEP", "SPIN"):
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

    def get_telemetry_json(self, seen=None, trail_from: Optional[int] = None) -> bytes:
        with self._telem_lock:
            payload = {
                "vision": dict(self._vision, stale=time.monotonic() - self._last_image > 0.5),
                "stm32": dict(self._stm32, fresh=time.monotonic() - self._last_drive <= 0.35),
                "log_id": str(self._log_id),
                "logs": None if seen==str(self._log_id) else list(self._logs),
            }
        if self.navigator:
            with self.navigator.lock:
                payload["nav"] = self.navigator.snapshot(trace=True, trail_from=trail_from)
                payload["switch"] = self.navigator.switch_status(bool(self.archive and self.archive.active))
                payload["speed"] = self.navigator.speed.status(self.navigator.nav is None)
                payload["estop"] = dict(available=bool(self.sender and self.sender.ser is not None), active=self.navigator.estop_active(),
                                        confirmed=self.navigator.finished and self.navigator.event == "STOP ESTOP")
        if self.archive:
            payload["record"] = dict(key=self.archive.active,error=self.archive.error,drops=self.archive.drops)
        return json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")

    def start(self) -> None:
        parent = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"
            timeout = 10.0

            def send_bytes(self, data, mime, status=200):
                self.send_response(status)
                self.send_header('Content-Type',mime)
                self.send_header('Content-Length',str(len(data)))
                self.send_header('Cache-Control','no-store')
                self.end_headers()
                self.wfile.write(data)

            def do_POST(self):
                if self.path not in ('/mode', '/estop', '/speed') or not parent.navigator:
                    return self.send_error(404)
                ip,port = self.connection.getsockname()[:2]
                host = f'{ip}:{port}'
                if (self.headers.get('Host') != host or self.headers.get('Origin') != 'http://'+host
                        or self.headers.get_content_type() != 'application/json'):
                    return self.send_error(403)
                if self.path == '/estop':
                    if not parent.sender or parent.sender.ser is None:
                        return self.send_error(503)
                    size = self.headers.get('Content-Length','0')
                    if re.fullmatch('[0-9]{1,3}', size) and 0 < int(size) <= 256:
                        self.connection.settimeout(2)
                        try:
                            self.rfile.read(int(size))
                        except OSError:
                            pass
                    try:
                        sent = parent.navigator.trigger_estop(parent.sender)
                    except OSError:
                        print('[WEB] ESTOP serial write failed', flush=True)
                        return self.send_error(503)
                    print('[WEB] ESTOP',flush=True)
                    return self.send_bytes(json.dumps(dict(ok=True,serial=sent)).encode(),'application/json')
                size = self.headers.get('Content-Length','')
                if not re.fullmatch('[1-9][0-9]{0,2}',size) or int(size)>256:
                    return self.send_error(400)
                self.connection.settimeout(3)
                try:
                    request = json.loads(self.rfile.read(int(size)))
                except (ValueError, OSError):
                    return self.send_error(400)
                if self.path == '/speed':
                    if not isinstance(request,dict):
                        return self.send_error(400)
                    nav = parent.navigator
                    with nav.lock:
                        status = nav.switch_status(bool(parent.archive and parent.archive.active))
                        if (not status['token'] or self.headers.get('X-Mode-Token') != status['token']
                                or nav.estop_active() or not nav.speed.path):
                            return self.send_error(409)
                        try:
                            nav.speed.save(request.get('values'))
                        except ValueError as exc:
                            return self.send_bytes(json.dumps({'error':str(exc)}).encode(),'application/json',400)
                        except OSError:
                            return self.send_error(503)
                        nav.token = secrets.token_hex(16)
                        response = nav.speed.status(nav.nav is None)
                    print('[WEB] SPEED1 saved',response['word'],flush=True)
                    return self.send_bytes(json.dumps(response).encode(),'application/json')
                if not isinstance(request,dict) or request.get('mode') not in WEB_MODES:
                    return self.send_error(400)
                mode = request['mode']
                token = self.headers.get('X-Mode-Token')
                if not parent.navigator.switch_mode(mode,token,bool(parent.archive and parent.archive.active)):
                    return self.send_error(409)
                print('[WEB] mode='+mode,flush=True)
                self.send_bytes(json.dumps(dict(mode=mode)).encode(),'application/json')

            def do_GET(self) -> None:
                if self.path == '/speed' and parent.navigator:
                    nav = parent.navigator
                    with nav.lock:
                        state = nav.speed.status(nav.nav is None)
                    state.update(fields=FIELDS,presets=PRESETS,step=STEP)
                    return self.send_bytes(json.dumps(state).encode(),'application/json')
                if self.path in ('/course.json','/course.png','/map.js','/map.css'):
                    mime = {'.json':'application/json','.png':'image/png',
                            '.js':'application/javascript','.css':'text/css'}
                    path = Path(__file__).parent/self.path[1:]
                    return self.send_bytes(path.read_bytes(),mime[path.suffix])
                if self.path == '/runs':
                    keys = [] if not parent.archive else [
                        k for k in parent.archive.keys() if k!=parent.archive.active]
                    return self.send_bytes(json.dumps(keys).encode(),'application/json')
                match = re.fullmatch('/runs/('+RUN+')(?:/([0-9]{1,5}))?',self.path)
                if match and parent.archive:
                    key,frame = match.groups()
                    try:
                        if frame:
                            return self.send_bytes(parent.archive.read(key,int(frame)),'image/jpeg')
                        body = json.dumps(parent.archive.read(key),separators=(',',':')).encode()
                        return self.send_bytes(body,'application/json')
                    except (OSError,ValueError,IndexError,KeyError):
                        return self.send_error(404)
                if self.path in ("/", "/index.html"):
                    body = _DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if self.path == "/snapshot.jpg":
                    with parent._lock:
                        raw = parent._raw
                    if raw is None or time.monotonic()-parent._last_image>.5:
                        return self.send_error(503)
                    ok, jpeg = cv2.imencode('.jpg',raw,[cv2.IMWRITE_JPEG_QUALITY,95])
                    if not ok:
                        return self.send_error(503)
                    return self.send_bytes(jpeg.tobytes(),'image/jpeg')
                if self.path == "/telemetry" or self.path.startswith("/telemetry?"):
                    parts = urlsplit(self.path)
                    if parts.path == "/telemetry":
                        qs = parse_qs(parts.query, keep_blank_values=True)
                        if set(qs).issubset({"seen", "trail_from"}):
                            seen_vals = qs.get("seen")
                            trail_vals = qs.get("trail_from")
                            seen_arg = seen_vals[0] if seen_vals and len(seen_vals) == 1 else None
                            trail_raw = trail_vals[0] if trail_vals and len(trail_vals) == 1 else None
                            seen_ok = seen_vals is None or (seen_arg is not None and bool(re.fullmatch(r"[0-9]{1,24}", seen_arg)))
                            trail_ok = trail_vals is None or (trail_raw is not None and bool(re.fullmatch(r"[0-9]{1,12}", trail_raw)))
                            if seen_ok and trail_ok:
                                trail_from = int(trail_raw) if trail_raw is not None else None
                                body = parent.get_telemetry_json(seen_arg, trail_from=trail_from)
                                self.send_response(200)
                                self.send_header("Content-Type", "application/json; charset=utf-8")
                                self.send_header("Cache-Control", "no-cache")
                                self.send_header("Content-Length", str(len(body)))
                                self.end_headers()
                                self.wfile.write(body)
                                return

                if self.path == "/stream.mjpg":
                    self.close_connection = True
                    self.connection.settimeout(3.0)
                    self.send_response(200)
                    self.send_header("Connection", "close")
                    self.send_header("Age", "0")
                    self.send_header("Cache-Control", "no-cache, private")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                    self.end_headers()
                    last_jpeg: Optional[bytes] = None
                    last_sent = 0.0
                    min_interval = 1.0 / 15.0
                    try:
                        while True:
                            wait_more = min_interval - (time.monotonic() - last_sent)
                            if wait_more > 0.002:
                                time.sleep(wait_more)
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
                            self.wfile.flush()
                            last_sent = time.monotonic()
                    except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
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
