#!/usr/bin/env python3
"""轻量级 MJPEG 网页推流服务，用于在 Mac 浏览器实时查看 RDK X5 相机画面。"""

from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
import threading
from typing import Optional

import cv2
import numpy as np


class _ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class MjpegStreamServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 8080, quality: int = 75) -> None:
        self.host = host
        self.port = port
        self.quality = quality
        self._lock = threading.Condition()
        self._jpeg: Optional[bytes] = None
        self._server: Optional[_ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    def update(self, frame: np.ndarray) -> None:
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if not ok:
            return
        data = buf.tobytes()
        with self._lock:
            self._jpeg = data
            self._lock.notify_all()

    def start(self) -> None:
        parent = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                if self.path in ("/", "/index.html"):
                    body = (
                        "<html><head><title>RDK X5 Camera</title></head>"
                        "<body style='margin:0;background:#111;display:flex;justify-content:center;align-items:center;height:100vh'>"
                        "<img src='/stream.mjpg' style='max-width:100%;max-height:100vh'/>"
                        "</body></html>"
                    ).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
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
