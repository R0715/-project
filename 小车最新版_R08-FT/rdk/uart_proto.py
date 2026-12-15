#!/usr/bin/env python3
"""RDK X5 与 R08 (STM32) 之间的精简视觉引导串口协议。"""

from dataclasses import dataclass
import struct
import threading
from typing import Callable, Optional

try:
    import serial
except ImportError:
    serial = None


FRAME_HEADER = b"\xAA\x55"
FRAME_STRUCT = struct.Struct("<2sBBbBBB")  # 2+1+1+1+1+1+1 = 8 bytes

OBS_NONE = 0
OBS_LEFT = 1
OBS_RIGHT = 2
OBS_CENTER = 3

FLAG_FINISH_LINE = 1 << 0
FLAG_CURVE_AHEAD = 1 << 1
FLAG_LINE_VALID = 1 << 2
MEMORY, MAP, SWEEP, SPIN = 8, 16, 32, 64

# MAP3 packets have bit 7 set. Legacy receivers reject these messages. WAIT is strictly non-moving.
SIDE, MAP_DRIVE, MAP_TURN = 0x80, 0x90, 0xA0
MAP_WAIT = 0xB0
REALIGN = 0xC0
ESTOP = 0xD0
PRESET = 0xE0  # surveyed obstacle side, CHECK only
OFFSET_INVALID = 127


@dataclass
class VisionDecision:
    speed_hint: int = 100       # 建议最大PWM百分比 (0~100)
    obs_side: int = OBS_NONE    # 障碍物方位: 0无 1偏左 2偏右 3正前/居中
    line_offset: int = OFFSET_INVALID  # 黑线横向偏差 (-100~+100, 正值偏右, 127无效)
    finish_line: bool = False   # 近景检测到终点横线
    curve_ahead: bool = False   # 远景检测到明显弯道
    line_valid: bool = False    # 当前视野是否稳定检测到黑线
    source: int = 0


def _clamp_int(val: int, low: int, high: int) -> int:
    return max(low, min(high, int(val)))


def pack_vision_frame(decision: VisionDecision, seq: int) -> bytes:
    speed = _clamp_int(decision.speed_hint, 0, 100)
    obs = _clamp_int(decision.obs_side, 0, 3)
    if decision.line_offset == OFFSET_INVALID:
        offset = OFFSET_INVALID
    else:
        offset = _clamp_int(decision.line_offset, -100, 100)

    flags = 0
    if decision.finish_line:
        flags |= FLAG_FINISH_LINE
    if decision.curve_ahead:
        flags |= FLAG_CURVE_AHEAD
    if decision.source:
        if decision.line_valid or decision.source not in (MEMORY, MAP, SWEEP, SPIN, SIDE, MAP_DRIVE, MAP_TURN, MAP_WAIT, REALIGN, ESTOP, PRESET):
            raise ValueError("ambiguous guide source")
        flags |= decision.source
    if decision.line_valid:
        flags |= FLAG_LINE_VALID

    seq_u8 = seq & 0xFF
    payload = struct.pack("<BBbBB", speed, obs, offset, flags, seq_u8)
    checksum = 0
    for b in payload:
        checksum ^= b
    return FRAME_HEADER + payload + bytes([checksum])


def unpack_vision_frame(raw: bytes) -> Optional[tuple[VisionDecision, int]]:
    if len(raw) != FRAME_STRUCT.size or raw[:2] != FRAME_HEADER:
        return None
    _, speed, obs, offset, flags, seq_u8, checksum = FRAME_STRUCT.unpack(raw)
    calc = 0
    for b in raw[2:7]:
        calc ^= b
    if calc != checksum:
        return None
    decision = VisionDecision(
        speed_hint=speed,
        obs_side=obs,
        line_offset=offset,
        finish_line=bool(flags & FLAG_FINISH_LINE),
        curve_ahead=bool(flags & FLAG_CURVE_AHEAD),
        line_valid=bool(flags & FLAG_LINE_VALID), source=flags & 0xF8,
    )
    return decision, seq_u8


class VisionUartSender:
    """串口发送封装；port 为空或 'none' 时仅做本地 dry-run。"""

    def __init__(self, port: str = "", baudrate: int = 115200) -> None:
        self.seq = 0
        self.ser = None
        self._write_lock = threading.Lock()
        self._rx_stop = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        if port and port.lower() != "none":
            if serial is None:
                raise RuntimeError("缺少 pyserial，无法打开串口")
            self.ser = serial.Serial(port, baudrate=baudrate, timeout=0.05)

    def send_speed(self, word: int) -> None:
        # Dedicated WAIT-only frame, not a motion packet. The 30-bit word
        # occupies speed/obstacle/offset/sequence in big endian order.
        if not 0 < word <= (1 << 30):
            raise ValueError('invalid speed word')
        a,b,c,d = word.to_bytes(4,'big')
        raw = FRAME_HEADER + bytes([a,b,c,0xF0,d,a^b^c^0xF0^d])
        with self._write_lock:
            if self.ser is None or self.ser.write(raw) != len(raw):
                raise OSError('speed frame not sent')

    def send(self, decision: VisionDecision) -> bytes:
        frame = pack_vision_frame(decision, self.seq)
        self.seq = (self.seq + 1) & 0xFF
        if self.ser is not None:
            with self._write_lock:
                self.ser.write(frame)
        return frame

    def start_rx_listener(self, on_line: Callable[[str], None]) -> None:
        if self.ser is None or self._rx_thread is not None:
            return
        self._rx_stop.clear()

        def _reader() -> None:
            buf = bytearray()
            while not self._rx_stop.is_set() and self.ser is not None:
                try:
                    chunk = self.ser.read(min(512, self.ser.in_waiting or 1))
                except Exception:
                    if self._rx_stop.is_set():
                        break
                    continue
                if not chunk:
                    continue
                if len(buf) > 1024:
                    buf.clear()
                buf.extend(chunk)
                while b"\n" in buf:
                    raw_line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    text = raw_line.decode("utf-8", errors="replace").strip("\r\n ")
                    if text:
                        on_line(text)

        self._rx_thread = threading.Thread(target=_reader, daemon=True)
        self._rx_thread.start()

    def close(self) -> None:
        self._rx_stop.set()
        if self.ser is not None:
            try:
                self.ser.close()
            finally:
                self.ser = None
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=0.5)
            self._rx_thread = None
