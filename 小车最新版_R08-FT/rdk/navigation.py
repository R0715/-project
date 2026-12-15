"""Read-only localization and gated assistance. Coordinates: mm, +y down,
clockwise radians from map east. Body observations: (right, forward) mm.
"""
from collections import deque
from dataclasses import dataclass
from math import atan2, cos, sin, pi, hypot, degrees
from pathlib import Path
from statistics import median
import json
import re
import secrets
import threading
import time

import cv2
import numpy as np

from speed_profile import SpeedProfile
from uart_proto import (ESTOP, REALIGN, VisionDecision, SIDE, PRESET, MAP_DRIVE, MAP_TURN,
                        MAP_WAIT, OBS_LEFT, OBS_RIGHT)

WEB_MODES = ('observe', 'live', 'rage')
ASSIST_MODES = ('live', 'full', 'rage')

ROOT = Path(__file__).parent
COURSE = json.loads((ROOT/'course.json').read_text())
LINE = np.array(COURSE['line'])
DOTS = np.array(COURSE['dots'])
PHASES = "FOLLOW CHECK SCAN TURN_OUT SHIFT_OUT ALIGN PASS TURN_IN REJOIN STOPPED VERIFY RESCUE".split()
SOURCES = {0:'LOCAL', 1:'LIVE', 2:'MEM', 4:'MAP', 8:'SWEEP', 16:'SPIN'}
FOLLOW, CHECK, SCAN, TURN_OUT, VERIFY, RESCUE = 0, 1, 2, 3, 10, 11
# Temporarily disabled per user request: never request a U-turn (REALIGN) from STM32.
ALLOW_REALIGN = False
# Fallback S-wave search when primary MAP rescue fails to find a valid target.
ALLOW_S_SEARCH = True
S_SEARCH_DELAY = 0.0  # Immediate fallback in rescue phase; no artificial delay.


@dataclass(frozen=True)
class Nav:
    ms: int
    l: int
    r: int
    mask: int
    phase: int
    recovery: int
    allowed: int
    active: int
    pwm_l: int
    pwm_r: int
    used: int
    hands: int
    scan: int
    left: int
    front: int
    right: int

    @classmethod
    def parse(cls, line):
        fields = line.split()
        if len(fields) != 18 or fields[0] != 'NAV2':
            return None
        try:
            nums = list(map(int, fields[1:]))
        except ValueError:
            return None
        check = 2
        for val in nums[:-1]:
            if not -(2**31) <= val < 2**31:
                return None
            u = val & 0xffffffff
            check = (check*31 + (u ^ (u >> 16))) & 65535
        n = cls(*nums[:-1])
        if (check != nums[-1] or not 0 <= n.phase <= RESCUE or n.active not in SOURCES
                or not 0 <= n.mask <= 255 or not 0 <= n.recovery <= 4 or n.allowed not in (0,1)
                or n.recovery in (3,4) and n.phase!=RESCUE
                or n.recovery==4 and n.active and (n.active!=4 or n.pwm_l*n.pwm_r>=0)
                or n.allowed and ((n.mask and n.phase != RESCUE) or not n.window) or n.active and not n.allowed
                or max(abs(n.pwm_l), abs(n.pwm_r)) > 420 or not 0 <= n.scan <= 5000
                or not 0 <= n.used <= 31 or not 0 <= n.hands <= 255
                or any(not 0 <= v <= 65535 for v in n.ranges)):
            return None
        return n

    @property
    def ranges(self):
        return (self.left, self.front, self.right)

    @property
    def window(self):
        return self.phase == RESCUE or self.phase == FOLLOW and self.recovery == 2


def wrap(a):
    return (a+pi) % (2*pi)-pi


def clip(x, m):
    return max(-m, min(x, m))


def arrow(a):
    return np.array([cos(a), sin(a)])


def tangent(i):
    x,y = LINE[min(i+5, len(LINE)-1)] - LINE[max(0,i-5)]
    return atan2(y,x)


def xy(p):
    return [round(float(a),1) for a in p[:2]]


def move(p, d, turn):
    p[:2] += arrow(p[2]+turn/2)*d
    p[2] = wrap(p[2]+turn)


def body(p, right, ahead):
    return p[:2] + arrow(p[2])*ahead + arrow(p[2]+pi/2)*right


def relative(p, point):
    delta = point-p[:2]
    return float(delta @ arrow(p[2]+pi/2)), float(delta @ arrow(p[2]))


def nearest(point, i, back=12, ahead=45):
    lo = max(i-back,0)
    local = LINE[lo:i+ahead+1]
    dist = np.linalg.norm(local-point,axis=1)
    j = int(dist.argmin())
    return lo+j, float(dist[j])


MAP_Z = LINE[:,0]+1j*LINE[:,1]
HEADINGS = np.unwrap([tangent(i) for i in range(len(LINE))])


def _course_pins():
    # 赛场标定.zip / 障碍物底座坐标.csv, measured from the top left of
    # the 2265 x 732 reference. The printed mat starts at y=3. Sides are
    # OBSTACLE sides along the route, NOT the direction to steer.
    layout = ((2010, 370, 'R'), (1605, 320, 'L'),
              (1135, 405, 'R'), (570, 295, 'R'))
    width, height = COURSE['size']
    pins = []
    for number, (u, v, side) in enumerate(layout, 1):
        x, y = u * width / 2264, (v - 3) * height / 730
        station, _ = nearest((x, y), 0, 0, len(LINE))
        pins.append(dict(number=number, x=round(x, 1), y=round(y, 1),
                         station=station, side=side))
    return tuple(pins)


RAGE_PINS = _course_pins()


class CameraGeometry:
    """An approximate display projection until measured correspondences are supplied."""
    def __init__(self, file=None):
        cfg = json.loads(Path(file).read_text()) if file else {}
        self.calibrated = False
        self.H = None
        self.track = float(cfg.get('track_drive_mm',cfg.get('track_mm',147)))
        self.pivot_track = float(cfg.get('track_pivot_mm',self.track))
        if not 90<=self.pivot_track<=240:
            raise ValueError('invalid pivot track')
        self.lead = float(cfg.get('gray_mm',71))
        self.start = float(cfg.get('nose_mm',110))
        self.sonar = float(cfg.get('sonar_mm',95))
        self.angles = cfg.get('sonar_deg',[-30,0,30])
        self.wheel = cfg.get('counts_per_turn',[869,876])
        if not (100 <= self.track <= 200 and 20 <= self.lead <= self.start <= 250
                and 0 <= self.sonar <= 250 and len(self.angles)==3 and len(self.wheel)==2
                and all(100 < v < 4000 for v in self.wheel)):
            raise ValueError('invalid vehicle geometry')
        self.measured_scale = "mm_per_count" in cfg
        self.scale = cfg.get('mm_per_count',[151/v for v in self.wheel])
        if len(self.scale)!=2 or not all(.08<=x<=.35 for x in self.scale):
            raise ValueError('invalid mm_per_count')
        if file:
            pix = np.asarray(cfg['pixels_320x240'],float)
            floor = np.asarray(cfg['floor_mm'],float)
            if len(pix)<6 or pix.shape != floor.shape or pix.shape[1]!=2:
                raise ValueError('measure at least six ground points')
            self.H, _ = cv2.findHomography(pix,floor)
            if self.H is None:
                raise ValueError('degenerate ground plane')
            pred = cv2.perspectiveTransform(pix[None,:,:],self.H)[0]
            residual = np.linalg.norm(pred-floor,axis=1).max()
            a,b,c = self.project([(80,200),(240,200),(160,120)])
            if not (residual <= 25 and b[0] > a[0] and c[1]>max(a[1],b[1])>0):
                raise ValueError('check projection orientation and residual')
            self.calibrated = cfg.get('verified_on_mat') is True

    def project(self, points):
        if self.H is not None:
            return cv2.perspectiveTransform(np.array(points,float)[None,:,:],self.H)[0]
        return np.array([((x-160)*180/max(55,y-40), 50+22000/max(35,y-40)) for x,y in points])


DRIVE_STATES = set("TRACK PROBE WAIT_LINE TURN_LEFT TURN_RIGHT VISION_GUIDE VISION_HOLD VISION_RESCUE".split())
FAULT_STOPS = {"STOP "+code for code in (
    "LINE_LOST LINE_AMBIGUOUS MOTOR_INIT ENCODER_RATE CONTROL_TIMEOUT CORNER_TIMEOUT "
    "AVOIDANCE AVOIDANCE_STALL MOTOR_CONFIG SYSTICK SONAR_INIT ESTOP LIFTED").split()}


class Navigator:
    def __init__(self, mode='live', calibration=None, disable=(), speed_path=None):
        self.speed = SpeedProfile(speed_path)
        self.lock = threading.RLock()
        self.geo = CameraGeometry(calibration)
        self.mode = mode
        self.web_modes = False
        # Unverified image measurements are display-only.
        self.projected = bool(self.geo.calibrated or (mode in WEB_MODES and self.geo.H is not None))
        self.disabled = set(disable)
        self.reset()

    def reset(self):
        with self.lock:
            self.epoch = getattr(self,'epoch',0)+1
            self.token = secrets.token_hex(16)
            self.idle_at = -100.
            self.fault_stop = False
            self.tail = set()
            self.start_ms = 0
            self.stop_ms = None
            self.timer_state = 'IDLE'
            self.estop_until = -100.
            angle = tangent(0)
            self.pose = np.r_[LINE[0]-self.geo.start*arrow(angle), angle]
            self.raw = self.pose.copy()
            self.nav = None
            self.received = -100.
            self.finished = False
            self.started = False
            self.anchored = False
            self.progress = 0
            self.station = 0.0
            self.sign = 1
            self.peak = self.votes = self.curve_votes = 0
            self.hypotheses = []
            self.correction = None
            self.curve_at = self.curve_path = -1000.
            self.curve_sign = 0
            self.reverse_start = None
            self.reverse_seen = False
            self.heading_conflict = False
            self.last_fix = None
            self.turn_side = 0
            self.segment = None
            self.segment_yaw = 0.
            self.loss_anchor = None
            self.fit_station = None
            self.turn_target = None
            self.detour = None
            self.follow_hits = 0
            self.bends = deque(maxlen=45)
            self.relocks = 0
            self.relock_pending = False
            self.bar_ms = None
            self.route_end = False
            self.error = 35.
            self.path = 0.
            self.obstacles = []
            self.clearance_points = []
            self.approach = deque(maxlen=24)
            self.marker = None
            self.check_at = -100.
            self.check_progress = -100
            self.history = deque(maxlen=1600)
            self.history_seq = 0
            self.gray = deque(maxlen=12)
            self.clear = deque(maxlen=75)
            self.window = None
            self.trusted = self.pivot_origin = None
            self.rescue_matches = 0
            self.last_action = None
            self.budget = {}
            self.weak_travel = self.blind_turn = 0.
            self.s_fail_since = None
            self.s_start = None
            self.s_latch = False
            self.s_interrupt_reason = None
            self.map_no_hit_mm = 0.
            self.pred_line_hit = False
            self.actual_line_hit = False
            self.white_miss_mm = 0.
            self.white_falsified = False
            self.reloc_reason = None
            self.cross_heading = self.cross_side = None
            self.s_forward = 0.
            self.s_sign = 1
            self.motion = {}
            self.confidence = 'LOST'
            self.stage = 'IDLE'
            self.side_basis = 'NONE'
            self.pivot_denial = None
            self.plan_angle = None
            self.echoes = deque(maxlen=40)
            self.last_block = -100.
            self.excluded = {}
            self.last_attempt = 0
            self.side_votes = deque(maxlen=16)
            self.side_hint = 0
            self.turning = False
            self.settle_until = -1.
            self.goal = None
            self.bad_nav = 0
            self.good_nav = 0
            self.gap = False
            self.relock_path = 0.
            self.last_tx = bytes(8),False
            self.clock_floor = None
            self.scan_angles = []
            self.event = 'WAIT'
            self.detail = {}
            self.noted_hands = 0
            self.hand_start = None
            self.stable_hands = 0
            self.n_obstacle = 0
            self.rage_pin = None
            self.rage_passed = 0
            self.seen = 0
            self.landmarks = 0
            self.gray_ms = None
            self.last_gray_fit = None
            self.camera_lost()

    def camera_lost(self):
        with self.lock:
            self.approach.clear()
            self.camera = deque(maxlen=12)
            self.side_votes.clear()
            self.scan_hint = None
            self.side_hint = 0
            self.fov = []
            self.candidate = 'NONE'
            self.last_frame = -100.
            self.rescue_matches = 0
            self.curve_votes = self.curve_sign = 0
            self.hypotheses=[]
            self.streak = 0
            self.last_off = None
            self.delta = 0.
            if not hasattr(self,'observed') or not self.nav:
                self.observed = 0
            if not self.nav:
                self.target = None
                self.proposal = self.block_reason = 'NO_NAV'
                self.strategy = {'map':dict(state='BLOCKED',reason='NO_NAV')}

    def switch_status(self, recording=False):
        with self.lock:
            reason = ''
            if not self.web_modes or self.mode not in WEB_MODES:
                reason = '只读设备'
            elif self.nav and not self.finished:
                reason = '行驶中，模式已锁定'
            elif recording:
                reason = '录像收尾中'
            elif not self.fault_stop and not 0 <= time.monotonic()-self.idle_at <= 1.1:
                reason = '等待停车或待发车信号'
            return dict(mode=self.mode,reason=reason,token='' if reason else self.token)

    def switch_mode(self, mode, token, recording=False):
        with self.lock:
            state = self.switch_status(recording)
            if (mode not in WEB_MODES or not token or token != state['token']):
                return False
            if mode != self.mode:
                self.mode = mode
                self.rage_pin = None
                self.rage_passed = 0
                self.side_basis = 'NONE'
                self.projected = bool(self.geo.calibrated or (mode in WEB_MODES and self.geo.H is not None))
                self.epoch += 1
                self.token = secrets.token_hex(16)
                self.camera_lost()
            return True

    def estop_active(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            return bool(now < self.estop_until and not self.finished)

    def trigger_estop(self, sender, duration=1.0):
        now = time.monotonic()
        cmd = VisionDecision(speed_hint=0, source=ESTOP)
        with self.lock:
            self.estop_until = max(self.estop_until, now + duration)
            self.last_tx = sender.send(cmd), sender.ser is not None
            has_serial = sender.ser is not None
        if has_serial:
            def _burst():
                for _ in range(4):
                    time.sleep(0.025)
                    with self.lock:
                        if self.finished or time.monotonic() >= self.estop_until:
                            break
                        self.last_tx = sender.send(cmd), sender.ser is not None
            threading.Thread(target=_burst, daemon=True).start()
        return has_serial

    def transmit(self, sender, cmd, epoch):
        # A switch must not race a frame already being processed.
        with self.lock:
            if time.monotonic() < self.estop_until and not self.finished:
                return sender.send(VisionDecision(speed_hint=0, source=ESTOP)), sender.ser is not None
            if self.mode=='observe' or epoch!=self.epoch or self.finished:
                return bytes(8),False
            n = self.nav
            in_rescue = bool(n and n.window and n.allowed and n.recovery != 3)
            fresh = n and 0 <= time.monotonic()-self.received <= (.35 if in_rescue else .15) and self.good_nav >= (1 if in_rescue else 2)
            side = fresh and not n.recovery and (
                (cmd.source == SIDE and n.phase in (CHECK, SCAN)) or
                (cmd.source == PRESET and self.mode == 'rage' and n.phase == CHECK
                 and self.rage_pin is not None))
            guide = fresh and cmd.source in (MAP_DRIVE,MAP_TURN) and n.allowed and n.window
            if fresh and n.recovery==4 and cmd.source!=MAP_TURN:
                guide=False
            if (fresh and n.window and n.allowed and not guide and
                    self.proposal == 'HOLD' and self.block_reason in ('SETTLE','RANGE_WAIT','CONFLICT','REPLAN','CLEARANCE','FRONT','CROSS_DONE') and
                    'map' not in self.disabled):
                cmd = VisionDecision(speed_hint=0,source=MAP_WAIT)
            elif not (side or guide or (fresh and cmd.source==REALIGN and
                    n.phase==FOLLOW and not n.recovery and self._request_ready(time.monotonic()))):
                cmd = VisionDecision(speed_hint=0)
            return sender.send(cmd),sender.ser is not None

    def on_report(self, sender, line):
        # Only the serial reader sends commands. Camera open/read latency cannot
        # starve the 25 Hz control loop. No serial traffic in observation mode.
        with self.lock:
            if re.fullmatch(r'SPEED1 [0-9]{1,10}',line):
                now = time.monotonic()
                self.speed.report(int(line.split()[1]), sender,
                    self.web_modes and self.nav is None and not self.finished and
                    0 <= now-self.idle_at < .35 and not self.estop_active(now))
                return
            n = self.receive(line)
            if n:
                now = time.monotonic()
                # Bound queuing delay independently of the time Python just
                # spent draining a batch of already stale serial packets.
                offset = now-n.ms*.001
                self.clock_floor = offset if self.clock_floor is None else min(offset,self.clock_floor)
                if not n.window and offset-self.clock_floor>.12:
                    self.good_nav = 0
                    self.scan_hint = None
                    self.side_votes.clear()
                cmd = self.command(now)
                self.last_tx = self.transmit(sender, cmd, self.epoch)

    def accept_log(self, line):
        """Older boards repeat STOP every 500 ms. Keep one complete fault report."""
        with self.lock:
            if not self.fault_stop or line.startswith(('SONAR AVOIDANCE','WAIT ALL_BLACK','WAIT CENTERED')):
                return True
            if line.startswith('NAV2 '):
                n = Nav.parse(line)
                return bool(n and n.mask==255 and n.phase==FOLLOW and
                            (not self.nav or n.ms < self.nav.ms))
            for prefix in tuple(self.tail):
                if line.startswith(prefix):
                    self.tail.remove(prefix)
                    if prefix=='VIS=':
                        self.tail.clear()
                    return True
            if line.startswith('STOP '):
                self.tail.clear()
            return False

    def _jump(self):
        self.trusted = self.pivot_origin = None
        self.echoes.clear()
        self.camera_lost()
        self.clear.clear()
        self.bends.clear()
        self.gray.clear()
        self.goal = None
        self.turning = False
        self.last_gray_fit = None
        self.good_nav = self.seen = self.follow_hits = 0
        self.relock_pending = self.gap = True
        self.relock_path = self.path
        self.error = 550.
        self.heading_conflict = True
        self.reverse_seen = False
        self.hypotheses = []
        self.votes = 0

    def receive(self, line, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if line.startswith(('SONAR AVOIDANCE','WAIT ALL_BLACK','WAIT CENTERED')):
                if self.nav or self.finished:
                    self.reset()
                wait = re.fullmatch(r'WAIT ALL_BLACK G=([01]{8})(?: ST=[A-Z]+)?',line)
                self.idle_at = now if wait and wait[1]!='11111111' else -100.
                if wait:
                    self.detail['state'] = 'WAIT'
                return
            if line in DRIVE_STATES or line.startswith(('DRIVE ','NAV2')):
                if self.idle_at>=0:
                    self.token = secrets.token_hex(16)
                self.idle_at = -100.
                if line in DRIVE_STATES:
                    self.detail['state'] = line
                elif self.detail.get('state') in (None,'WAIT'):
                    self.detail['state'] = 'DRIVING'
            if line.startswith('AVOID='):
                fields = dict(t.split('=',1) for t in line.split() if '=' in t)
                self.detail.update(fault=fields.get('FAULT'),avoid=fields.get('AVOID'))
            if line.startswith('VIS='):
                self.detail['vis'] = line
            if line.startswith('STOP GRAY CH1-8='):
                return
            if line.startswith('STOP '):
                self.idle_at = now if line=='STOP FINISH' else -100.
                self.detail['state'] = line
                if self.window is not None and self.detail.get('result') in (None,'RETRY'):
                    self.detail['result'] = line
                if line in FAULT_STOPS and not self.fault_stop:
                    self.fault_stop = True
                    self.tail = {'STOP GRAY CH1-8=', 'VERIFY_EXIT=', 'AVOID=', 'VIS='}
                if not self.finished:
                    self.event = line
                    if self.nav is not None:
                        extra = max(0, min(120, round((now - self.received) * 1000))) if 0 <= now - self.received <= 0.5 else 0
                        self.stop_ms = max(0, self.nav.ms - self.start_ms + extra)
                    else:
                        self.stop_ms = 0
                    self.timer_state = 'FINISHED' if line == 'STOP FINISH' else 'STOPPED'
                self.finished = True
                self.last_tx = bytes(8),False
                self.side_hint = 0
                self.target = None
                self.window = None
                return
            if line.startswith('BUDGET '):
                if re.fullmatch(r'BUDGET [0-9]{1,6} [0-9]{1,5} [0-9]{1,5} [0-9]{1,3} [01]',line):
                    ms,mm,turn,attempts,extended = map(int,line.split()[1:])
                    self.budget = dict(attempts=attempts,ms=max(0,(30000 if extended else 5000)-ms),
                        mm=max(0,(3000 if extended else 500)-mm),
                        deg=round(degrees(max(0,2400-turn)/self.geo.track),1),extended=bool(extended))
                return
            if line.startswith('TURN_RAW='):
                fields = dict(t.split('=',1) for t in line.split() if '=' in t)
                self.detail.update(side_source=fields.get('BY'), bypass=fields.get('SD'))
                if not self.finished:
                    self.event=line
            if line.startswith(('CHECK_RAW=', 'GUIDE=', 'VERIFY_EXIT=', 'RESCUE_EXIT=', 'ALIGN_STAGE=')):
                fields = dict(token.split('=',1) for token in line.split() if '=' in token)
                if 'CHECK_RAW' in fields:
                    self.detail['trigger'] = fields.get('WHY')
                if 'VERIFY_EXIT' in fields:
                    self.detail['verify'] = fields['VERIFY_EXIT']
                    if 'RETRY' in fields:
                        self.detail.update(retries=fields['RETRY'],result='RETRY')
                if 'RESCUE_EXIT' in fields:
                    self.detail['result'] = fields['RESCUE_EXIT']
                if 'GUIDE' in fields and fields['GUIDE']!='STOP':
                    self.detail['guide'] = fields['GUIDE']
                    self.detail['why'] = fields.get('WHY')
                    if fields.get('WHY') in ('FRONT','LEFT','RIGHT','BLOCKED','INVALID','STALE'):
                        self.detail['last_denial']=fields['WHY']
                    if fields['GUIDE']=='HANDOFF':
                        self.detail['result'] = 'HANDOFF'
                if not self.finished:
                    self.event = line
            if not line.startswith('NAV2'):
                return
            n = Nav.parse(line)
            if not n:
                # Keep the last good absolute counts. A single checksum error
                # must not erase a lap or extend a steering lease.
                self.bad_nav += 1
                self.good_nav = 0
                self.turning = False
                self.side_votes.clear()
                self.scan_hint = None
                return
            old = self.nav
            if (old and n.ms < old.ms or self.finished and old is None) and not n.phase and n.mask == 255:
                self.reset()
                old = None
            if self.finished:
                return
            if old is None:
                self.start_ms = n.ms
                self.stop_ms = None
                self.timer_state = 'RUNNING'
                self.anchored = n.mask == 255 and n.phase == FOLLOW
                self.started = True
                if not self.anchored:
                    self.error = 600.
            else:
                dt = n.ms-old.ms
                dl = (n.l-old.l)*self.geo.scale[0]
                dr = (n.r-old.r)*self.geo.scale[1]
                if dt <= 0:
                    self.good_nav = 0
                    return
                if dt > 500 or not 0 <= now-self.received <= .55 or max(abs(dl),abs(dr)) > 4+1.2*dt:
                    self._jump()
                else:
                    if dt>160 or now-self.received>.20:
                        self.good_nav = 0
                        self.side_votes.clear()
                        self.scan_hint = None
                        self.error += 35.
                    self.gap = False
                    turn = (dl-dr)/(self.geo.pivot_track if dl*dr<0 else self.geo.track)
                    if self.loss_anchor is not None and not n.window:
                        self.loss_anchor[1]+=abs(turn)
                    if self.segment is not None:
                        self.segment_yaw += abs(turn)
                    ds = (dl+dr)/2
                    if self.window is not None and self.confidence in ('LOW','LOST'):
                        self.weak_travel += (abs(dl)+abs(dr))/2
                        if self.confidence=='LOST':
                            self.blind_turn += abs(degrees(turn))
                    if self.window is not None and (self.stage == 'S_SEARCH' or self.s_latch):
                        if dl>=0 and dr>=0:
                            self.s_forward += ds
                    self.path += (abs(dl)+abs(dr))/2
                    move(self.pose,ds,turn)
                    move(self.raw,ds,turn)
                    stationary_pivot = dl*dr<0 and abs(ds)<.15*(abs(dl)+abs(dr))
                    if self.window is not None and n.allowed and n.recovery not in (3, 4):
                        if n.mask:
                            self.map_no_hit_mm = 0.
                        elif not stationary_pivot and dl >= 0 and dr >= 0 and ds > 0:
                            self.map_no_hit_mm += ds
                    self._advance_route(n,ds,turn,stationary_pivot)
                    self._check_white_falsification(n,ds,stationary_pivot)
                    # Heading error while rotating primarily affects the next
                    # translation. Do not charge a stationary pivot as an arc.
                    yaw_cost = 6 if stationary_pivot else 15
                    self.error = min(650.,self.error+abs(ds)*.038+abs(turn)*yaw_cost)
            self.nav, self.received = n, now
            if n.recovery!=4 or not old or old.recovery!=4:
                self.cross_heading = self.cross_side = None
            if old and (old.recovery==4)!=(n.recovery==4):
                self.segment=self.goal=None
                self.turning=False
                if old.recovery==4:
                    self.settle_until=now+.12
            if n.phase==FOLLOW and n.recovery==1 and self.loss_anchor is None:
                self.loss_anchor=[self.path,0.]
            elif (n.phase not in (FOLLOW,RESCUE,VERIFY) or
                  (n.phase==FOLLOW and not n.recovery and self.follow_hits>=12 and self.fixed())):
                self.loss_anchor=None
            if not n.window:
                self.turn_target = None
                self.segment = None
                self.turn_side = 0
            if (old and old.recovery==3 and n.recovery!=3 and self.sign<0 and
                    abs(wrap(tangent(self.progress)-self.pose[2]))<1.):
                self.sign = 1
                self.votes = self.curve_votes = 0
                self.hypotheses = []
                self.reverse_seen = False
                self.detour = None
            if not n.window:
                self.rescue_matches = 0
            self.good_nav += 1
            if n.phase not in (CHECK,SCAN) or n.recovery or (n.phase==CHECK and old and old.phase!=CHECK):
                self.scan_hint = None
            if n.phase not in (FOLLOW,CHECK) or n.recovery or (old and old.phase==CHECK and n.phase==FOLLOW):
                self.side_votes.clear()
                self.side_hint = 0
            # A false CHECK that returns to FOLLOW must not consume a pin.
            if n.phase == TURN_OUT and self.rage_pin is not None:
                self.rage_passed = self.rage_pin
            if n.phase != CHECK or n.recovery:
                self.rage_pin = None
            if n.phase == CHECK and (not old or old.phase!=CHECK):
                self.n_obstacle += 1
                self.detail.update(side_source=None,bypass=None,retries=0)
            if n.window and self.window is None:
                self.window = now
                self.weak_travel = self.blind_turn = 0.
                self.s_fail_since = self.s_start = None
                self.s_latch = False
                self.s_interrupt_reason = None
                self.map_no_hit_mm = 0.
                self.white_miss_mm = 0.
                self.white_falsified = False
                self.reloc_reason = None
                self.s_forward = 0.
                self.s_sign = 1
                self.last_action = None
                self.scan_angles.clear()
                self.detail.update(retries=0,result=None,last_denial=None)
                self.excluded.clear()
                self.goal = None
                self.pivot_origin = None
                self.last_attempt = 0
                if n.phase==FOLLOW:
                    self.budget = {}
            elif not n.window or not n.allowed:
                self.goal = None
                self.turning = False
                self.s_fail_since = None
                if n.mask or n.phase == VERIFY:
                    if self.s_latch:
                        self.s_interrupt_reason = 'GRAY_HIT'
                    self.s_latch = False
                    self.map_no_hit_mm = 0.
                    self.white_miss_mm = 0.
                    self.white_falsified = False
                if n.phase!=VERIFY and not n.window:
                    if self.s_latch:
                        self.s_interrupt_reason = 'WINDOW_EXIT'
                    if self.window is not None and n.phase==FOLLOW and not n.recovery:
                        self.detail['result']='HANDOFF' if n.hands>self.noted_hands else 'GRAY_OK'
                    self.window = None
                    self.s_start = None
                    self.s_latch = False
                    self.s_forward = 0.
                    self.map_no_hit_mm = 0.
                    self.white_miss_mm = 0.
                    self.white_falsified = False
            if n.active==4:
                self.last_action=dict(ms=n.ms,pwm=[n.pwm_l,n.pwm_r],enc=[n.l,n.r])
            if n.phase==VERIFY and self.window is not None:
                self.stage='VERIFY'
            if n.phase in (CHECK,SCAN):
                if self.marker and (now-self.check_at>1.2 or abs(self.progress-self.check_progress)>20):
                    self.marker = None
                    self.approach.clear()
                self.check_at, self.check_progress = now,self.progress
                self._plot_obstacle(now)
            elif n.phase!=FOLLOW or (self.marker and
                    (now-self.check_at>1.2 or abs(self.progress-self.check_progress)>20)):
                # Freeze the marker on turn-out. A short CHECK -> FOLLOW -> CHECK
                # on the same approach, without an actual bypass, keeps one marker.
                self.approach.clear()
                self.marker = None
            if n.active in (8,16) or (n.active==4 and n.pwm_l*n.pwm_r<0):
                self.scan_angles.append([round(degrees(self.pose[2]),1),n.active,*xy(self.pose)])
                self.scan_angles = self.scan_angles[-300:]
            if n.front>=180 and min(n.left,n.right)>=200:
                self.clear.append((now,self.pose.copy()))
            else:
                self.last_block = now
                self.pivot_origin = None
            self._match_gray(n,now)
            self.peak=max(self.peak,round(self.station))
            if self.fixed() and self.seen>=8 and n.phase==FOLLOW and not n.recovery and self.follow_hits>=3 and self.loss_anchor is None:
                self.last_fix=xy(self.pose)+[round(degrees(self.pose[2]),1)]
                self.trusted=(now,self.path,self.raw.copy(),self.pose.copy())
            if self.anchored and not self.gap and (n.window or n.phase in (5,8) or n.recovery):
                for a,r in zip(self.geo.angles,n.ranges):
                    if 0<r<450:
                        self.echoes.append((now,body(self.pose,r*sin(a*pi/180),self.geo.sonar+r*cos(a*pi/180))))
            if n.hands>self.noted_hands:
                self.hand_start = n.ms
                self.noted_hands = n.hands
            if n.phase==FOLLOW and not n.recovery and 0<n.mask<255:
                stripe = n.mask//(n.mask & -n.mask)
                if stripe in (1,3,7):
                    self.gray_ms = n.ms
            if self.hand_start is not None:
                if n.phase!=FOLLOW or n.recovery or self.gray_ms is None or n.ms-self.gray_ms>100:
                    self.hand_start = None
                elif n.ms-self.hand_start>=800:
                    self.stable_hands += 1
                    self.hand_start = None
            if self.anchored and not self.gap:
                self.history.append([n.ms,*xy(self.pose),*xy(self.raw),int(not self.fixed())])
                self.history_seq += 1
            return n

    def fixed(self):
        return self._localized() and self._direction()!='SUSPECT' and not self.heading_conflict and not self.relock_pending and self.good_nav>=2

    def _localized(self, max_error=155.):
        return bool(self.anchored and not self.route_end and self.error<=max_error and
                    0<=self.pose[0]<=6200 and 0<=self.pose[1]<=2000)

    def _advance_route(self,n,ds,turn,stationary_pivot=False):
        # Track distance along the route independently of Cartesian drift.
        # An orbit contributes its forward projection, not its entire arc.
        if not self.anchored or (self.route_end and self.sign>0):
            return
        if n.phase!=FOLLOW or n.recovery:
            if self.detour is None or (n.phase==CHECK and self.nav and self.nav.phase==FOLLOW):
                self.detour = (self.station,self.raw.copy())
                self.bends.clear()
            start,p = self.detour
            forward = (self.raw[:2]-p[:2]) @ arrow(p[2])
            # The track may bend during a long detour. Couple heading, pose
            # projection, and local reachable arc without jumping branches.
            prior = max(0.,start+self.sign*min(1150.,max(0.,float(forward))))
            if self.sign > 0 and self.error < 240 and not self.heading_conflict and not self.relock_pending:
                center_i = min(len(LINE)-1, max(self.progress, round(prior/10))) if prior >= self.station else self.progress
                lo = max(0, center_i - 20)
                hi = min(len(LINE), center_i + 61)
                best_score, best_k, best_d, best_hd = 1e9, None, 1e9, 3.15
                for k in range(lo, hi):
                    d_k = float(np.linalg.norm(LINE[k] - self.pose[:2]))
                    hd_k = abs(wrap(tangent(k) - self.pose[2]))
                    sc = d_k + 90.0 * hd_k + 0.35 * abs(k * 10.0 - self.station)
                    if sc < best_score:
                        best_score, best_k, best_d, best_hd = sc, k, d_k, hd_k
                if (best_k is not None and best_d < 220.0 and best_hd < 1.05
                        and self.station - 80.0 <= best_k * 10.0 <= self.station + 350.0):
                    self.station = max(0., self.station + clip(best_k * 10.0 - self.station, 25.0))
                elif abs(prior - self.station) <= 220.0:
                    self.station = prior
            else:
                self.station = prior
            if self.error<155 and n.phase in (5,8,VERIFY) and n.mask in (8,16,24):
                j,d=nearest(body(self.pose,0,self.geo.lead),min(len(LINE)-1,round(self.station/10)),15,21)
                if d<85 and abs(wrap(tangent(j)-self.pose[2]))<.8:
                    self.station += clip(j*10-self.station,90.)
            self.follow_hits = 0
        else:
            if self.detour is not None:
                self.votes = self.curve_votes = 0
                self.hypotheses = []
                self.fit_station = None
            self.detour = None
            if self.geo.measured_scale:
                # Wheel mean already measures axle arc length on a bend.
                # Reject near-stationary counter-rotation even with wheel mismatch.
                step = 0. if stationary_pivot else max(0.,ds)
            else:
                # Compatibility with the original nominal wheel calibration.
                step = max(0.,ds-.30*abs(turn)*self.geo.track)
            self.station = max(0.,self.station+self.sign*step)
        self.route_end = self.sign>0 and self.station > COURSE['length']+120
        self.progress = min(len(LINE)-1,round(self.station/10))

    def _check_white_falsification(self, n, ds, stationary_pivot=False):
        if not self.anchored or self.gap:
            self.pred_line_hit = False
            self.actual_line_hit = bool(n.mask)
            return
        foot = body(self.pose, 0, self.geo.lead)
        _, dist = nearest(foot, self.progress, back=25, ahead=60)
        self.pred_line_hit = bool(dist <= 45.0)
        self.actual_line_hit = bool(n.mask)
        if self.window is None or not n.allowed or n.recovery in (3, 4):
            return
        if n.mask:
            self.white_miss_mm = 0.
            self.white_falsified = False
        elif self.pred_line_hit and not stationary_pivot and ds > 0:
            self.white_miss_mm += ds
            self.error = min(650., self.error + ds * 0.45)
            if self.white_miss_mm >= 95.0:
                self.white_falsified = True
                self.reloc_reason = 'ALL_WHITE_FALSIFIED'
                self.error = max(self.error, 420.)
                self.goal = None
                self.hypotheses = []
                self.curve_votes = 0

    def _fit_bend(self,off):
        # Compare the last ~0.5 m of yaw differences to nearby tangents.
        # Absolute encoder heading is deliberately excluded.
        if self.sign<0 or (self.bends and self.station-self.bends[-1][0]<12):
            return
        self.bends.append((self.station,self.raw[2]+.6*atan2(off,self.geo.lead)))
        if len(self.bends)<15:
            return
        arc,yaw=np.array(self.bends).T
        indices=np.rint((arc-self.station)/10).astype(int)
        if indices[0]>-25:
            return
        angles=np.unwrap(yaw)
        smooth=np.convolve(angles,np.ones(5)/5,'valid')
        if np.ptp(smooth)<.32:
            return
        search=np.arange(max(-indices[0],self.progress-18),min(len(LINE),self.progress+19))
        if len(search)<10:
            return
        ref=HEADINGS[search[:,None]+indices[None,2:-2]]
        diff=ref-smooth
        err=np.std(diff,axis=1)
        k=int(err.argmin())
        if err[k]<.38 and np.median(err)-err[k]>.045:
            if self.heading_conflict:
                if self.follow_hits>=18 and self.path-self.relock_path>=240 and self.seen>=14 and err[k]<.19:
                    self.heading_conflict=False
                    self.error=140.
                return
            self.station+=clip((int(search[k])-self.progress)*1.2,4.)
            self.progress=min(len(LINE)-1,round(self.station/10))

    def _direction(self):
        if not self.anchored or self.gap or (self.nav and self.nav.recovery==3):
            return 'UNKNOWN'
        if self.sign<0:
            return 'REVERSE' if self.reverse_seen else 'SUSPECT'
        if self.votes>0:
            return 'SUSPECT'
        return 'UNKNOWN' if self.heading_conflict else 'FORWARD'

    def _orient(self,off):
        # A stripe has no intrinsic direction. Count sustained disagreement
        # against the route tangent before applying any heading correction.
        delta=abs(wrap(self.pose[2]+.45*atan2(off,self.geo.lead)-tangent(self.progress)))
        if delta>2.43:
            self.votes=min(12,self.votes+1)
        elif delta<.96:
            self.votes=max(-12,self.votes-1)
        else:
            self.votes=0
        curve_rev=self.curve_sign==-1 and self.curve_votes>=2
        allow_flip_rev=(self.votes>=6 and (curve_rev or (not self.geo.calibrated and not self.heading_conflict and not self.relock_pending and self.votes>=10)))
        if (self.sign>0 and allow_flip_rev) or (self.sign<0 and self.votes<=-5):
            self.sign=-self.sign
            self.bends.clear()
            self.route_end=False
            self.reverse_start=self.path
            self.reverse_seen=False
            self.goal=None
            self.trusted=None
            self.curve_votes=0
            self.hypotheses=[]
            self.heading_conflict=True
            self.error=max(175.,self.error)
        if self.sign<0 and self.reverse_start is not None and self.votes>=8 and self.path-self.reverse_start>=110:
            self.reverse_seen=True

    def _curve(self,points,now):
        """Fit the observed stripe to two directed windows of the map.

        Anchor on the gray bar. Compare shapes in body coordinates, so a
        large odometry translation cannot by itself win the vote. Distance
        along the polyline, not image row, indexes the course.
        """
        n=self.nav
        if (not self.geo.calibrated or not self.anchored or self.gap or
                n.phase!=FOLLOW or n.recovery or not self.follow_hits or
                len(points)<6 or self.streak<2):
            return
        bits=[i for i in range(8) if n.mask & (1<<i)]
        off=6*(bits[0]+bits[-1])-42
        # Complex plane uses real forward and imaginary right.
        z=np.array([f-self.geo.lead+1j*(r-off) for r,f in points if f>self.geo.lead+20])
        if len(z)<6 or z[-1].real-z[0].real<95:
            return
        arc=np.cumsum(abs(np.diff(np.r_[0j,z])))
        if arc[-1]>800:
            return
        ix=np.linspace(0,len(z)-1,min(16,len(z))).astype(int)
        z=z[ix]
        steps=np.rint(arc[ix]/10).astype(int)
        recovering=bool(self.relock_pending or self.heading_conflict)
        span=110 if recovering else 55 if self.error>155 else 27
        centers=np.arange(max(0,self.progress-span),min(len(LINE),self.progress+span+1))
        fits=[]
        ang_w=18. if recovering else 31.
        dist_w=.35 if recovering else .58
        for sign in (1,-1):
            js=centers[(centers+sign*steps[-1]>=0)&(centers+sign*steps[-1]<len(LINE))]
            if not len(js):
                continue
            shapes=MAP_Z[js[:,None]+sign*steps]-MAP_Z[js,None]
            yaw=np.angle(shapes@z.conj())
            residual=np.mean(np.minimum(120,abs(shapes-np.exp(1j*yaw[:,None])*z)),axis=1)
            angle=abs(wrap(yaw-self.pose[2]))
            score=residual+np.minimum(angle,2.)*ang_w+abs(js-self.progress)*dist_w
            k=int(score.argmin())
            j=int(js[k])
            center=MAP_Z[j]-np.exp(1j*yaw[k])*(self.geo.lead+1j*off)
            fits.append(dict(sign=sign,j=j,pose=[round(center.real,1),round(center.imag,1),
                       round(degrees(yaw[k]),1)],score=round(float(score[k]),1),
                       residual=round(float(residual[k]),1)))
        self.curve_raw=self.raw.copy()
        self.hypotheses=sorted(fits,key=lambda h:h['score'])
        if not fits:
            return
        best=self.hypotheses[0]
        sign,j=best['sign'],best['j']
        target=np.array(best['pose'][:2])
        diff=wrap(best['pose'][2]*pi/180-self.pose[2])
        wide_ok=recovering and best['residual']<=24 and abs(diff)<=1.65
        margin_req=22 if (wide_ok and abs(diff)>.95) else 18
        if (best['residual']>36 or (abs(diff)>.95 and not wide_ok) or
                len(fits)>1 and self.hypotheses[1]['score']-best['score']<margin_req):
            self.curve_votes=0
            return
        coherent=(self.fit_station is not None and self.curve_sign==sign and now-self.curve_at<.32 and
                  abs((j-self.progress)-self.fit_station)<18)
        self.curve_votes=self.curve_votes+1 if coherent else 1
        self.curve_sign,self.fit_station=sign,j-self.progress
        self.curve_at,self.curve_path=now,self.path
        if self.curve_votes<3 or sign!=self.sign:
            return
        shift=target-self.pose[:2]
        distance=float(np.linalg.norm(shift))
        if distance>(1200 if recovering else 800):
            return
        step_mm=48. if recovering else 18.
        step_rad=.22 if recovering else .065
        yaw_step=clip((.35 if recovering else .18)*diff,step_rad)
        correction=shift*min(1.,step_mm/max(distance,1))
        self.pose[:2]+=correction
        self.pose[2]=wrap(self.pose[2]+yaw_step)
        self.station=max(0.,self.station+clip((j-self.progress)*(4 if recovering else 2),30 if recovering else 12))
        self.progress=min(len(LINE)-1,round(self.station/10))
        self.peak=max(self.peak,round(self.station))
        self.correction=dict(reason='CURVE',mm=round(float(np.linalg.norm(correction)),1),
                             deg=round(degrees(yaw_step),1),ms=n.ms)
        self.observed+=1
        if self.curve_votes>=3 and distance<160 and abs(diff)<.52:
            self.heading_conflict=self.relock_pending=False
            self.error=max(35.,.72*self.error+.28*distance)
            self.seen+=1

    def _match_gray(self,n,now):
        bits = [i for i in range(8) if n.mask & (1<<i)]
        valid = 0 < len(bits)<=3 and bits[-1]-bits[0]+1 == len(bits)
        if not valid or n.phase!=FOLLOW or n.recovery:
            self.follow_hits=0
            self.last_gray_fit=None
            if bits and not valid:
                self.gray.clear()
            return
        off=6*(bits[0]+bits[-1])-42
        if self.anchored and self.route_end:
            self._orient(off)
            return
        if self.anchored:
            # Keep correction time constants stable across a missed report
            # or a lower-rate archive. One sample still counts as one hit.
            ticks=1 if self.last_gray_fit is None else max(1,min(4,(n.ms-self.last_gray_fit)/40))
            self.last_gray_fit=n.ms
            self.follow_hits+=1
            self._orient(off)
            self._fit_bend(off)
            point=body(self.pose,off,self.geo.lead)
            j,dist=nearest(point,self.progress,12,12)
            diff=wrap(tangent(j)+(pi if self.sign<0 else 0)-self.pose[2])
            consistent=dist<min(140.,self.error+55) and abs(diff)<.95
            if self.follow_hits>=3 and self.votes<=0:
                # Keep the along-track residual bounded as well as the lateral
                # one; a centered stripe alone does not validate a candidate.
                head=tangent(self.progress)+(pi if self.sign<0 else 0)
                residual=LINE[self.progress]-point
                size=float(np.linalg.norm(residual))
                if size>45 and abs(wrap(head-self.pose[2]))<1.95 and size<850:
                    self.pose[:2]+=residual*min(.28,30*ticks/size)
                    if not consistent:
                        self.pose[2]=wrap(self.pose[2]+clip(.19*wrap(head-self.pose[2]),.13*ticks))
            if consistent:
                normal=arrow(tangent(j)+pi/2)
                self.pose[:2]+=normal*clip(float((LINE[j]-point)@normal)*(1-.62**ticks),14.)
                self.pose[2]=wrap(self.pose[2]+clip(diff*(1-.88**ticks),.055*ticks))
                self.error=max(175. if self.heading_conflict else 25.,.86*self.error+.14*dist)
                self.seen+=1
                if not self.heading_conflict and self.relock_pending and self.seen>=12 and self.follow_hits>=12 and self.path-self.relock_path>=100 and self.error<85:
                    self.relock_pending=False
            elif self.follow_hits>=5 and abs(off)<=24 and self.progress<len(LINE)-3:
                if not self.relock_pending:
                    self.relocks+=1
                    self.relock_path=self.path
                    self.relock_pending=self.heading_conflict=True
                    self.trusted=None
                    self.seen=0
                    self.clear.clear()
                    self.correction=dict(reason='CONFLICT',mm=round(dist),
                                         deg=round(degrees(diff),1),ms=n.ms)
                # Bounded lateral convergence without a heading snap. Do not
                # infer direction or confidence from repeated gray hits alone.
                self.error=max(self.error,175.)
                if abs(diff)<.85 and dist<600 and self.path>self.relock_path:
                    normal=arrow(tangent(j)+pi/2)
                    self.pose[:2]+=normal*clip(float((LINE[j]-point)@normal),8.)
                    self.pose[2]=wrap(self.pose[2]+clip(diff*.08,.04))
            elif not consistent:
                self.error=min(650.,self.error+9.)
        self.gray.append((now,self.path,self.raw[2],body(self.raw,off,self.geo.lead),
                          body(self.pose,off,self.geo.lead)))

    def _landmark(self, red):
        if not self.anchored or not self.geo.calibrated or self.error>140:
            return
        for pt in red:
            right,ahead = self.geo.project([pt])[0]
            if not 80 < ahead < 550 or abs(right)>350:
                continue
            w = body(self.pose,right,ahead)
            dist = np.linalg.norm(DOTS-w,axis=1)
            idx = np.argsort(dist)
            if dist[idx[0]]<85 and dist[idx[1]]>160:
                delta = (DOTS[idx[0]]-w)*.18
                self.pose[:2] += delta
                self.delta += float(np.linalg.norm(delta))
                self.landmarks += 1
                return

    def _remember_clearance(self,box,now):
        # Retain sonar/camera exclusion points independently of display pins.
        if box is None or not self.nav or not self._localized():
            return
        x,y,w,h = box
        lateral,depth = self.geo.project([(x+w/2,y+h)])[0]
        if not 50 < depth < 1200 or abs(lateral)>900:
            return
        bearing = atan2(lateral,depth)
        choices = [(abs(bearing-a*pi/180),r) for a,r in zip(self.geo.angles,self.nav.ranges)
                   if 0<r<900 and abs(bearing-a*pi/180)<.36]
        if not choices:
            return
        _,r = min(choices)
        if abs(depth-r*cos(bearing)-self.geo.sonar)>max(150,r*.5):
            return
        pos = body(self.pose,r*sin(bearing),self.geo.sonar+r*cos(bearing))
        j,dist = nearest(pos,self.progress,16,110)
        if dist>215 or j<28 or j>=len(LINE)-27:
            return
        match = next((o for o in self.clearance_points if hypot(o['x']-pos[0],o['y']-pos[1])<155),None)
        if match is None:
            if len(self.clearance_points)>=20:
                return
            match = dict(x=float(pos[0]),y=float(pos[1]),last=-1.)
            self.clearance_points.append(match)
        if now-match['last']>=.105:
            for k,v in zip(('x','y'),pos):
                match[k] = round(.65*match[k]+.35*float(v),1)
            match['last'] = now

    def _line_contact(self,foot,ribbon):
        """Signed distance to the observed stripe, in the camera's ground plane.
        Both coordinates rotate together during a yaw sweep. Positive is right.
        """
        if len(ribbon)<5 or self.geo.H is None:
            return None
        points = self.geo.project(ribbon)
        points = points[(points[:,1]>=90)&(points[:,1]<=625)&(abs(points[:,0])<410)]
        if len(points)<5:
            return None
        # Fit the local direction only, keeping bends in the rest of the ribbon.
        right,depth = foot
        k = int(np.argmin(abs(points[:,1]-depth)))
        if abs(points[k,1]-depth)>38:
            return None
        local = points[max(0,k-3):k+4]
        dr,df = local[-1]-local[0]
        if df<12 or abs(dr)>2.5*df:
            return None
        length = hypot(dr,df)
        residual = ((local[:,0]-local[0,0])*df-(local[:,1]-local[0,1])*dr)/length
        if max(abs(residual))>18:
            return None
        delta = foot-points[k]
        cross = float((delta[0]*df-delta[1]*dr)/length)
        if not 28<=abs(cross)<=210:
            return None
        # The projected path length to the foot of the normal is more stable
        # on a bend than extrapolating the current vehicle heading.
        arc = hypot(*points[0])+sum(np.linalg.norm(np.diff(points[:k+1],axis=0),axis=1))
        arc += clip(float((delta[0]*dr+delta[1]*df)/length),90.)
        return arc,cross

    def _obstacle(self,box,ribbon,now):
        # Local votes use the stripe at the foot of the obstacle. A map pin
        # is optional and never serves as a reusable steering command.
        n = self.nav
        if (box is None or not n or n.phase not in (FOLLOW,CHECK,SCAN) or n.recovery
                or self.geo.H is None):
            return
        x,y,w,h = box
        foot = self.geo.project([(x+w/2,y+h-1)])[0]
        right,depth = foot
        if not 100<depth<565 or abs(right)>300:
            return
        # Sonar is a range check, not a vote for left or right. A clipped base
        # may be nearer than the bottom edge of the camera image.
        bearing = atan2(right,depth)
        matches = [(abs(hypot(right,depth-self.geo.sonar)-r),r) for a,r in zip(self.geo.angles,n.ranges)
                   if 0<r<570 and abs(bearing-a*pi/180)<.58 and
                   abs(hypot(right,depth-self.geo.sonar)-r)<max(125.,r*.4)]
        if not matches:
            return
        contact = self._line_contact(foot,ribbon)
        arc,cross = contact if contact else (float(depth),None)
        if (contact and self.geo.calibrated and n.phase in (FOLLOW,CHECK)
                and (not self.side_votes or now-self.side_votes[-1][0]>=.04)):
            # Associate by sonar distance even when the box is clipped.
            self.side_votes.append((now,self.path+min(matches)[1]*cos(bearing)+self.geo.sonar,
                                    cross,self.raw[2],self.path))
        if not self.fixed() or (self.approach and now-self.approach[-1][0]<.085):
            return
        if self.sign<0:
            return
        j = round(self.progress+arc/10)
        if 28<=j<len(LINE)-27:
            self.approach.append((now,j,cross))
            if n.phase in (CHECK,SCAN):
                self._plot_obstacle(now)

    def _plot_obstacle(self,now):
        if not self.fixed():
            return
        while self.approach and now-self.approach[0][0]>1.9:
            self.approach.popleft()
        # Only publish a physical encounter after STM32 checks a close object.
        votes = [(j,d) for _,j,d in self.approach if -5<=j-self.progress<=47]
        if len(votes)<2:
            return
        j0 = median(j for j,_ in votes)
        votes = [(j,d) for j,d in votes if abs(j-j0)<=16]
        if len(votes)<2:
            return
        measured = [(j,d) for j,d in votes if d is not None]
        left = [(j,d) for j,d in measured if d<0]
        right = [(j,d) for j,d in measured if d>0]
        strongest = left if len(left)>len(right) else right
        clear = len(strongest)>=2 and len(strongest)*4>=len(measured)*3
        if self.marker is None:
            if len(self.obstacles)>=20:
                return
            self.marker = dict(track=True,side='?',hits=0)
            self.obstacles.append(self.marker)
        mark = self.marker
        if mark['side']!='?' and (not clear or (strongest is left)!=(mark['side']=='L')):
            return
        if len(votes)<mark['hits']:
            return
        side = ('L' if strongest is left else 'R') if clear else '?'
        j = round(median(i for i,_ in (strongest if clear else votes)))
        offset = float(median(d for _,d in strongest)) if clear else 0.
        pos = LINE[j]+offset*arrow(tangent(j)+pi/2)
        mark.update(x=round(float(pos[0]),1),y=round(float(pos[1]),1),side=side,
                    hits=len(votes),votes=len(strongest),station=j,offset=round(offset,1),
                    section=1+sum(j>=g for g in COURSE['gates']),
                    confirmed=len(votes)>=3 and self.error<110 and self.geo.calibrated)

    def _preset_pin(self, now):
        """Match the current CHECK to a surveyed obstacle, never initiate a turn."""
        n = self.nav
        if (not n or n.phase != CHECK or n.recovery or self.finished or
                'map' in self.disabled or not 0 <= now - self.received <= .15 or
                self.confidence not in ('HIGH', 'MEDIUM') or self._direction() != 'FORWARD'):
            return None
        # Station is measured in 10 mm steps. Use route progress, not the
        # CHECK count (several checks can describe the very same object).
        pin = next((p for p in RAGE_PINS if p['number'] > self.rage_passed
                    and 0 < p['station'] - self.progress <= 55), None)
        if not pin:
            return None
        left = pin['side'] == 'L'
        near, free = (n.left, n.right) if left else (n.right, n.left)
        # Mirror the STM32 CHECK thresholds. Unknown is 0, clear is 65535.
        if min(n.ranges) == 0 or free < 250:
            return None
        right, ahead = relative(self.pose, np.array([pin['x'], pin['y']]))
        distance = hypot(right, ahead - self.geo.sonar)
        if ahead <= 0:
            return None
        if n.front > 230 and near > 160:
            # No current close return: require a nearby pin along both the route
            # and the vehicle pose. STM32 independently checks APPROACH history.
            if pin['station'] - self.progress > 32 or distance > 320:
                return None
        else:
            tolerance = 125 + min(self.error, 155)
            # Pin 3, 18:35:36: the right probe saw the near face at 92 mm
            # while the mapped reference was 276-288 mm away.
            if (pin['number'] == 3 and self.rage_passed == 2 and
                    self.confidence == 'HIGH' and self.error <= 50 and
                    pin['station'] - self.progress <= 40 and 0 < near <= 160 and
                    n.front > 230 and near < distance <= 320):
                tolerance += 50
            if abs(distance - min(near, n.front)) > tolerance:
                return None
        return pin

    def _side(self, now):
        self.rage_pin = None
        if self.mode != 'rage':
            return self._live_side(now)
        pin = self._preset_pin(now)
        if not pin:
            return self._live_side(now)
        preset = OBS_LEFT if pin['side'] == 'L' else OBS_RIGHT
        self.rage_pin = pin['number']
        self.side_basis = 'PRESET'
        return preset

    def _live_side(self, now):
        side=self._local_side(now)
        self.side_basis=('SCAN_CONFIRM' if self.nav.phase==SCAN else 'LOCAL_LINE') if side else 'NONE'
        if side or not self.nav or self.nav.phase not in (CHECK,SCAN) or self.nav.recovery:
            return side
        n,m=self.nav,self.marker
        if (self.sign<0 or not self.fixed() or not self.geo.calibrated or not 0<=now-self.last_frame<=.18
            or not m or not m.get('confirmed') or m['side']=='?' or abs(m['offset'])<30
            or not 3<=m['station']-self.progress<=45):
            return 0
        # A display pin alone is never a command. Associate fresh votes with
        # the same station, current echo and approach, even on scan return.
        votes=[(t,d) for t,j,d in self.approach if d is not None and
               0<=now-t<=1.35 and abs(j-m['station'])<=12]
        if (len(votes)<2 or now-votes[-1][0]>.65 or
            any(d*m['offset']<=0 or abs(d)<24 for _,d in votes[-2:]) or
            sum(d*m['offset']>0 for _,d in votes)*4<len(votes)*3 or
            (self.side_votes and now-self.side_votes[-1][0]<.3 and
             self.side_votes[-1][2]*m['offset']<0)):
            self.side_basis='VOTE_CONFLICT'
            return 0
        r,f=relative(self.pose,np.array([m['x'],m['y']]))
        distance=hypot(r,f-self.geo.sonar)
        if f<75 or not any(0<v<450 and abs(distance-v)<115 for v in n.ranges):
            self.side_basis='ECHO_MISMATCH'
            return 0
        side=1 if m['side']=='L' else 2
        self.side_basis='CURRENT_PIN'
        if n.phase==CHECK:
            self.scan_hint=(now,self.raw[:2].copy(),side)
        return side

    def _local_side(self, now):
        n = self.nav
        if (not n or n.recovery or not self.geo.calibrated or not 0 <= now-self.last_frame <= .18):
            self.scan_hint = None
            return 0
        if n.phase==SCAN:
            # SCAN rotates the camera away from the approach. Reuse only
            # this CHECK's consensus while the same live camera is healthy.
            if self.scan_hint:
                stamp, origin, side = self.scan_hint
                if self.marker and self.marker.get('side') in ('L','R') and self.marker.get('confirmed') and (
                        (self.marker['side']=='L')!=(side==1)):
                    self.scan_hint=None
                    return 0
                if 0<=now-stamp<=4.0 and np.linalg.norm(self.raw[:2]-origin)<85:
                    return side
            return 0
        if n.phase not in (FOLLOW,CHECK):
            return 0
        ranges = [r for r in n.ranges if 0<r<570]
        votes = [(t,d-self.path,c) for t,d,c,h,path in self.side_votes if
                 0<=now-t<=1.35 and self.path-path<=300 and abs(wrap(self.raw[2]-h))<.80]
        if len(votes)<2 or now-votes[-1][0]>.95:
            return 0
        depth = median(d for _,d,_ in votes)
        if not 30<=depth<=620 or (ranges and not any(abs(depth-self.geo.sonar-r)<140 for r in ranges)):
            return 0
        votes = [(t,d,c) for t,d,c in votes if abs(d-depth)<110]
        # Two frames suffice only for a clear, consistent lateral offset
        # at the currently corroborated distance. Echo loss requires three.
        if len(votes)==2:
            (ta,da,ca),(tb,db,cb)=votes
            # A stop may separate the two observations. Require the same
            # odometry-compensated depth and a new close frontal echo.
            paired=(n.phase==CHECK and 0<n.front<=230 and now-tb<.15 and
                    tb-ta<=.55 and abs(da-db)<20 and abs(ca-cb)<18 and
                    min(abs(ca),abs(cb))>=30 and abs(depth-self.geo.sonar-n.front)<40)
            if not paired and (not ranges or now-tb>.25 or tb-ta>.32 or abs(da-db)>55 or
                    min(abs(ca),abs(cb))<45 or abs(ca-cb)>28 or
                    not any(abs(depth-self.geo.sonar-r)<70 for r in ranges)):
                return 0
        votes = [(t,c) for t,d,c in votes]
        if len(votes)<2 or now-votes[-1][0]>.95:
            return 0
        left = sum(c<0 for _,c in votes)
        if max(left,len(votes)-left)*4 < 3*len(votes) or (votes[-1][1]<0)!=(left*2>len(votes)):
            return 0
        side = 1 if left*2>len(votes) else 2
        if n.phase==CHECK:
            self.scan_hint = (now,self.raw[:2].copy(),side) if len(votes)>=3 else None
        return side

    def _grade(self,now):
        if self.white_falsified:
            self.reloc_reason = 'ALL_WHITE_FALSIFIED'
            return 'LOST'
        if self._direction()=='SUSPECT' or self.gap or self.heading_conflict or self.relock_pending or self.good_nav<2 or self.seen<8:
            return 'LOST'
        if self.anchored and self.path > 100.0:
            _, d_prog = nearest(self.pose[:2], self.progress, back=30, ahead=80)
            if d_prog > 480.0:
                self.reloc_reason = 'PROGRESS_DIVERGE'
                return 'LOST'
        if self.fixed():
            return 'HIGH'
        if self._localized(300):
            return 'MEDIUM'
        if self._localized(410) and self._prior(now) is not None:
            return 'LOW'
        return 'LOST'

    def _prior(self,now):
        if (not self.trusted or self.relock_pending or self.gap or self.route_end
                or not self.anchored or self.good_nav<2):
            return None
        t,path,raw,p=self.trusted
        if not 0<=now-t<3.0 or self.path-path>280:
            return None
        r,f=relative(raw,self.raw[:2])
        pred=body(p,r,f)
        if (np.linalg.norm(pred-self.pose[:2])>65 or
            abs(wrap(self.pose[2]-p[2]-self.raw[2]+raw[2]))>.24):
            return None
        return pred

    def _pivot_clear(self, now):
        x,y=self.pose[:2]
        # Padded V18 rear reaches farther than the nose. A pivot is valid
        # only over a recent swept corridor, never on three forward rays alone.
        radius=hypot(90,max(140,self.geo.start))
        if self.pivot_origin is not None:
            t,origin=self.pivot_origin
            if now-t>(4.5 if self.nav and self.nav.recovery==3 else 2.6) or np.linalg.norm(self.raw[:2]-origin)>32:
                self.pivot_origin=None
        self.pivot_denial=None
        if self.nav.front<180 or min(self.nav.left,self.nav.right)<200:
            self.pivot_denial='RANGE_WAIT'
        elif now-self.last_block<.12:
            self.pivot_denial='SETTLE'
        elif min(x,y,6200-x,2000-y)<radius+32+min(self.error,200.):
            self.pivot_denial='BORDER'
        elif self.pivot_origin is None and not any(
                .2<=now-t<2.6 and -350<=f<=-110 and abs(r)<95
                for t,p in reversed(self.clear) for r,f in [relative(self.pose,p[:2])]):
            self.pivot_denial='REAR'
        elif (any(hypot(o['x']-x,o['y']-y)<radius+80 for o in self.clearance_points)
              or any(np.linalg.norm(p-self.pose[:2])<radius+30 for t,p in self.echoes if now-t<.6)):
            self.pivot_denial='SWEEP_BLOCKED'
        return self.pivot_denial is None

    def _permissions(self,now):
        n=self.nav
        if n.window and n.allowed and n.recovery!=3:
            # Rescue phase: lift all software clearance/border/rear/confidence gates.
            self.pivot_denial=None
            return dict(forward=True,left=True,right=True,turn_l=True,turn_r=True)
        pivot=self._pivot_clear(now)
        drive=n.front>230 and min(n.left,n.right)>=180 and now-self.last_block>=.12
        x,y=self.pose[:2]
        if min(x,y,6200-x,2000-y)<110:
            drive=False
        if self.confidence=='LOST':
            drive=False
            cam_ok=(not self.geo.calibrated) or (0<=now-self.last_frame<=.18)
            pivot=(pivot and self._prior(now) is not None and cam_ok and
                   self.blind_turn<26 and self.error<500)
        if self.confidence in ('LOW','LOST') and self.weak_travel>=65:
            drive=pivot=False
        return dict(forward=drive,left=drive and n.left>=205,right=drive and n.right>=205,
                    turn_l=pivot and n.left>=225,turn_r=pivot and n.right>=225)

    def _map_offset(self, can_turn=True, permissions=None, now=0.):
        self.target = None
        self.map_reason = 'UNLOCALIZED'
        in_rescue = bool(self.nav and self.nav.window and self.nav.allowed and self.nav.recovery != 3)
        if in_rescue:
            if not self.anchored or self.white_falsified:
                return None
            j,dist = nearest(self.pose[:2],self.progress,24,60)
            if dist>650 or j>=len(LINE)-5:
                return None
        else:
            if not self._localized(410. if self.confidence=='LOW' else 300.) or self.relock_pending or self.seen<8 or self.good_nav<2:
                return None
            j,dist = nearest(self.pose[:2],self.progress,16,40)
            if dist>450 or j>=len(LINE)-10:
                return None
        self.map_reason = 'NO_TARGET'
        options=[]
        # Recheck the locked target each cycle. The smallest feasible turn
        # matters more than a short intercept beside an obstacle.
        candidates=list(range(max(j+9,self.progress+3),min(j+40,len(LINE)-4),3))
        if self.goal is not None and self.goal>j:
            candidates.insert(0,self.goal)
        for k in candidates:
            if not in_rescue and self.excluded.get(k,0)>now:
                continue
            r,f=relative(self.pose,LINE[k])
            length=hypot(r,f)
            angle=atan2(r,f)
            if not 105<=length<=(550 if in_rescue else 505) or abs(angle)>3.11:
                continue
            if not in_rescue and min(*LINE[k],6200-LINE[k,0],2000-LINE[k,1])<105:
                continue
            if not can_turn and abs(angle)>(.16 if self.turning else .48):
                self.map_reason = 'CLEARANCE'
                continue
            if permissions is not None:
                pivot=abs(angle)>(.16 if self.turning else .48)
                key=('turn_r' if angle>0 else 'turn_l') if pivot else (
                    'forward' if abs(angle)<.035 else 'right' if angle>0 else 'left')
                if not permissions[key]:
                    self.map_reason='CLEARANCE'
                    continue
            if not in_rescue:
                ray=(LINE[k]-self.pose[:2])/length
                if any(np.linalg.norm(v-ray*max(0,min(v@ray,length)))<130
                       for t,p in self.echoes if now-t<.55 for v in [p-self.pose[:2]]):
                    self.map_reason='CLEARANCE'
                    continue
                blocked_pt = False
                for o in self.clearance_points:
                    v=np.array([o['x'],o['y']])-self.pose[:2]
                    if np.linalg.norm(v-ray*max(0,min(v@ray,length)))<155:
                        self.map_reason = 'CLEARANCE'
                        blocked_pt = True
                        break
                if blocked_pt:
                    continue
            mismatch=abs(wrap(tangent(k)-self.pose[2]-angle))
            if mismatch<(2.2 if in_rescue else 1.65):
                options.append((abs(length-230)+80*abs(angle)+65*mismatch,k,angle))
                if k==self.goal:
                    options=[options[-1]]
                    break
        if not options:
            self.goal=None
            return None
        _,self.goal,angle=min(options)
        self.target=xy(LINE[self.goal])
        return angle

    def _camera_fit(self,points,red,now):
        self.fov = [xy(body(self.pose,r,f)) for r,f in points]
        n = self.nav
        if not n or len(points)<2:
            self.rescue_matches=0
            return False
        self._curve(points,now)
        near,far = np.array(self.fov[0]), np.array(self.fov[-1])
        if self.sign<0 or n.recovery==3:
            # Reverse fit already uses the full stripe; the legacy forward
            # endpoint filter must not pull it back to the outbound heading.
            return self.curve_sign<0 and self.curve_votes>=3 and self.curve_at==now
        j,d = nearest(near,self.progress,10,70)
        k,e = nearest(far,j,10,65)
        # A disputed pose is display-only. It can graduate while
        # stationary only through independent, consecutive near/far matches.
        stationary = (n.window and (self.relock_pending or self.error>300 or self.loss_anchor is not None) and not self.gap and
                      self.good_nav>=3 and self.geo.calibrated and not n.pwm_l and not n.pwm_r and
                      self.anchored and not self.route_end and self.error<=450)
        recover = n.window and self._prior(now) is not None
        if stationary:
            dx,dy=far-near
            tx,ty=LINE[k]-LINE[j]
            alignment=wrap(atan2(dy,dx)-atan2(ty,tx))
            close=(self.streak>=3 and k>=j+6 and d<48 and e<65 and
                   abs(alignment)<.22 and abs(wrap(self.pose[2]-tangent(j)))<.45)
            self.rescue_matches=self.rescue_matches+1 if close else 0
            if self.rescue_matches>=6:
                self.relock_pending=self.heading_conflict=False
                self.seen=max(8,self.seen)
                self.error=min(240.,max(156.,self.error))
                self.loss_anchor=None
                self.rescue_matches=0
        else:
            self.rescue_matches=0
        err_cap = 500. if recover else 155.
        good = (self._localized(err_cap) and self.seen>=6 and k>j+2 and
                d<100 and e<145 and abs(wrap(self.pose[2]-tangent(j)))<1.12)
        if good and ((self.streak>=2 and n.phase==FOLLOW and not n.recovery) or
                     (recover and self.streak>=4 and d<65 and e<95 and
                      abs(wrap(self.pose[2]-tangent(j)))<.6)):
            # Cross-track only, never move the longitudinal estimate to a
            # distant visually similar bend. Keep uncalibrated estimates passive.
            normal = arrow(tangent(j)+pi/2)
            amount = clip(float((LINE[j]-near)@normal)*.1,6.)
            if self.geo.calibrated:
                self.pose[:2] += normal*amount
                expected = LINE[k]-LINE[j]
                measured = far-near
                turn = wrap(atan2(expected[1],expected[0])-atan2(measured[1],measured[0]))
                if abs(turn)<.45:
                    self.pose[2] = wrap(self.pose[2]+.05*turn)
                if d < self.error:
                    self.error = max(28., 0.90*self.error + 0.10*d)
                self.delta = amount
                self.observed += 1
                if not self.heading_conflict and self.streak>=4 and self.seen>=10 and self.error<95:
                    self.relock_pending=False
                self._landmark(red)
        if self.projected and self.streak>=2 and n.phase in (FOLLOW,8,RESCUE):
            self.camera.append((now,self.path,self.pose[2],(2*near+far)/3))
        return good

    def decide(self, image, ribbon, box=None, red=(), ambiguous=False, healthy=True, now=None, *, map_box=None, hard_ambiguous=None, epoch=None, plan=True):
        """Update optional camera measurements. Only on_report writes UART."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if epoch is not None and self.epoch!=epoch:
                return VisionDecision(speed_hint=0)
            self.delta = 0.
            if not healthy or now-self.last_frame>.20:
                self.camera_lost()
            if not healthy or not self.nav or self.finished or not 0<=now-self.received<=.18:
                return self.command(now) if plan else None
            self.last_frame = now
            n = self.nav
            if image.finish_line and self.sign>0 and self.progress>=len(LINE)-45 and self._localized(260.):
                self.bar_ms=n.ms
            strong = (image.line_valid and not ambiguous and not image.finish_line
                      and abs(image.line_offset)<=100 and len(ribbon)>=2)
            if self.geo.calibrated:
                self._remember_clearance(box,now)
            self._obstacle(map_box,ribbon if strong else (),now)
            stable = strong and self.last_off is not None and abs(image.line_offset-self.last_off)<=32
            self.streak = (self.streak+1 if stable else 1) if strong else 0
            if not stable:
                self.curve_votes=0
                self.rescue_matches=0
            self.last_off = image.line_offset if strong else None
            points = self.geo.project(ribbon) if strong else []
            match = self._camera_fit([(r,f) for r,f in points if 65<=f<=650 and abs(r)<=500],red,now)
            self.candidate = ('MATCH' if match else 'UNMATCHED') if strong else 'NONE'
            return self.command(now) if plan else None

    def _request_ready(self,now):
        # A centered stripe by itself can never initiate a U-turn.
        if not ALLOW_REALIGN or 'realign' in self.disabled:
            return False
        n=self.nav
        return bool(self.reverse_seen and self.sign<0 and self.fixed() and
                    self.seen>=8 and self.geo.calibrated and self.curve_sign==-1 and
                    self.curve_votes>=5 and 0<=now-self.curve_at<.18 and
                    self.path-self.curve_path<70 and self.streak>=3 and self.votes>=6 and
                    n and n.phase==FOLLOW and not n.recovery and n.mask in (8,12,16,24,48) and
                    'map' not in self.disabled and self.mode in ASSIST_MODES and
                    min(n.ranges)>=225 and self._pivot_clear(now))

    def _consensus(self,now,angle):
        if self.heading_conflict or self._direction()=='SUSPECT':
            return False
        if self.confidence=='LOW' and self._prior(now) is None:
            return False
        if self.target is None or now-self.curve_at>.3 or not self.hypotheses:
            return True
        # Transport each plausible hypothesis from its observation time.
        # An ambiguous branch must support the same intercept and steering.
        for h in self.hypotheses:
            if h['score']>self.hypotheses[0]['score']+18:
                continue
            if h['sign']!=self.sign:
                return False
            p=np.array(h['pose'],float)
            p[2]*=pi/180
            p[:2]=body(p,*relative(self.curve_raw,self.raw[:2]))
            p[2]+=wrap(self.raw[2]-self.curve_raw[2])
            r,f=relative(p,np.array(self.target))
            if abs(wrap(atan2(r,f)-angle))>.42:
                return False
        return True

    def _cross_turn(self, now):
        """Freeze the forward tangent at the first stationary full-bar hit."""
        n=self.nav
        self.motion=self._permissions(now)
        self.motion.update(forward=False,left=False,right=False)
        # Progress may lag on a detour. Also protect the physical finish area.
        foot=body(self.pose,0,self.geo.lead)
        if (self.progress>=len(LINE)-45 or self.peak>=COURSE['length']-450
                or np.linalg.norm(foot-LINE[-1])<350 or self.route_end
                or (self.bar_ms is not None and 0<=n.ms-self.bar_ms<800)):
            return 'FINISH_GUARD',None
        if (self.confidence not in ('HIGH','MEDIUM') or self._direction()!='FORWARD'
                or self.gap or self.relock_pending or self.heading_conflict):
            return 'CONFLICT',None
        if self.cross_heading is None:
            if n.mask!=255:
                return 'CROSS_DONE',None
            j,d=nearest(foot,self.progress,24,55)
            if d>min(190.,max(120.,self.error)) or j>=len(LINE)-45 or j<8:
                return 'NO_TARGET',None
            heading=tangent(j)
            delta=wrap(heading-self.pose[2])
            # Do not turn onto a parallel line or perform an unrequested U-turn.
            if not .44<=abs(delta)<=1.98:
                return 'CONFLICT',None
            if d>120:
                # A displaced map fix must still give a consistent turn across
                # the adjacent 120 mm. Reject a nearby competing branch.
                for k in (j-6,j+6):
                    other=wrap(tangent(k)-self.pose[2])
                    if other*delta<=0 or not .35<=abs(other)<=2.10:
                        return 'CONFLICT',None
                for k in range(max(0,self.progress-24),min(len(LINE),self.progress+56)):
                    if abs(k-j)>18 and np.linalg.norm(LINE[k]-foot)<d+30:
                        return 'CONFLICT',None
            self.cross_heading=heading
            self.cross_side=1 if delta>0 else -1
        delta=wrap(self.cross_heading-self.pose[2])
        self.target=xy(self.pose[:2]+200*arrow(self.cross_heading))
        if delta*self.cross_side<=.13:
            return 'CROSS_DONE',None
        if abs(delta)>1.98 or not self._consensus(now,delta):
            return 'CONFLICT',None
        if not self.motion['turn_r' if self.cross_side>0 else 'turn_l']:
            return 'CLEARANCE',None
        if self.pivot_origin is None:
            self.pivot_origin=(now,self.raw[:2].copy())
        return 'CROSS_ALIGN',delta

    def _plan(self, now, preview):
        n=self.nav
        self.motion=self._permissions(now)
        if n.recovery==3:
            if not preview and now<self.settle_until:
                return 'SETTLE',None
            self.motion.update(forward=False,left=False,right=False)
            if self.confidence not in ('HIGH','MEDIUM') or self.gap or not self.reverse_seen:
                return 'CONFLICT',None
            if self.turn_target is None:
                self.turn_target=tangent(self.progress)
            delta=wrap(self.turn_target-self.pose[2])
            if abs(delta)<.12:
                return 'ALIGN_WAIT',None
            if not self.turn_side:
                self.turn_side=1 if delta>0 else -1
            if self.turn_side*delta<0 and abs(delta)<2.7:
                return 'ALIGN_WAIT',None
            key='turn_r' if self.turn_side>0 else 'turn_l'
            if not self.motion[key]:
                return 'CLEARANCE',None
            self.target=xy(self.pose[:2]+220*arrow(self.turn_target))
            return 'REALIGN',self.turn_side*min(abs(delta),.78)
        if not preview and n.window and n.allowed:
            # Rescue phase: no settle, segment brake, weak_travel, loss_anchor, conflict, or LOST veto.
            if self.budget.get('attempts',0)>self.last_attempt:
                self.last_attempt=self.budget['attempts']
                self.goal=None
            if ALLOW_S_SEARCH and 's_search' not in self.disabled:
                if self.s_latch or self.white_falsified or self.map_no_hit_mm >= 380.0:
                    self.s_latch = True
                    return 'S_LATCH', None
            angle=self._map_offset(True,self.motion,now)
            if angle is not None:
                return 'OK',angle
            return 'S_LATCH',None
        angle=self._map_offset(self.motion['turn_l'] or self.motion['turn_r'],self.motion,now)
        if angle is not None:
            return 'OK',angle
        return self.map_reason,None

    def _s_bearing(self):
        """Estimate heading angle (rad, +right) toward the local track if anchored."""
        if not self.anchored or self.white_falsified:
            return 0.0, None
        j, dist = nearest(self.pose[:2], self.progress, back=40, ahead=120)
        if dist > 650:
            return 0.0, None
        target_idx = j if dist > 250 else min(len(LINE) - 1, j + 15)
        pt = LINE[target_idx]
        r, f = relative(self.pose, pt)
        return atan2(r, f), xy(pt)

    def _s_search(self, now):
        """Unrestricted fallback S-wave search during rescue: always produces motion."""
        n = self.nav
        if (not ALLOW_S_SEARCH or 's_search' in self.disabled
                or not n or n.recovery == 3 or not n.window or not n.allowed):
            return None
        base_angle, target_pt = self._s_bearing()
        self.target = target_pt
        if target_pt is not None and abs(base_angle) > 1.15:
            ang = clip(base_angle, .85)
            if self.pivot_origin is None:
                self.pivot_origin = (now, self.raw[:2].copy())
            self.turning = True
            self.s_latch = True
            self.s_interrupt_reason = None
            self.plan_angle = round(degrees(ang), 1)
            off = round(degrees(ang) / 2)
            if off == 0:
                off = 1 if ang >= 0 else -1
            return 'MAP_TURN', VisionDecision(speed_hint=20, line_offset=off, source=MAP_TURN)
        if self.s_start is None:
            self.s_start = now
            self.s_sign = 1 if base_angle >= 0 else -1
        phase = 2 * pi * self.s_forward / 360.0
        raw_off = clip(110.0 * base_angle, 32.) + self.s_sign * 52.0 * sin(phase)
        raw_off = clip(raw_off, 65.0)
        self.s_latch = True
        self.s_interrupt_reason = None
        self.pivot_origin = None
        self.turning = False
        self.plan_angle = round(degrees(clip(base_angle, 0.55)), 1)
        return 'MAP', VisionDecision(speed_hint=20, line_offset=round(raw_off), source=MAP_DRIVE)

    def command(self,now):
        n = self.nav
        cmd = VisionDecision(speed_hint=0)
        self.proposal = 'LOCAL'
        self.target = self.plan_angle = None
        self.motion={}
        self.pivot_denial=None
        self.stage='IDLE'
        self.confidence=self._grade(now)
        if n and n.phase==CHECK:
            self.scan_hint = None
        self.side_hint = self._side(now)
        why = 'LOCAL'
        in_rescue = bool(n and n.window and n.allowed and n.recovery != 3)
        nav_ok = bool(n and 0<=now-self.received<=(.35 if in_rescue else .15) and self.good_nav>=(1 if in_rescue else 2))
        if self.finished:
            why = 'STOP'
        elif not nav_ok:
            why = 'NO_NAV'
        elif self.mode not in ASSIST_MODES:
            why = 'OBSERVE'
        elif self._request_ready(now):
            self.proposal=self.stage=why='REALIGN'
            self.plan_angle=round(degrees(wrap(tangent(self.progress)-self.pose[2])),1)
            cmd=VisionDecision(speed_hint=0,source=REALIGN)
        elif n.phase in (CHECK,SCAN) and self.side_hint:
            self.proposal='SIDE'
            cmd = VisionDecision(speed_hint=0, source=PRESET if self.rage_pin else SIDE,
                                 line_offset=self.rage_pin or 127, obs_side=self.side_hint)
        elif n.window and n.allowed and n.recovery==4:
            self.proposal='HOLD'
            self.stage='CROSS_ALIGN'
            why,delta=('DISABLED',None) if 'map' in self.disabled else self._cross_turn(now)
            if delta is not None:
                self.plan_angle=round(degrees(delta),1)
                self.proposal='MAP_TURN'
                cmd=VisionDecision(speed_hint=20,line_offset=round(degrees(delta)/2),source=MAP_TURN)
        elif n.window and n.allowed:
            self.proposal='HOLD'
            self.stage='REPLAN'
            if 'map' in self.disabled:
                why='DISABLED'
            else:
                why,angle=self._plan(now,False)
                if angle is not None:
                    self.s_fail_since=self.s_start=None
                    self.plan_angle=round(degrees(angle),1)
                    speed=21 if self.confidence=='HIGH' else 20
                    if abs(angle)>(.16 if self.turning else .48) or why in ('ADJUST','SEARCH','REALIGN'):
                        if self.pivot_origin is None:
                            self.pivot_origin=(now,self.raw[:2].copy())
                        self.turning=True
                        self.proposal='MAP_TURN'
                        self.stage='TURN' if why=='OK' else why
                        if why=='REALIGN':
                            speed=18
                        off=round(clip(degrees(angle)/2,83))
                        if off==0:
                            off=1 if angle>=0 else -1
                        cmd=VisionDecision(speed_hint=speed,line_offset=off,source=MAP_TURN)
                    else:
                        self.turning=False
                        self.pivot_origin=None
                        self.proposal='MAP'
                        self.stage='DRIVE'
                        cmd=VisionDecision(speed_hint=speed,line_offset=round(clip(145*angle,100)),source=MAP_DRIVE)
                elif n.recovery!=3:
                    fb = self._s_search(now)
                    if fb is not None:
                        self.proposal, cmd = fb
                        self.stage = why = 'S_SEARCH'
            if self.proposal=='HOLD' and why!='NO_TARGET':
                self.stage='WAIT'
        elif self.window is not None and (n.phase==VERIFY or n.mask):
            self.stage='VERIFY'
            why='GRAY'
        elif (n.recovery==1 or n.phase in (5,8)) and 'map' not in self.disabled:
            self.stage='PREPARE'
            _,angle=self._plan(now,True)
            self.plan_angle=round(degrees(angle),1) if angle is not None else None
            self.goal=None
        if cmd.source in (MAP_DRIVE,MAP_TURN) and self.segment is None:
            self.segment=self.path
            self.segment_yaw=0.
        if cmd.source!=MAP_TURN:
            self.turning=False
        self.block_reason=why
        self.strategy={'map':dict(state='ACTIVE' if self.proposal in ('MAP','MAP_TURN','REALIGN') else 'BLOCKED',reason=why)}
        return cmd

    def snapshot(self, now=None, trace=False, trail_from=None):
        with self.lock:
            n = self.nav
            now = time.monotonic() if now is None else now
            valid = bool(n and 0<=now-self.received<.2 and not self.finished)
            inactive='STOP' if self.finished else 'NO_NAV'
            actual=('BRAKE' if not valid or not (n.pwm_l or n.pwm_r) else
                    'GRAY' if n.phase==VERIFY or (n.window and n.mask and n.recovery not in (3,4)) else
                    'LOCAL' if not n.active else
                    'TURN_R' if n.pwm_l>0>n.pwm_r else 'TURN_L' if n.pwm_r>0>n.pwm_l else 'DRIVE')
            budget=dict(self.budget)
            if n and n.recovery==3 and self.window is not None:
                budget.update(ms=max(0,round(5000-1000*(now-self.window))),
                              mm=max(0,325-(3000-budget.get('mm',3000))),
                              deg=round(degrees(max(0,560-n.scan)/self.geo.pivot_track),1))
            data = dict(direction=self._direction(),peak_mm=self.peak,path_mm=round(self.path),
                hypotheses=list(self.hypotheses) if now-self.curve_at<.45 else [],
                curve_votes=self.curve_votes,correction=self.correction,last_fix=self.last_fix,
                confidence=self.confidence if valid else 'LOST',stage=self.stage if valid else inactive,
                pivot_denial=self.pivot_denial if valid else None,
                permissions=dict(self.motion) if valid else {},side_basis=self.side_basis,
                plan_angle=self.plan_angle if valid else None,actual=actual,budget=budget,
                last_action=self.last_action,
                pred_line_hit=self.pred_line_hit,actual_line_hit=self.actual_line_hit,
                white_miss_mm=round(self.white_miss_mm,1),white_falsified=self.white_falsified,
                reloc_reason=self.reloc_reason,s_latch=self.s_latch,
                s_interrupt_reason=self.s_interrupt_reason,map_no_hit_mm=round(self.map_no_hit_mm,1),
                plan=[xy(self.pose),self.target] if valid and self.target else [],
                projected=self.projected,finish_hint=bool(n and self.bar_ms is not None and 0<=n.ms-self.bar_ms<800),
                localized=bool(valid and self.fixed()),relocks=self.relocks,bad_nav=self.bad_nav,
                tx=valid and self.last_tx[1],seq=self.last_tx[0][6],
                side_hint=self.side_hint if valid else 0,estimate=bool(self.anchored and not self.gap),
                quality=('FROZEN' if not valid or self.gap else 'FIX' if self.fixed() else 'DR' if self.anchored else 'UNKNOWN'),
                age_ms=max(0,round((now-self.received)*1000)) if valid else None,
                fault_stop=self.fault_stop,mode=self.mode,disabled=sorted(self.disabled),run_ms=self.stop_ms if (self.finished and self.stop_ms is not None) else (n.ms-self.start_ms if n else 0),timer_state=self.timer_state,calibrated=self.geo.calibrated,online=valid,
                anchored=self.anchored,ended=self.finished,ms=n.ms if n else 0,
                pose=xy(self.pose)+[round(degrees(self.pose[2]),1)],raw=xy(self.raw),
                error=round(self.error),progress=self.progress,section=1+sum(
                    self.progress>=j for j in COURSE['gates']),
                obstacles=[dict(o) for o in self.obstacles],seen=self.fov,
                rage_pins=[dict(p) for p in RAGE_PINS] if self.mode == 'rage' else [],
                rage_pin=self.rage_pin if valid else None,
                memory=[xy(item[-1]) for buf in (self.gray,self.camera) for item in buf
                        if now-item[0]<.62 and self.path-item[1]<120 and
                        abs(wrap((self.raw[2] if len(item)==5 else self.pose[2])-item[2]))<.75],
                target=self.target if valid else None,delta=round(self.delta,1),matches=self.observed,
                landmarks=self.landmarks,event=self.event,encounter=self.n_obstacle,
                proposal=self.proposal if valid else 'STOP' if self.finished else 'WAIT',block_reason=self.block_reason if valid else inactive,
                strategy={k:dict(v) for k,v in self.strategy.items()} if valid else {'map':dict(state='BLOCKED',reason=inactive)},
                candidate=self.candidate,scan=self.scan_angles[-300:] if trace else [],
                angle=round(degrees(n.scan/self.geo.track),1) if n else 0,
                source=('HOLD' if n.allowed and not n.active else SOURCES[n.active]) if valid else 'STOP' if self.finished else 'WAIT',
                recovery=n.recovery if n else 0,allowed=bool(valid and n.allowed),mask=f'{n.mask:08b}'[::-1] if n else '',
                phase=PHASES[n.phase] if n else 'WAIT',ranges=n.ranges if n else (),
                pwm=[n.pwm_l,n.pwm_r] if valid else [0,0],
                used=n.used if n else 0,hands=n.hands if n else 0,stable=self.stable_hands,
                enc=[n.l,n.r] if n else [], **self.detail)
            if trace:
                data['trail_seq'] = self.history_seq
                if trail_from is None:
                    data['trail'] = list(self.history)
                    data['trail_reset'] = True
                else:
                    oldest = self.history_seq - len(self.history)
                    if trail_from < oldest or trail_from > self.history_seq:
                        data['trail'] = list(self.history)
                        data['trail_reset'] = True
                    else:
                        delta = self.history_seq - trail_from
                        data['trail'] = list(self.history)[-delta:] if delta > 0 else []
                        data['trail_reset'] = False
            return data

