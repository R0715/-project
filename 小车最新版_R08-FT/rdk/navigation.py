"""Read-only localization and gated assistance. Coordinates: mm, +y down,
clockwise radians from map east. Body observations: (right, forward) mm.
"""
from collections import deque
from dataclasses import dataclass, replace
from math import atan2, cos, sin, pi, hypot, degrees
from pathlib import Path
import json
import re
import secrets
import threading
import time

import cv2
import numpy as np

from uart_proto import VisionDecision, MEMORY, MAP, SWEEP, SPIN

ROOT = Path(__file__).parent
COURSE = json.loads((ROOT/'course.json').read_text())
LINE = np.array(COURSE['line'])
DOTS = np.array(COURSE['dots'])
PHASES = "FOLLOW CHECK SCAN TURN_OUT SHIFT_OUT ALIGN PASS TURN_IN REJOIN STOPPED VERIFY RESCUE".split()
SOURCES = {0:'LOCAL', 1:'LIVE', 2:'MEM', 4:'MAP', 8:'SWEEP', 16:'SPIN'}
FOLLOW, VERIFY, RESCUE = 0, 10, 11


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
                or not 0 <= n.mask <= 255 or not 0 <= n.recovery <= 2 or n.allowed not in (0,1)
                or n.allowed and (n.mask or not n.window) or n.active and not n.allowed
                or max(abs(n.pwm_l), abs(n.pwm_r)) > 340 or not 0 <= n.scan <= 1000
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


HEADINGS = np.unwrap([tangent(i) for i in range(len(LINE))])


class CameraGeometry:
    """An approximate display projection until measured correspondences are supplied."""
    def __init__(self, file=None):
        cfg = json.loads(Path(file).read_text()) if file else {}
        self.calibrated = False
        self.H = None
        self.track = float(cfg.get('track_mm',147))
        self.lead = float(cfg.get('gray_mm',71))
        self.start = float(cfg.get('nose_mm',110))
        self.sonar = float(cfg.get('sonar_mm',95))
        self.angles = cfg.get('sonar_deg',[-30,0,30])
        self.wheel = cfg.get('counts_per_turn',[869,876])
        if not (100 <= self.track <= 200 and 20 <= self.lead <= self.start <= 250
                and 0 <= self.sonar <= 250 and len(self.angles)==3 and len(self.wheel)==2
                and all(100 < v < 4000 for v in self.wheel)):
            raise ValueError('invalid vehicle geometry')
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
    "AVOIDANCE AVOIDANCE_STALL MOTOR_CONFIG SYSTICK SONAR_INIT").split()}


class Navigator:
    def __init__(self, mode='live', calibration=None, disable=()):
        self.lock = threading.RLock()
        self.geo = CameraGeometry(calibration)
        self.mode = mode
        self.web_modes = False
        # An unverified measurement may be evaluated with motor TX disabled.
        self.projected = self.geo.calibrated or (mode=='observe' and self.geo.H is not None)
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
            self.history = deque(maxlen=1600)
            self.gray = deque(maxlen=12)
            self.clear = deque(maxlen=75)
            self.window = None
            self.scan_start = None
            self.scan_dir = 1
            self.scan_angles = []
            self.event = 'WAIT'
            self.detail = {}
            self.noted_hands = 0
            self.hand_start = None
            self.stable_hands = 0
            self.n_obstacle = 0
            self.seen = 0
            self.landmarks = 0
            self.gray_ms = None
            self.camera_lost()

    def camera_lost(self):
        with self.lock:
            self.camera = deque(maxlen=12)
            self.gray.clear()
            self.fov = []
            self.target = None
            self.proposal = 'NO_CAMERA'
            self.candidate = 'NONE'
            self.last_frame = -100.
            self.streak = self.blank = 0
            self.last_off = None
            self.delta = 0.
            self.observed = 0
            self.blocked_window = self.window is not None


    def switch_status(self, recording=False):
        with self.lock:
            reason = ''
            if not self.web_modes or self.mode not in ('observe','live'):
                reason = '只读设备'
            elif self.fault_stop:
                reason = '异常停车，日志已暂停，等待 STM32 复位'
            elif self.nav and not self.finished:
                reason = '行驶中，模式已锁定'
            elif recording:
                reason = '录像收尾中'
            elif not 0 <= time.monotonic()-self.idle_at <= 1.1:
                reason = '等待停车或待发车信号'
            return dict(mode=self.mode,reason=reason,token='' if reason else self.token)

    def switch_mode(self, mode, token, recording=False):
        with self.lock:
            state = self.switch_status(recording)
            if (mode not in ('observe','live') or not token or token != state['token']):
                return False
            if mode != self.mode:
                self.mode = mode
                self.projected = self.geo.calibrated or (mode=='observe' and self.geo.H is not None)
                self.epoch += 1
                self.token = secrets.token_hex(16)
                self.camera_lost()
            return True

    def transmit(self, sender, cmd, epoch):
        # A switch must not race a frame already being processed.
        with self.lock:
            if self.mode=='observe' or epoch!=self.epoch or self.finished:
                return bytes(8),False
            if self.web_modes and self.mode=='live' and (
                    not self.nav or not self.nav.allowed or self.window is None or
                    self.blocked_window or time.monotonic()-self.received > .18):
                cmd = VisionDecision(speed_hint=0)
            return sender.send(cmd),sender.ser is not None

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
        self.camera_lost()
        self.clear.clear()
        self.error = 550.
        self.anchored = False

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
                if line in FAULT_STOPS and not self.fault_stop:
                    self.fault_stop = True
                    self.tail = {'STOP GRAY CH1-8=', 'VERIFY_EXIT=', 'AVOID=', 'VIS='}
                if not self.finished:
                    self.event = line
                self.finished = True
                self.window = None
                return
            if line.startswith(('CHECK_RAW=', 'GUIDE=', 'VERIFY_EXIT=', 'RESCUE_EXIT=', 'ALIGN_STAGE=')):
                fields = dict(token.split('=',1) for token in line.split() if '=' in token)
                if 'CHECK_RAW' in fields:
                    self.detail['trigger'] = fields.get('WHY')
                if 'VERIFY_EXIT' in fields:
                    self.detail['verify'] = fields['VERIFY_EXIT']
                if 'RESCUE_EXIT' in fields:
                    self.detail['result'] = fields['RESCUE_EXIT']
                if 'GUIDE' in fields and fields['GUIDE']!='STOP':
                    self.detail['guide'] = fields['GUIDE']
                    self.detail['why'] = fields.get('WHY')
                    if fields['GUIDE']=='HANDOFF':
                        self.detail['result'] = 'HANDOFF'
                if not self.finished:
                    self.event = line
            if not line.startswith('NAV2'):
                return
            n = Nav.parse(line)
            if not n:
                self._jump()
                return
            old = self.nav
            if (old and n.ms < old.ms or self.finished and old is None) and not n.phase and n.mask == 255:
                self.reset()
                old = None
            if self.finished:
                return
            if old is None:
                self.start_ms = n.ms
                self.anchored = n.mask == 255 and n.phase == FOLLOW
                self.started = True
                if not self.anchored:
                    self.error = 600.
            else:
                dt = n.ms-old.ms
                dl = (n.l-old.l)*151/self.geo.wheel[0]
                dr = (n.r-old.r)*151/self.geo.wheel[1]
                if (not 0 < dt <= 160 or not 0 <= now-self.received <= .20
                        or max(abs(dl),abs(dr)) > 4+1.2*dt):
                    self._jump()
                else:
                    turn = (dl-dr)/self.geo.track
                    ds = (dl+dr)/2
                    self.path += (abs(dl)+abs(dr))/2
                    move(self.pose,ds,turn)
                    move(self.raw,ds,turn)
                    self._advance_route(n,ds,turn)
                    self.error = min(650.,self.error+abs(ds)*.038+abs(turn)*15)
            self.nav, self.received = n, now
            if n.window and self.window is None:
                self.window = now
                self.scan_start = None
                self.scan_angles.clear()
                self.scan_dir = 1
                self.blocked_window = False
            elif not n.window:
                self.window = None
            if n.phase == 1 and (not old or old.phase != 1):
                self.n_obstacle += 1
            if n.active in (8,16):
                self.scan_angles.append([round(degrees(self.pose[2]),1),n.active,*xy(self.pose)])
                self.scan_angles = self.scan_angles[-300:]
            if min(n.ranges)>=330:
                self.clear.append((now,self.pose.copy()))
            else:
                self.clear.clear()
            self._match_gray(n,now)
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
            if self._localized():
                self.history.append([n.ms,*xy(self.pose),*xy(self.raw)])
            return n

    def _localized(self):
        return bool(self.anchored and not self.route_end and self.error<=155 and
                    0<=self.pose[0]<=6200 and 0<=self.pose[1]<=2000)

    def _advance_route(self,n,ds,turn):
        # Track distance along the route independently of Cartesian drift.
        # An orbit contributes its forward projection, not its entire arc.
        if not self.anchored or self.route_end:
            return
        if n.phase!=FOLLOW or n.recovery:
            if self.detour is None:
                self.detour = (self.station,self.raw.copy())
                self.bends.clear()
            start,p = self.detour
            forward = (self.raw[:2]-p[:2]) @ arrow(p[2])
            self.station = start+min(1150.,max(0.,float(forward)))
            self.follow_hits = 0
        else:
            self.detour = None
            # Undercount single-wheel pivots and oscillation. This is a
            # progress prior only, not a calibrated measurement of slip.
            self.station += max(0.,ds-.30*abs(turn)*self.geo.track)
        if self.station > COURSE['length']+120:
            self.route_end = True
        self.progress = min(len(LINE)-1,round(self.station/10))

    def _fit_bend(self,off):
        # Compare the last ~0.5 m of yaw differences to nearby tangents.
        # Absolute encoder heading is deliberately excluded.
        if self.bends and self.station-self.bends[-1][0]<12:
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
            self.station+=clip((int(search[k])-self.progress)*1.2,4.)
            self.progress=min(len(LINE)-1,round(self.station/10))

    def _match_gray(self,n,now):
        bits = [i for i in range(8) if n.mask & (1<<i)]
        valid = 0 < len(bits)<=3 and bits[-1]-bits[0]+1 == len(bits)
        if not valid or n.phase!=FOLLOW or n.recovery:
            self.follow_hits=0
            if bits and not valid:
                self.gray.clear()
            return
        off=6*(bits[0]+bits[-1])-42
        if self.anchored and not self.route_end:
            self.follow_hits+=1
            self._fit_bend(off)
            point=body(self.pose,off,self.geo.lead)
            j,dist=nearest(point,self.progress,12,12)
            diff=wrap(tangent(j)-self.pose[2])
            consistent=dist<min(140.,self.error+55) and abs(diff)<.95
            if consistent:
                normal=arrow(tangent(j)+pi/2)
                self.pose[:2]+=normal*clip(float((LINE[j]-point)@normal)*.38,14.)
                self.pose[2]=wrap(self.pose[2]+clip(diff*.12,.055))
                self.error=max(25.,.86*self.error+.14*dist)
                self.seen+=1
                self.relock_pending = self.relock_pending or self.error>155
            elif self.follow_hits>=5 and abs(off)<=24 and self.progress<len(LINE)-3:
                # Only relock after continuous single-stripe tracking. A new
                # estimate cannot grant steering until independently matched.
                j=self.progress
                head=wrap(tangent(j)-clip(atan2(off,self.geo.lead),.35))
                self.pose=np.r_[LINE[j]-self.geo.lead*arrow(head)-off*arrow(head+pi/2),head]
                self.error=175.
                self.relocks+=1
                self.relock_pending=True
                self.follow_hits=0
                self.clear.clear()
                self.camera.clear()
                self.gray.clear()
                self.seen=0
            elif not consistent:
                self.error=min(650.,self.error+9.)
        self.gray.append((now,self.path,self.pose[2],body(self.pose,off,self.geo.lead)))

    def _landmark(self, red):
        if not self.anchored or not self.projected or self.error>140:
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

    def _obstacle(self, box, now):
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
        side = 'R' if (pos-LINE[j])@arrow(tangent(j)+pi/2)>0 else 'L'
        match = next((o for o in self.obstacles if hypot(o['x']-pos[0],o['y']-pos[1])<155),None)
        if match is None:
            if len(self.obstacles)>=20:
                return
            match = dict(x=float(pos[0]),y=float(pos[1]),hits=0,last=-1.,confirmed=False)
            self.obstacles.append(match)
        if now-match['last']<.105:
            return
        for k,v in zip(('x','y'),pos):
            match[k] = round(.65*match[k]+.35*float(v),1)
        match.update(hits=match['hits']+1,last=now,side=side,
                     section=1+sum(j>=g for g in COURSE['gates']))
        match['confirmed'] = match['hits']>=3 and self.error<110 and self.geo.calibrated


    def _map_offset(self):
        if not self._localized() or self.relock_pending or self.seen<8:
            return None
        j, dist = nearest(self.pose[:2],self.progress,4,65)
        if dist>315 or j>=len(LINE)-24 or abs(wrap(tangent(j)-self.pose[2]))>1.2:
            return None
        target = LINE[j+19]
        right,forward = relative(self.pose,target)
        if forward<80 or abs(right)>265:
            return None
        self.target = xy(target)
        return round(clip(145*atan2(right,forward),100))

    def _bearing(self,items,now):
        theta = []
        for stamp,path,head,pt in reversed(items):
            if now-stamp>.62 or self.path-path>120 or abs(wrap(self.pose[2]-head))>.75:
                break
            right,fwd = relative(self.pose,pt)
            if fwd>25 and abs(right)<fwd*1.7:
                theta.append(atan2(right,fwd))
                if len(theta)==2:
                    if abs(theta[0]-theta[1])<.32:
                        return sum(theta)/2
                    break
        return None

    def _room(self,now):
        # Require recently traversed clear ground behind the axle too.
        # Cannot certify an unobserved or changing environment.
        if not self._localized() or self.relock_pending or min(self.nav.ranges)<330:
            return False
        if min(*self.pose[:2],6200-self.pose[0],2000-self.pose[1]) < 210+self.error:
            return False
        if any(hypot(o['x']-self.pose[0],o['y']-self.pose[1])<285 for o in self.obstacles):
            return False
        if not self.clear or now-self.clear[0][0]<.30:
            return False
        return self.scan_start is not None or any(
            now-t<2.6 and 170 < np.linalg.norm(p[:2]-self.pose[:2]) < 370
            and abs(wrap(p[2]-self.pose[2]))<.55 and relative(self.pose,p[:2])[1]<-140
            for t,p in self.clear)

    def _camera_fit(self,points,red,now):
        self.fov = [xy(body(self.pose,r,f)) for r,f in points]
        n = self.nav
        if not n or len(points)<2:
            return False
        near,far = np.array(self.fov[0]), np.array(self.fov[-1])
        j,d = nearest(near,self.progress,10,70)
        k,e = nearest(far,j,10,65)
        good = (self._localized() and self.seen>=6 and self.error<155 and k>j+2 and
                d<100 and e<145 and abs(wrap(self.pose[2]-tangent(j)))<1.12)
        if good and self.streak>=2 and n.phase==FOLLOW and not n.recovery:
            # Cross-track only, never move the longitudinal estimate to a
            # distant visually similar bend. Keep uncalibrated estimates passive.
            normal = arrow(tangent(j)+pi/2)
            amount = clip(float((LINE[j]-near)@normal)*.1,6.)
            if self.projected:
                self.pose[:2] += normal*amount
                expected = LINE[k]-LINE[j]
                measured = far-near
                turn = wrap(atan2(expected[1],expected[0])-atan2(measured[1],measured[0]))
                if abs(turn)<.45:
                    self.pose[2] = wrap(self.pose[2]+.05*turn)
                self.delta = amount
                self.observed += 1
                if self.streak>=4 and self.seen>=10:
                    self.relock_pending=False
                self._landmark(red)
        if self.projected and self.streak>=2 and n.phase in (FOLLOW,8,RESCUE) and self.scan_start is None:
            self.camera.append((now,self.path,self.pose[2],(2*near+far)/3))
        return good

    def decide(self, image, ribbon, box=None, red=(), ambiguous=False, healthy=True, now=None):
        """Return a wire suggestion. Only confirmed STM32 commands count as use."""
        now = time.monotonic() if now is None else now
        with self.lock:
            blank = VisionDecision(speed_hint=0)
            self.delta = 0.
            self.target = None
            if not healthy:
                self.camera_lost()
                return blank
            if self.last_frame>=0 and now-self.last_frame>.20 and self.window is not None:
                self.blocked_window = True
            if now-self.last_frame>.20:
                self.camera.clear()
                self.streak = self.blank = 0
                self.last_off = None
            self.last_frame = now
            n = self.nav
            fresh = n and not self.finished and 0 <= now-self.received <= .18
            self.proposal = 'LIVE' if image.line_valid else 'NO_LINE'
            self.candidate = 'NONE'
            if not fresh:
                self.camera.clear()
                self.fov = []
                self.proposal = 'NO_NAV'
                if n and self.window is not None:
                    self.blocked_window = True
                # Compatibility only for the old firmware without NAV2.
                return image if self.mode=='live' and n is None and not self.finished else blank
            if image.finish_line and self.progress>=len(LINE)-45 and self._localized():
                self.bar_ms=n.ms
            self._obstacle(box,now)
            strong = (image.line_valid and not ambiguous and not image.finish_line
                      and abs(image.line_offset)<=100 and len(ribbon)>=2)
            stable = strong and self.last_off is not None and abs(image.line_offset-self.last_off)<=32
            self.streak = (self.streak+1 if stable else 1) if strong else 0
            self.last_off = image.line_offset if strong else None
            self.blank = 0 if strong else self.blank+1
            points = self.geo.project(ribbon) if strong else []
            points = [(r,f) for r,f in points if 65<=f<=650 and abs(r)<=500]
            match = self._camera_fit(points,red,now)
            if strong:
                self.candidate = 'MATCH' if match else 'UNMATCHED'
            offset = self._map_offset()
            if ambiguous or image.finish_line or image.obs_side==3:
                self.camera.clear()
                self.gray.clear()
                self.candidate = self.proposal = 'AMBIG'
                return blank
            if self.mode=='live':
                return blank if self.blocked_window else image
            if not n.allowed or self.window is None or self.blocked_window:
                self.proposal = 'LOCAL' if not self.blocked_window else 'DISCONNECTED'
                return blank
            if not self.projected or (not self.geo.calibrated and self.mode!="observe"):
                self.proposal = 'UNCALIBRATED'
                return blank
            elapsed = now-self.window
            proposal = blank
            if strong and self.streak>=2 and (self.scan_start is None or
                    match and self.streak>=3 and abs(image.line_offset)<50):
                self.proposal = 'LIVE'
                proposal = image
            elif not image.obs_side and not strong and self.scan_start is None:
                a,b = self._bearing(self.gray,now),self._bearing(self.camera,now)
                if a is not None and b is not None and abs(a-b)>.5:
                    self.proposal = 'CONFLICT'
                    return blank
                bearing = b if b is not None else a
                if bearing is not None and elapsed<.7 and 'memory' not in self.disabled:
                    self.proposal = 'MEM'
                    proposal = VisionDecision(speed_hint=19,source=MEMORY,
                        line_offset=round(clip(145*bearing,100)))
                elif offset is not None and .3<=elapsed<.8 and 'map' not in self.disabled:
                    self.proposal = 'MAP'
                    proposal = VisionDecision(speed_hint=18,source=MAP,line_offset=offset)
            allow_local = 'sweep' not in self.disabled and elapsed<2.3 and n.scan<229 and n.active!=16
            allow_spin = 'spin' not in self.disabled and elapsed>1.45
            if ((allow_local or allow_spin) and not proposal.line_valid and not proposal.source and not image.obs_side
                    and elapsed>.85 and elapsed<10.4 and self._room(now)
                    and (self.scan_start is not None or self.blank>=3)):
                if self.scan_start is None:
                    self.scan_start = now
                    self.scan_dir = -1 if offset is not None and offset<0 else 1
                age = now-self.scan_start
                # Local turn, then counter-turn. No searching on the return
                # leg of the lap unless a forward observation agrees with the route.
                if allow_local and age<1.26:
                    direction = self.scan_dir if age<.45 else -self.scan_dir
                    self.proposal = 'SWEEP'
                    proposal = VisionDecision(speed_hint=19,source=SWEEP,line_offset=100*direction)
                elif allow_spin:
                    self.proposal = 'SPIN'
                    proposal = VisionDecision(speed_hint=19,source=SPIN,line_offset=100*self.scan_dir)
            return proposal if self.mode=='full' else blank

    def snapshot(self, now=None, trace=False):
        with self.lock:
            n = self.nav
            now = time.monotonic() if now is None else now
            valid = bool(n and now-self.received<.2 and not self.finished)
            data = dict(projected=self.projected,finish_hint=bool(n and self.bar_ms is not None and 0<=n.ms-self.bar_ms<800),
                localized=self._localized(),relocks=self.relocks,
                age_ms=max(0,round((now-self.received)*1000)) if valid else None,
                fault_stop=self.fault_stop,mode=self.mode,disabled=sorted(self.disabled),run_ms=n.ms-self.start_ms if n else 0,calibrated=self.geo.calibrated,online=valid,
                anchored=self.anchored,ended=self.finished,ms=n.ms if n else 0,
                pose=xy(self.pose)+[round(degrees(self.pose[2]),1)],raw=xy(self.raw),
                error=round(self.error),progress=self.progress,section=1+sum(
                    self.progress>=j for j in COURSE['gates']),
                obstacles=[dict(o) for o in self.obstacles],seen=self.fov,
                memory=[xy(pt) for buf in (self.gray,self.camera) for t,path,h,pt in buf
                        if now-t<.62 and self.path-path<120 and abs(wrap(self.pose[2]-h))<.75],
                target=self.target,delta=round(self.delta,1),matches=self.observed,
                landmarks=self.landmarks,event=self.event,encounter=self.n_obstacle,
                proposal=self.proposal,candidate=self.candidate,scan=self.scan_angles[-300:] if trace else [],
                angle=round(degrees(n.scan/self.geo.track),1) if n else 0,
                source=('HOLD' if n.allowed and not n.active else SOURCES[n.active]) if valid else 'STOP' if self.finished else 'WAIT',
                allowed=bool(valid and n.allowed),mask=f'{n.mask:08b}'[::-1] if n else '',
                phase=PHASES[n.phase] if n else 'WAIT',ranges=n.ranges if n else (),
                pwm=[n.pwm_l,n.pwm_r] if valid else [0,0],
                used=n.used if n else 0,hands=n.hands if n else 0,stable=self.stable_hands,
                enc=[n.l,n.r] if n else [], **self.detail)
            if trace:
                data['trail'] = list(self.history)
            return data

