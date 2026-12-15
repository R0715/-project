"""MAP4 orientation, consistency and calibration regressions."""
import json
import math
import unittest
from pathlib import Path
import sys
import tempfile
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rdk'))
from navigation import (
    Navigator, Nav, LINE, tangent, arrow, wrap, relative,
    ALLOW_S_SEARCH, S_SEARCH_DELAY,
)
from uart_proto import REALIGN, MAP_DRIVE, MAP_TURN, VisionDecision, pack_vision_frame, unpack_vision_frame
from calibrate_odometry import fit


class Map4(unittest.TestCase):
    def test_odometry(self):
        rows=[['straight',1000,5800,5900]]*3
        for angle in (360,-360,360,-360):
            d=math.radians(angle)*75
            rows.append(['pivot',angle,5.8*d,-5.9*d])
            rows.append(['arc',angle,5.8*(700+d),5.9*(700-d)])
        cfg=fit(rows)
        self.assertEqual((cfg['track_drive_mm'],cfg['track_pivot_mm']),(150.,150.))
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'test.json'
            pts=[[80,200],[240,200],[80,120],[240,120],[160,220],[160,90]]
            path.write_text(json.dumps(dict(**cfg,pixels_320x240=pts,
                floor_mm=[[x-160,550-2*y] for x,y in pts])))
            geo=Navigator('observe',path).geo
            self.assertAlmostEqual(geo.scale[0]*5800,1000)
            self.assertEqual(geo.pivot_track,150.)
        with self.assertRaises(ValueError):
            fit(rows+[['straight',1000,100,100]])

    def test_measured_route_progress(self):
        n=Navigator('observe')
        n.anchored=True
        nav=Nav(5000,0,0,24,0,0,0,0,0,0,0,0,0,900,900,900)
        n._advance_route(nav,30,.2)
        self.assertAlmostEqual(n.station,30-.30*.2*n.geo.track)
        n.station=0.
        n.geo.measured_scale=True
        for turn in (0.,.2,-.2):
            n._advance_route(nav,30,turn)
        self.assertEqual(n.station,90)
        n._advance_route(nav,2,.3,stationary_pivot=True)
        n._advance_route(nav,-5,0.)
        self.assertEqual(n.station,90)
        n.sign=-1
        n._advance_route(nav,20,.2)
        self.assertEqual(n.station,70)

    def test_curve_and_direction(self):
        n=Navigator('observe')
        j=365
        n.progress,n.station=j,j*10.
        n.anchored=n.geo.calibrated=True
        n.pose=np.r_[LINE[j]+71*arrow(tangent(j)),wrap(tangent(j)+math.pi)]
        n.raw=n.pose.copy()
        n.nav=Nav(5000,0,0,24,0,0,0,0,0,0,0,0,0,900,900,900)
        n.good_nav=n.streak=10
        for i in range(13):
            n.path+=20
            n._match_gray(n.nav,i*.1)
            pts=[relative(n.pose,LINE[k]) for k in range(j-3,j-23,-1)]
            n._curve(pts,i*.1)
        self.assertEqual(n._direction(),'REVERSE')
        self.assertEqual(n.hypotheses[0]['sign'],-1)
        n._advance_route(n.nav,30,0)
        self.assertLess(n.progress,j)
        n.received=1.2
        self.assertFalse(n.command(1.2).source)
        self.assertFalse(n._request_ready(1.2))
        n.mode='live'
        n.camera_lost()
        self.assertFalse(n._request_ready(1.2))
        self.assertFalse(n.hypotheses)
        json.dumps(n.snapshot(1.2),allow_nan=False)

    def test_ambiguous(self):
        n=Navigator()
        n.target=[5200,1200]
        n.curve_at=1.
        n.curve_raw=n.raw.copy()
        n.hypotheses=[dict(sign=-1,score=25)]
        self.assertFalse(n._consensus(1.1,.1))
        self.assertTrue(n._consensus(2.,.1))

    def test_request_packet(self):
        d=VisionDecision(source=REALIGN,speed_hint=0)
        self.assertEqual(unpack_vision_frame(pack_vision_frame(d,251)),(d,251))

    def test_realign_disabled_by_default(self):
        n=Navigator('live')
        j=320
        head=wrap(tangent(j)+math.pi)
        n.anchored=n.reverse_seen=n.geo.calibrated=True
        n.pose=np.r_[LINE[j]-71*arrow(head),head]
        n.raw=n.pose.copy()
        n.sign=-1
        n.progress,n.station,n.seen=j,j*10.,20
        n.votes=10
        n.curve_votes,n.curve_sign,n.streak=8,-1,6
        n.curve_at=n.last_frame=n.received=1.0
        n.curve_path=0.
        n.good_nav=10
        n.nav=Nav(5000,0,0,24,0,0,0,0,0,0,0,0,0,900,900,900)
        rear=n.pose.copy()
        rear[:2]-=180*arrow(head)
        n.clear.append((.5,rear))
        n.error=35.
        self.assertFalse(n._request_ready(1.0))
        self.assertEqual(n.command(1.0).source, 0)

    def _rescue_nav(self, mode='live', disable=(), ranges=(900, 900, 900),
                    heading_offset=0.0, lateral_offset=200.0):
        n = Navigator(mode, disable=disable)
        j = 200
        head = wrap(tangent(j) + heading_offset)
        pos = LINE[j] + lateral_offset * arrow(tangent(j) + math.pi / 2)
        n.anchored = True
        n.progress, n.station, n.seen = j, j * 10., 20
        n.pose = np.r_[pos, head]
        n.raw = n.pose.copy()
        n.error = 265.
        # Isolate fallback behavior when primary MAP finds no intercept.
        def no_intercept(*args):
            n.map_reason='NO_TARGET'
            return None
        n._map_offset=no_intercept
        n.good_nav = 10
        n.window = 0.5
        n.received = 1.0
        n.nav = Nav(5000, 0, 0, 0, 11, 0, 1, 0, 0, 0, 0, 0, 0, *ranges)
        return n

    def test_s_search_activates_after_delay_and_waves(self):
        self.assertTrue(ALLOW_S_SEARCH)
        n = self._rescue_nav(lateral_offset=180.0)
        # Before S_SEARCH_DELAY, holds as NO_TARGET (preserves primary MAP semantics)
        cmd0 = n.command(1.0)
        self.assertEqual(cmd0.source, 0)
        self.assertEqual(n.block_reason, 'NO_TARGET')
        # After S_SEARCH_DELAY, S_SEARCH kicks in with global target and MAP_DRIVE
        t1 = 1.0 + S_SEARCH_DELAY + 0.05
        n.received = t1
        cmd1 = n.command(t1)
        self.assertEqual(cmd1.source, MAP_DRIVE)
        self.assertEqual(cmd1.speed_hint, 19)
        self.assertEqual(n.stage, 'S_SEARCH')
        self.assertIsNotNone(n.target)
        self.assertLess(cmd1.line_offset, 0)  # Biased left toward global track
        # When pose is near LINE (e.g. parallel drift), S-wave swings both left and right
        n2 = self._rescue_nav(lateral_offset=0.0)
        n2.s_fail_since = 0.0
        n2.s_start = t1
        n2.received = t1
        offs = []
        for s in (0.0, 90.0, 180.0, 270.0):
            n2.s_forward = s
            n2.segment = None
            n2.settle_until = -1.
            c = n2.command(t1)
            self.assertEqual(c.source, MAP_DRIVE)
            self.assertLessEqual(abs(c.line_offset), 62)
            offs.append(c.line_offset)
        self.assertTrue(any(o < 0 for o in offs) and any(o > 0 for o in offs), offs)

    def test_s_search_pivots_toward_track_when_facing_away(self):
        # Placed 320 mm right of track, facing perpendicular away (+pi/2)
        n = self._rescue_nav(lateral_offset=320.0, heading_offset=math.pi / 2)
        n.s_fail_since = 0.0
        n.received = 1.0
        self.assertEqual(n.command(1.0).source,0)
        rear=n.pose.copy()
        rear[:2]-=180*arrow(n.pose[2])
        n.clear.append((.5,rear))
        cmd = n.command(1.0)
        self.assertEqual(cmd.source, MAP_TURN)
        self.assertEqual(n.stage, 'S_SEARCH')
        self.assertLess(cmd.line_offset, 0)  # Track is to the left -> pivot left

    def cross_fixture(self, heading=105.):
        # Recorded stationary pose, 125952 #148. Only the authorization
        # and fresh telemetry are simulated here.
        n=Navigator('live')
        n.anchored=True
        n.geo.lead=70.
        n.pose=np.array([3959.4,896.1,math.radians(heading)])
        n.raw=n.pose.copy()
        n.progress,n.station,n.seen,n.error=203,2030.,30,248.
        n.good_nav,n.window,n.received=10,.5,1.
        n.nav=Nav(17838,22776,23990,255,11,4,1,0,0,0,4,0,66,65535,65535,1275)
        rear=n.pose.copy()
        rear[:2]-=170*arrow(n.pose[2])
        n.clear.append((.4,rear))
        return n

    def test_cross_contact_direction(self):
        n=self.cross_fixture()
        cmd=n.command(1.)
        self.assertEqual((cmd.source,cmd.line_offset,cmd.speed_hint),(MAP_TURN,29,16))
        self.assertEqual(n.stage,'CROSS_ALIGN')
        self.assertFalse(n.motion['forward'])
        head=n.cross_heading
        n.pose[2]=head+.04
        self.assertFalse(n.command(1.).source)
        self.assertEqual(n.block_reason,'CROSS_DONE')
        # Same crossing approached from the other side of the tangent.
        n=self.cross_fixture(225.)
        n.pose[:2]=np.array([3941.,964.])-70*arrow(n.pose[2])
        n.raw=n.pose.copy()
        n.clear.clear()
        n.clear.append((.5,np.r_[n.pose[:2]-180*arrow(n.pose[2]),n.pose[2]]))
        cmd=n.command(1.)
        self.assertEqual(cmd.source,MAP_TURN)
        self.assertLess(cmd.line_offset,0)

    def test_cross_contact_guards(self):
        from dataclasses import replace
        for key,value in [('mode','observe'),('error',400.),('heading_conflict',True),
                          ('relock_pending',True),('progress',750),('peak',7600),
                          ('bar_ms',17710),('sign',-1),('received',.1)]:
            n=self.cross_fixture()
            setattr(n,key,value)
            self.assertFalse(n.command(1.).source,key)
        for fields in [dict(front=120),dict(right=210),dict(allowed=0),dict(mask=0)]:
            n=self.cross_fixture()
            n.nav=replace(n.nav,**fields)
            self.assertFalse(n.command(1.).source,fields)
        n=self.cross_fixture()
        n.clear.clear()
        self.assertEqual(n.command(1.).source,0)
        self.assertEqual(n.pivot_denial,'REAR')
        n=self.cross_fixture()
        n.pose[:2]=LINE[-1]
        self.assertFalse(n.command(1.).source)
        self.assertEqual(n.block_reason,'FINISH_GUARD')

    def test_084641_stalled_pose(self):
        # Archived frame 202. No rear corridor after the prolonged stop.
        n=Navigator('live')
        n.anchored=True
        n.pose=np.array([4155.7,822.,math.radians(141.6)])
        n.progress,n.station,n.error,n.seen=145,1450.,265.,100
        n.good_nav,n.window=10,1.
        n.nav=Nav(24535,16290,17128,0,11,0,1,0,0,0,0,0,0,65535,65535,65535)
        n.received=1.
        self.assertEqual(n.command(1.).source,0)
        n.received=1.5
        first=n.command(1.5)
        self.assertEqual(first.source,MAP_DRIVE)
        self.assertEqual(n.stage,'S_SEARCH')
        self.assertFalse(n.motion['turn_l'] or n.motion['turn_r'])
        n.received=3.
        self.assertEqual(n.command(3.).line_offset,first.line_offset)

    def test_s_search_respects_map_limits(self):
        for attr,value in [('error',520.),('heading_conflict',True),('gap',True),
                           ('relock_pending',True),('sign',-1)]:
            n=self._rescue_nav()
            setattr(n,attr,value)
            n.s_fail_since=0.
            self.assertEqual(n.command(1.).source,0,attr)
        n=self._rescue_nav(lateral_offset=0.)
        n.s_fail_since=0.
        n.echoes.append((.9,n.pose[:2]+100*arrow(n.pose[2])))
        self.assertEqual(n.command(1.).source,0)
        n.echoes.clear()
        from dataclasses import replace
        n.nav=replace(n.nav,mask=3)
        self.assertEqual(n.command(1.).source,0)

    def test_short_probe_and_mat_boundary(self):
        n=self._rescue_nav(lateral_offset=0.)
        n.error=325.
        n.trusted=(.8,n.path,n.raw.copy(),n.pose.copy())
        n.s_fail_since=.7
        self.assertEqual(n.command(1.).speed_hint,14)
        n.weak_travel=66.
        self.assertEqual(n.command(1.).source,0)
        n=self._rescue_nav()
        n.pose=np.array([3100.,350.,-math.pi/2])
        n.s_fail_since=.7
        self.assertEqual(n.command(1.).source,0)
        self.assertFalse(n.motion['forward'])
        n.pose[2]=math.pi/2
        self.assertTrue(n._permissions(1.)['forward'])

    def test_s_search_respects_sonar_and_guards(self):
        # 1. Blocked ultrasonic holds safely
        n = self._rescue_nav(ranges=(150, 150, 150))
        n.s_fail_since = 0.0
        self.assertEqual(n.command(1.0).source, 0)
        # 2. Observe mode never commands
        n_obs = self._rescue_nav(mode='observe')
        n_obs.s_fail_since = 0.0
        self.assertEqual(n_obs.command(1.0).source, 0)
        # 3. Disabled via s_search or map
        for dis in (('s_search',), ('map',)):
            n_dis = self._rescue_nav(disable=dis)
            n_dis.s_fail_since = 0.0
            self.assertEqual(n_dis.command(1.0).source, 0)
        # No independent 1.2 m cutoff while the MCU still grants motion.
        n_cap = self._rescue_nav()
        n_cap.s_fail_since = 0.0
        n_cap.s_forward = 1250.
        self.assertEqual(n_cap.command(1.0).source, MAP_DRIVE)
        # 5. Side sonar < 205 mm prevents turning into that side
        n_side = self._rescue_nav(ranges=(190, 500, 900), lateral_offset=200.0)
        n_side.s_fail_since = 0.0
        n_side.s_start = 1.0
        n_side.s_sign = -1
        n_side.s_forward = 90.0  # Would normally swing left
        cmd = n_side.command(1.0)
        self.assertEqual(cmd.source, MAP_DRIVE)
        self.assertGreaterEqual(cmd.line_offset, 0)
