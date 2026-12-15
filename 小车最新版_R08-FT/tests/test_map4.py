"""MAP4 orientation, consistency and calibration regressions."""
import json
import math
import unittest
from pathlib import Path
import sys
import tempfile
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rdk'))
from navigation import Navigator, Nav, LINE, tangent, arrow, wrap, relative
from uart_proto import REALIGN, VisionDecision, pack_vision_frame, unpack_vision_frame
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
