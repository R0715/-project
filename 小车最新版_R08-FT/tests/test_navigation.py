"""Host-only NAV2, odometry, archive HTTP and rescue-policy regression."""
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from urllib.request import urlopen, Request
from unittest.mock import Mock
from urllib.error import HTTPError

import cv2
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rdk'))
from navigation import Navigator, Nav, COURSE, LINE, tangent, arrow
from uart_proto import VisionDecision, pack_vision_frame, unpack_vision_frame, MAP, SPIN, SWEEP, MEMORY
from run_archive import RunArchive
from mjpeg_server import MjpegStreamServer
from analyze_rescue import analyze


def report(t,l=0,r=0,mask=0,phase=0,allowed=0,active=0,dist=900,hands=0):
    values = [t,l,r,mask,phase,0,allowed,active,0,0,active,hands,0,dist,dist,dist]
    check = 2
    for v in values:
        u = v & 0xffffffff
        check = (check*31+(u^(u>>16)))&65535
    return 'NAV2 '+' '.join(map(str,values+[check]))


def calibration(file):
    pixels = [[80,200],[240,200],[80,120],[240,120],[160,220],[160,90],[120,155],[220,143]]
    file.write_text(json.dumps(dict(verified_on_mat=True,pixels_320x240=pixels,
        floor_mm=[[x-160,550-2*y] for x,y in pixels])))
    return file


class Navigation(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.cal = calibration(self.root/'fixture.json')
        self.nav = Navigator('full',self.cal)
        self.blank = VisionDecision()
        self.line = VisionDecision(speed_hint=30,line_valid=True,line_offset=0)
        self.pts = [(160,220),(160,190),(160,155),(160,120)]

    def begin(self):
        nav = self.nav
        nav.receive(report(0,mask=255),0.)
        for k in range(1,35):
            nav.receive(report(k*40,round(k*10*869/151),round(k*10*876/151),24),k*.04)
            out=nav.decide(self.line,self.pts,now=k*.04)
            self.assertFalse(out.line_valid or out.source)
        self.assertTrue(nav.anchored)
        self.assertGreater(nav.seen,10)
        self.assertGreater(nav.observed,1)

    def rescue(self,n,dt=0,dist=900):
        now = 1.4+n*.04
        self.nav.receive(report(1400+n*40,1957,1972,0,11,1,dist=dist),now)
        return self.nav.decide(self.blank,[],now=now+dt)

    def test_mode_http(self):
        n=Navigator('observe',self.cal)
        server=MjpegStreamServer('127.0.0.1',0)
        server.navigator=n
        server.start()
        self.addCleanup(server.stop)
        base='http://127.0.0.1:%s'%server._server.server_port
        def status():
            with urlopen(base+'/telemetry',timeout=2) as r:
                return json.load(r)['switch']
        def change(mode, token, code, origin=base):
            req=Request(base+'/mode',json.dumps(dict(mode=mode)).encode(),
                        {'Content-Type':'application/json','Origin':origin,'X-Mode-Token':token})
            try:
                with urlopen(req,timeout=2) as r:
                    self.assertEqual(r.status,code)
                    self.assertEqual(json.load(r)['mode'],mode)
            except HTTPError as e:
                self.assertEqual(e.code,code)
                e.close()
        idle="WAIT ALL_BLACK G=00000000 ST=LOST"
        n.receive(idle)
        self.assertFalse(status()['token'])
        n.web_modes=True
        token=status()['token']
        change('full',token,400)
        change('live',token,403,'http://other.invalid')
        change('live','',409)
        n.receive('WAIT ALL_BLACK G=11111111 ST=AMBIG')
        change('live',token,409)
        n.receive(idle)
        n.idle_at-=2
        change('live',token,409)
        n.receive(idle)
        self.assertFalse(n.switch_mode('live',token,recording=True))
        sender=Mock()
        sender.send.return_value=bytes(8)
        previous=n.epoch
        self.assertFalse(n.transmit(sender,self.line,previous)[1])
        change('live',token,200)
        self.assertFalse(n.transmit(sender,self.line,previous)[1])
        sender.send.assert_not_called()
        change('observe',token,409)
        token=status()['token']
        n.receive(report(1,mask=255))
        n.transmit(sender,self.line,n.epoch)
        self.assertFalse(sender.send.call_args.args[0].line_valid)
        change('observe',token,409)
        n.receive(report(41,phase=11,allowed=1))
        self.assertTrue(n.transmit(sender,self.line,n.epoch)[1])
        self.assertTrue(sender.send.call_args.args[0].line_valid)
        n.receive('STOP FINISH')
        self.assertFalse(n.fault_stop)
        self.assertTrue(n.accept_log('STOP FINISH'))
        change('observe',status()['token'],200)
        self.assertEqual(status()['mode'],'observe')

    def test_silent_until_reset(self):
        n=Navigator('live',self.cal)
        n.web_modes=True
        server=MjpegStreamServer()
        server.navigator=n
        def feed(lines):
            for line in lines:
                if n.accept_log(line):
                    n.receive(line)
                    server.push_stm32_line(line)
        rows=['STOP AVOIDANCE','STOP GRAY CH1-8=00011000','VERIFY_EXIT=LIMIT',
              'AVOID=STOPPED FAULT=LINE_TIMEOUT','VIS=TIMEOUT(rx=0,bad=0)']
        feed(rows)
        snap=json.loads(server.get_telemetry_json())
        self.assertEqual([row['line'] for row in snap['logs']],rows)
        self.assertTrue(snap['nav']['fault_stop'])
        self.assertEqual(snap['nav']['verify'],'LIMIT')
        self.assertFalse(n.transmit(Mock(),self.line,n.epoch)[1])
        feed(rows*5+['TRACK','DRIVE T=300'])
        self.assertIsNone(json.loads(server.get_telemetry_json(snap['log_id']))['logs'])
        # Fault stop keeps logs paused and UART TX off, but allows observe/live toggle once archive closes.
        self.assertFalse(n.switch_status(recording=True)['token'])
        tok = n.switch_status()['token']
        self.assertTrue(tok)
        self.assertTrue(n.switch_mode('observe', tok))
        self.assertEqual(n.mode, 'observe')
        self.assertFalse(n.transmit(Mock(), self.line, n.epoch)[1])
        self.assertTrue(n.switch_mode('live', n.switch_status()['token']))
        self.assertEqual(n.mode, 'live')
        feed(['SONAR AVOIDANCE | R08-FT | NAV2','WAIT ALL_BLACK G=00000000 ST=LOST'])
        self.assertFalse(n.fault_stop)
        self.assertTrue(n.switch_status()['token'])
        self.assertTrue(n.accept_log('TRACK'))
        self.assertEqual(n.mode,'live')

    def test_service_started_after_stop(self):
        n = Navigator('observe',self.cal)
        n.receive('STOP AVOIDANCE')
        n.receive('STOP GRAY CH1-8=11111111')
        n.receive('WAIT ALL_BLACK G=00111110')
        self.assertIsNotNone(n.receive(report(5000,mask=255),1.))
        self.assertTrue(n.snapshot(1.)['online'])

    def test_projection_and_reset(self):
        self.begin()
        self.assertGreater(self.nav.progress,15)
        self.assertTrue(self.nav.snapshot(trace=True)['trail'])
        self.nav.receive('NAV2 0 broken')
        self.assertFalse(self.nav.anchored)
        self.nav.receive('WAIT ALL_BLACK G=00000000')
        self.assertFalse(self.nav.started)
        self.assertFalse(self.nav.snapshot(trace=True)['trail'])
        self.assertIsNone(Nav.parse(report(3)+'1'))
        self.assertIsNone(Nav.parse(report(3,mask=8,phase=11,allowed=1)))
        self.assertTrue(Nav.parse(report(3,-414,32)))
        self.assertGreater(COURSE['length'],7000)

    def test_memory_map_sweep_spin_and_disconnect(self):
        self.begin()
        sources = [self.rescue(k).source for k in range(59)]
        for source in (MEMORY,MAP,SWEEP,SPIN):
            self.assertIn(source,sources)
            d=VisionDecision(speed_hint=19,line_offset=100,source=source)
            self.assertEqual(unpack_vision_frame(pack_vision_frame(d,3)),(d,3))
        self.nav.camera_lost()
        self.assertFalse(self.nav.camera or self.nav.gray)
        self.assertFalse(self.rescue(59).source)
        self.assertFalse(self.nav.decide(self.line,self.pts,now=3.77).line_valid)

    def test_disable_and_frozen_video(self):
        self.nav.disabled = {'memory','map','sweep','spin'}
        self.begin()
        self.assertFalse(any(self.rescue(k).source for k in range(55)))
        self.assertIsNone(self.nav.scan_start)
        self.assertEqual(self.nav.snapshot(3.56)['source'],'HOLD')
        for k in range(55,57):
            t = 1.4+k*.04
            self.nav.receive(report(1400+k*40,1957,1972,0,11,1),t)
            cmd = self.nav.decide(self.line,self.pts,now=t)
        self.assertTrue(cmd.line_valid)
        self.nav.decide(self.line,self.pts,healthy=False,now=t+.01)
        self.assertFalse(self.nav.decide(self.line,self.pts,now=t+.02).line_valid)
        self.assertTrue(self.nav.blocked_window)

    def test_wrong_heading_during_search(self):
        self.begin()
        for k in range(26):
            cmd = self.rescue(k)
        self.assertEqual(cmd.source,SWEEP)
        self.nav.pose[2] += np.pi
        for k in range(26,32):
            t = 1.4+k*.04
            self.nav.receive(report(1400+k*40,1957,1972,0,11,1),t)
            self.assertFalse(self.nav.decide(self.line,self.pts,now=t).line_valid)
        self.assertEqual(self.nav.candidate,'UNMATCHED')

    def test_record_limit_and_no_camera(self):
        rec = RunArchive(self.root/'runs',8)
        self.nav.receive(report(100,mask=255),1.)
        rec.push(1.,b'',self.nav.snapshot(1.))
        rec.push(1.4,b'x'*(8*1024**2),self.nav.snapshot(1.1))
        rec.close()
        self.assertIn('storage limit',rec.error)
        key, = rec.keys()
        row, = rec.read(key)
        self.assertEqual(row['size'],0)
        self.assertEqual(row['run_ms'],0)
        with self.assertRaises(ValueError):
            rec.read(key,0)

    def test_observe_and_clearance(self):
        self.nav.mode='observe'
        self.begin()
        self.assertFalse(any(self.rescue(k).source for k in range(60)))
        self.assertEqual(self.nav.proposal,'SPIN')
        self.nav.mode='full'
        self.assertFalse(self.rescue(60,dist=180).source)
        self.assertFalse(self.rescue(61,dt=.3).source)
        self.nav.receive('STOP LINE_LOST')
        self.assertFalse(self.nav.snapshot()['online'])

    def test_avoid_double_count(self):
        self.begin()
        for i in range(3):
            self.nav.receive(report(1400+i*120,1957,1972,0,1,dist=180),1.4+.12*i)
            self.nav.decide(self.blank,[],(150,95,20,40),now=1.4+.12*i,map_box=(150,95,20,40))
        self.assertEqual(len(self.nav.obstacles),1)
        self.assertTrue(self.nav.obstacles[0]['confirmed'])
        self.nav.receive('SONAR AVOIDANCE')
        self.assertFalse(self.nav.obstacles)

    def test_yaw_and_repeat_check(self):
        self.begin()
        nav=self.nav
        # Object changes sides IN THE IMAGE, but remains 55 mm left of stripe.
        for i,(cx,phase) in enumerate([(200,0),(100,0),(150,1),(185,0),(90,1),(190,2)]):
            t=1.4+i*.12
            nav.receive(report(1400+120*i,1957,1972,24,phase,dist=180),t)
            ribbon=[(cx+55,y) for y in range(205,95,-10)]
            nav.decide(self.line,ribbon,now=t,map_box=(cx-15,45,30,90))
            if i<2:
                self.assertFalse(nav.obstacles)
            else:
                mark,=nav.obstacles
                self.assertEqual(mark['side'],'L')
                self.assertAlmostEqual(mark['offset'],-55)
        self.assertFalse(nav.clearance_points)
        mark=nav.obstacles[0].copy()
        for i in range(3):
            t=2.12+i*.12
            nav.receive(report(2120+120*i,1957,1972,24,3,dist=180),t)
            nav.decide(self.line,self.pts,now=t,map_box=(235,45,30,90))
        self.assertEqual(nav.obstacles,[mark])
        for i in range(3):
            t=2.48+i*.12
            nav.receive(report(2480+120*i,1957,1972,24,1,dist=180),t)
            nav.decide(self.line,[(110,y) for y in range(205,95,-10)],now=t,map_box=(150,45,30,90))
        self.assertEqual([o['side'] for o in nav.obstacles],['L','R'])

    def test_conflict_and_unmatched_range(self):
        self.begin()
        for i,x in enumerate((240,80,240,80)):
            t=1.4+i*.12
            self.nav.receive(report(1400+120*i,1957,1972,24,1,dist=900 if i<2 else 180),t)
            self.nav.decide(self.line,[(x,y) for y in range(205,95,-10)],now=t,map_box=(145,45,30,90))
            if i<3:
                self.assertFalse(self.nav.obstacles)
        mark,=self.nav.obstacles
        self.assertEqual(mark['side'],'?')
        self.assertEqual(mark['offset'],0)

    def test_relock_and_bounds(self):
        self.begin()
        self.nav.pose[1]=-100
        self.assertFalse(self.nav.snapshot(1.36)['localized'])
        self.assertIsNone(self.nav._map_offset())
        for i in range(35,46):
            self.nav.receive(report(i*40,1957,1972,0,6),i*.04)
        self.assertFalse(self.nav.relocks)
        for i in range(46,57):
            self.nav.receive(report(i*40,1957,1972,24),i*.04)
        self.assertTrue(self.nav.relocks)
        self.assertTrue(self.nav.relock_pending)
        self.assertIsNone(self.nav._map_offset())
        self.assertEqual(self.nav.snapshot(2.27)['age_ms'],30)
        self.nav.station=COURSE['length']+200
        self.nav.receive(report(2280,1957,1972,24),2.28)
        self.assertFalse(self.nav.snapshot(2.28)['localized'])

    def test_paper_calibration(self):
        from calibrate_ground import fit
        data=dict(width_mm=180,image_size=[640,480],
                  rows=[[550-y,140,y,500,y] for y in (420,340,210,160)])
        cfg=fit(data)
        self.assertEqual(cfg['max_residual_mm'],0)
        self.assertFalse(cfg['verified_on_mat'])
        self.cal.write_text(json.dumps(cfg))
        self.assertFalse(Navigator('observe',self.cal).geo.calibrated)
        data['rows']=data['rows'][:2]
        with self.assertRaises(ValueError):
            fit(data)

    def test_raw_archive(self):
        rec=RunArchive(self.root/'runs')
        self.nav.receive(report(100,mask=255),1.)
        frame=np.full((60,80,3),115,np.uint8)
        rec.push(1.,frame,dict(self.nav.snapshot(1.),raw_frame=True,ribbon=[[0,20],[30,20]]))
        rec.close()
        key,=rec.keys()
        row,=rec.read(key)
        self.assertTrue(row['raw_frame'])
        self.assertEqual(row['ribbon'],[[0,20],[30,20]])
        decoded=cv2.imdecode(np.frombuffer(rec.read(key,0),np.uint8),1)
        self.assertLess(np.max(np.abs(decoded.astype(float)-115)),2)

    def test_bad_calibration(self):
        self.cal.write_text('{"pixels_320x240": [],"floor_mm":[]}')
        with self.assertRaises(ValueError):
            Navigator('full',self.cal)
        self.nav = Navigator('full')
        self.nav.receive(report(20,phase=11,allowed=1),1.)
        self.assertFalse(self.nav.decide(self.line,self.pts,now=1.).line_valid)

    def test_signed_log(self):
        e, = analyze(['GUIDE=SWEEP WHY=DRIVING PWM=-19,19','GUIDE=SPIN PWM=19,-19',
                      'GUIDE=LIVE PWM=18,20','GUIDE=HANDOFF'])
        self.assertTrue(e.returned)
        self.assertEqual(e.pwm_sources,{'SWEEP','SPIN','LIVE'})

    def test_run_http(self):
        rec=RunArchive(self.root/'runs')
        self.nav.receive(report(100,mask=255),1.)
        jpeg=cv2.imencode('.jpg',np.zeros((40,80,3),np.uint8))[1].tobytes()
        rec.push(1.,jpeg,self.nav.snapshot(1.))
        self.nav.receive('STOP FINISH')
        rec.push(1.4,jpeg,self.nav.snapshot(1.4))
        rec.push(4.6,b'',self.nav.snapshot(4.6))
        rec.close()
        self.assertFalse(rec.error)
        key,=rec.keys()
        server=MjpegStreamServer('127.0.0.1',0)
        server.navigator,server.archive=self.nav,rec
        server.start()
        self.addCleanup(server.stop)
        def fetch(path):
            with urlopen('http://127.0.0.1:%s/'%server._server.server_port+path,timeout=2) as f:
                return f.read()
        self.assertIn('丝路观测台',fetch('').decode())
        raw=np.full((60,80,3),115,np.uint8)
        server.update(raw,raw=raw)
        server.update_vision_status(dict(camera=True))
        self.assertTrue(fetch('snapshot.jpg').startswith(b'\xff\xd8'))
        self.assertEqual(json.loads(fetch('runs')),[key])
        rows=json.loads(fetch('runs/'+key))
        self.assertEqual(rows[-1]['event'],'STOP FINISH')
        self.assertEqual(fetch('runs/'+key+'/0'),jpeg)
        self.assertIn('pose',json.loads(fetch('telemetry'))['nav'])
        self.assertEqual(json.loads(fetch('course.json'))['size'],[6200,2000])
        for route in ['runs/../live.log','runs/'+key+'/99','map.js/..']:
            with self.assertRaises(HTTPError):
                fetch(route)

    def test_visual_mode_policy_and_calligraphy_preservation(self):
        # 1) Live mode with verified calibration runs full MEM -> MAP -> SWEEP -> SPIN chain.
        nav = Navigator('live', self.cal)
        nav.receive(report(0, mask=255), 0.)
        for k in range(1, 35):
            nav.receive(report(k*40, round(k*10*869/151), round(k*10*876/151), 24), k*.04)
            nav.decide(self.line, self.pts, now=k*.04)
        # Calligraphy text (ambiguous=True, hard_ambiguous=False) rejects LIVE but preserves memory & allows MAP/SWEEP/SPIN.
        sources = set()
        for k in range(60):
            now = 1.4 + k * .04
            nav.receive(report(1400+k*40, 1957, 1972, 0, 11, 1, dist=900), now)
            cmd = nav.decide(self.blank, [], ambiguous=True, hard_ambiguous=False, now=now)
            if cmd.source:
                sources.add(cmd.source)
        for s in (MEMORY, MAP, SWEEP, SPIN):
            self.assertIn(s, sources)
        # Real finish line or center obstacle (hard_ambiguous=True) stops & clears memory.
        now = 4.0
        nav.receive(report(4000, 1957, 1972, 0, 11, 1, dist=900), now)
        cmd = nav.decide(self.blank, [], ambiguous=True, hard_ambiguous=True, now=now)
        self.assertFalse(cmd.source or cmd.line_valid)
        self.assertEqual(nav.snapshot(now)['block_reason'], 'AMBIG')

    def test_unverified_calibration_gating_in_visual_mode(self):
        # Unverified mat calibration keeps visualization projected, allows gray MEM & LIVE, blocks MAP/SWEEP/SPIN.
        raw_cfg = json.loads(self.cal.read_text())
        raw_cfg['verified_on_mat'] = False
        unverified = self.root / 'unverified.json'
        unverified.write_text(json.dumps(raw_cfg))
        nav = Navigator('observe', unverified)
        nav.web_modes = True
        self.assertTrue(nav.projected)
        self.assertFalse(nav.geo.calibrated)
        nav.receive('WAIT ALL_BLACK G=00000000 ST=LOST')
        token = nav.switch_status()['token']
        self.assertTrue(nav.switch_mode('live', token, recording=False))
        self.assertTrue(nav.projected)
        nav.receive(report(0, mask=255), 0.)
        for k in range(1, 20):
            nav.receive(report(k*40, round(k*10*869/151), round(k*10*876/151), 24), k*.04)
            nav.decide(self.line, self.pts, now=k*.04)
        now = .84
        nav.receive(report(840, round(19*10*869/151), round(19*10*876/151), 0, 11, 1, dist=900), now)
        cmd = nav.decide(self.blank, [], now=now)
        self.assertEqual(cmd.source, MEMORY)
        snap = nav.snapshot(now)
        self.assertEqual(snap['strategy']['map']['reason'], 'UNCALIBRATED')
        self.assertEqual(snap['strategy']['sweep']['reason'], 'UNCALIBRATED')
        self.assertEqual(snap['strategy']['spin']['reason'], 'UNCALIBRATED')

    def test_rescue_ribbon_guides_far_track_under_calligraphy(self):
        nav = Navigator('live', self.cal)
        nav.receive(report(0, mask=255), 0.)
        for k in range(1, 35):
            nav.receive(report(k*40, round(k*10*869/151), round(k*10*876/151), 24), k*.04)
            nav.decide(self.line, self.pts, now=k*.04)
        far_ribbon = [(305 - 12 * i, 107 - 3 * i) for i in range(14)]
        # Never fires before STM32 authorizes RESCUE (allowed=0).
        nav.receive(report(1400, 1957, 1972, 0, 11, 0, dist=900), 1.40)
        self.assertFalse(nav.decide(self.blank, far_ribbon, ambiguous=True, hard_ambiguous=False, now=1.40).line_valid)
        nav.error = 281.
        nav.pose[1] = 459.
        # 3 consecutive consistent frames under allowed=1 promote RESCUE_RIBBON LIVE steering.
        cmds = []
        for k in range(3):
            now = 1.44 + k * .04
            nav.receive(report(1440+k*40, 1957, 1972, 0, 11, 1, dist=472), now)
            cmds.append(nav.decide(self.blank, far_ribbon, ambiguous=True, hard_ambiguous=False, now=now))
        self.assertFalse(cmds[0].line_valid or cmds[1].line_valid)
        self.assertTrue(cmds[2].line_valid)
        self.assertGreater(cmds[2].line_offset, 40)
        snap = nav.snapshot(1.52)
        self.assertEqual(snap['proposal'], 'LIVE')
        self.assertEqual(snap['strategy']['live']['reason'], 'RESCUE_RIBBON')
        # Hard conflict still blocks immediately.
        nav.receive(report(1560, 1957, 1972, 0, 11, 1, dist=472), 1.56)
        self.assertFalse(nav.decide(self.blank, far_ribbon, ambiguous=True, hard_ambiguous=True, now=1.56).line_valid)

    def test_sweep_and_spin_unlock_when_error_exceeds_260(self):
        self.begin()
        self.nav.error = 281.
        sources = {self.rescue(k).source for k in range(59)}
        for s in (MAP, SWEEP, SPIN):
            self.assertIn(s, sources)
        # Relock-pending + cleared history + large error must NOT block ultrasonic-clear SWEEP/SPIN.
        self.nav = Navigator('full', self.cal)
        self.begin()
        self.nav.relock_pending = True
        self.nav.clear.clear()
        self.nav.error = 450.
        sources2 = {self.rescue(k).source for k in range(59)}
        self.assertIn(SWEEP, sources2)
        self.assertIn(SPIN, sources2)
        # Ultrasonic < 330 mm still enforces CLEARANCE; past route end still stops search.
        cmd_close = self.rescue(60, dist=200)
        self.assertFalse(cmd_close.source or cmd_close.line_valid)
        self.assertEqual(self.nav.snapshot(1.4 + 60 * .04)['block_reason'], 'CLEARANCE')
        self.nav.route_end = True
        cmd_end = self.rescue(61, dist=900)
        self.assertFalse(cmd_end.source or cmd_end.line_valid)
        self.assertEqual(self.nav.snapshot(1.4 + 61 * .04)['block_reason'], 'UNLOCALIZED')


if __name__=='__main__':
    unittest.main()
