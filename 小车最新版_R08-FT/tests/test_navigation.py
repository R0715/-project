"""Host-only NAV2, odometry, archive HTTP and rescue-policy regression."""
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from urllib.request import urlopen, Request
from unittest.mock import Mock, patch
from urllib.error import HTTPError

import cv2
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rdk'))
from navigation import Navigator, Nav, COURSE, LINE, tangent, arrow
from uart_proto import VisionDecision, pack_vision_frame, unpack_vision_frame, MAP, SPIN, SWEEP, MEMORY, MAP_TURN, MAP_DRIVE, SIDE
from run_archive import RunArchive
from mjpeg_server import MjpegStreamServer
from analyze_rescue import analyze


def report(t,l=0,r=0,mask=0,phase=0,allowed=0,active=0,dist=900,hands=0,pwm=0):
    values = [t,l,r,mask,phase,0,allowed,active,pwm,pwm,active,hands,0,dist,dist,dist]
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

    def test_estop_http(self):
        from uart_proto import VisionUartSender, ESTOP
        server=MjpegStreamServer('127.0.0.1',0)
        server.navigator=Navigator('live',self.cal)
        server.sender=VisionUartSender('none')
        server.start()
        self.addCleanup(server.stop)
        base='http://127.0.0.1:%s'%server._server.server_port
        req=Request(base+'/estop', b'{}', {'Content-Type':'application/json','Origin':base})
        with self.assertRaises(HTTPError) as exc:
            urlopen(req,timeout=2)
        self.assertEqual(exc.exception.code,503)
        exc.exception.close()
        server.sender.ser=Mock()
        server.navigator.receive(report(5000,phase=11,allowed=1))
        with urlopen(req,timeout=2) as response:
            self.assertTrue(json.load(response)['serial'])
        self.assertEqual(server.sender.ser.write.call_args.args[0][5],ESTOP)
        with urlopen(base+'/telemetry',timeout=2) as response:
            self.assertFalse(json.load(response)['estop']['confirmed'])
        server.navigator.receive("STOP ESTOP")
        with urlopen(base+'/telemetry',timeout=2) as response:
            self.assertTrue(json.load(response)['estop']['confirmed'])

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
        change('rage',token,403,'http://other.invalid')
        self.assertFalse(n.switch_mode('rage',token,recording=True))
        change('rage',token,200)
        self.assertEqual(status()['mode'],'rage')
        with urlopen(base+'/telemetry',timeout=2) as r:
            self.assertEqual(len(json.load(r)['nav']['rage_pins']),4)
        change('live',token,409)
        change('observe',status()['token'],200)
        token=status()['token']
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
        change('rage',token,409)
        n.receive(report(41,phase=11,allowed=1))
        self.assertTrue(n.transmit(sender,self.line,n.epoch)[1])
        self.assertFalse(sender.send.call_args.args[0].line_valid)
        n.receive('STOP FINISH')
        self.assertFalse(n.fault_stop)
        self.assertTrue(n.accept_log('STOP FINISH'))
        change('rage',status()['token'],200)
        change('observe',status()['token'],200)
        self.assertEqual(status()['mode'],'observe')
        self.assertFalse(n.snapshot()['rage_pins'])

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
        self.assertTrue(self.nav.anchored)
        self.assertFalse(self.nav.fixed())
        self.nav.receive('WAIT ALL_BLACK G=00000000')
        self.assertFalse(self.nav.started)
        self.assertFalse(self.nav.snapshot(trace=True)['trail'])
        self.assertIsNone(Nav.parse(report(3)+'1'))
        self.assertIsNotNone(Nav.parse(report(3,mask=8,phase=11,allowed=1)))
        self.assertTrue(Nav.parse(report(3,-414,32)))
        self.assertGreater(COURSE['length'],7000)

    def test_map_only_even_after_camera_disconnect(self):
        self.begin()
        for k in range(80):
            if k==12: self.nav.camera_lost()
            cmd=self.rescue(k)
            self.assertEqual(cmd.source, MAP_DRIVE)
        self.assertEqual(set(self.nav.strategy),{'map'})
        for source in (MAP_DRIVE, MAP_TURN, SIDE, MEMORY, MAP, SWEEP, SPIN):
            d=VisionDecision(speed_hint=19,line_offset=50,source=source)
            self.assertEqual(unpack_vision_frame(pack_vision_frame(d,3)),(d,3))

    def test_disable_and_frozen_video(self):
        self.begin()
        self.nav.disabled={'map'}
        self.assertFalse(self.rescue(0).source)
        self.assertFalse(self.nav.decide(self.line,self.pts,now=1.4).line_valid)
        self.nav.disabled.clear()
        self.assertTrue(self.nav.decide(self.blank,[],healthy=False,now=1.4).source)
        self.assertTrue(self.nav.command(1.61).source)
        self.assertFalse(self.nav.command(1.76).source)
        self.assertTrue(self.rescue(1).source)

    def rear_path(self,now):
        n=self.nav
        p=n.pose.copy()
        p[:2]-=180*arrow(p[2])
        n.clear.clear()
        n.clear.append((now-.45,p))

    def test_map_lease_and_wait(self):
        from uart_proto import MAP_WAIT
        self.begin()
        n=self.nav
        sender=Mock()
        sender.send.return_value=bytes(8)
        cmd=self.rescue(0,dist=170)
        with patch('navigation.time.monotonic',return_value=1.4):
            n.transmit(sender,cmd,n.epoch)
            sent=sender.send.call_args.args[0]
            self.assertEqual((sent.source,sent.speed_hint),(MAP_DRIVE,21))
            wait=VisionDecision(source=MAP_WAIT,speed_hint=0,line_offset=127)
            self.assertEqual(unpack_vision_frame(pack_vision_frame(wait,1)),(wait,1))
            n.mode='observe'
            n.transmit(sender,cmd,n.epoch)
            self.assertEqual(sender.send.call_count,1)
        n.receive('BUDGET 2500 120 147 3 1',1.41)
        s=n.snapshot(1.42)
        self.assertEqual(s['budget'],dict(ms=27500,mm=2880,deg=878.1,attempts=3,extended=True))
        json.dumps(s,allow_nan=False)

    def test_degraded_navigation_and_limits(self):
        self.begin()
        n=self.nav
        self.assertEqual(self.rescue(0).speed_hint,21)
        n.error=210
        self.assertEqual(self.rescue(1).speed_hint,20)
        n.error=320
        self.assertEqual(self.rescue(2).speed_hint,20)
        self.assertEqual(n.confidence,'LOW')
        n.weak_travel=66
        self.assertIn(self.rescue(3).source,(MAP_DRIVE,MAP_TURN))
        n.weak_travel=0
        n.error=430
        n.raw[2]+=.8
        n.pose[2]+=.8
        self.rear_path(1.56)
        d=self.rescue(4)
        self.assertIn(d.source,(MAP_DRIVE,MAP_TURN))
        self.assertEqual(d.speed_hint,20)
        n.blind_turn=28.
        self.assertIn(self.rescue(5).source,(MAP_DRIVE,MAP_TURN))
        n.blind_turn=0.
        n.camera_lost()
        self.assertIn(n.command(1.6).source,(MAP_DRIVE,MAP_TURN))
        n.error=310
        n.trusted=None
        self.assertIn(self.rescue(6).source,(MAP_DRIVE,MAP_TURN))

    def test_dynamic_clearance_and_replan(self):
        from dataclasses import replace
        self.begin()
        n=self.nav
        n.pose[2]+=1.9
        self.rear_path(1.36)
        self.assertEqual(self.rescue(0).source,MAP_TURN)
        n.nav=replace(n.nav,front=192,right=205)
        d=n.command(1.4)
        self.assertEqual((d.source,d.speed_hint),(MAP_TURN,21))
        self.assertTrue(n.motion['turn_l'] and n.motion['turn_r'] and n.motion['forward'])
        n.nav=replace(n.nav,left=170)
        self.assertEqual(n.command(1.4).source,MAP_TURN)
        n.nav=replace(n.nav,front=900,left=900,right=900)
        self.assertEqual(n.command(1.4).source,MAP_TURN)
        n.receive(report(1440,1957,1972,phase=8),1.44)
        self.assertFalse(n.command(1.44).source)
        self.assertEqual(n.stage,'PREPARE')

    def test_stationary_relocalization(self):
        self.begin()
        n=self.nav
        n.relock_pending=True
        n.error=175.
        n.seen=0
        for i in range(9):
            t=1.4+i*.04
            n.receive(report(1400+40*i,1957,1972,phase=11,allowed=1),t)
            n.streak=i+1
            n._camera_fit([(0,75),(25,155)],[],t)
            # Rescue does not stall while relock_pending is clearing
            self.assertIn(n.command(t).source,(MAP_DRIVE,MAP_TURN))
        self.assertFalse(n.relock_pending)
        self.assertEqual(n.command(t).source,MAP_DRIVE)
        self.assertEqual(n.confidence,'MEDIUM')

    def test_current_pin_needs_live_camera_and_echo(self):
        from dataclasses import replace
        self.begin()
        n=self.nav
        n.nav=replace(n.nav,phase=1,front=160)
        pos=n.pose[:2]+190*arrow(n.pose[2])
        j=n.progress+20
        n.marker=dict(x=pos[0],y=pos[1],confirmed=True,side='R',station=j,offset=54)
        n.approach.extend([(.78,j,44.),(1.26,j,32.)])
        self.assertEqual(n.command(1.36).obs_side,2)
        self.assertEqual(n.side_basis,'CURRENT_PIN')
        n.nav=replace(n.nav,front=65535)
        self.assertFalse(n.command(1.36).source)
        n.nav=replace(n.nav,front=160)
        n.approach.append((1.35,j,-36.))
        self.assertFalse(n.command(1.36).source)
        n.camera_lost()
        self.assertFalse(n.command(1.36).source)

    def test_directed_turn_brake_and_go(self):
        self.begin()
        self.nav.pose[2]+=1.9
        d=self.rescue(0)
        self.assertEqual(d.source,MAP_TURN)
        self.assertLess(d.line_offset,0)
        self.nav.pose[2]+=np.deg2rad(2*d.line_offset)
        # No post-turn settle brake during rescue: transitions straight to MAP_DRIVE
        self.assertEqual(self.rescue(1).source,MAP_DRIVE)
        self.nav.relock_pending=True
        self.assertIn(self.rescue(6).source,(MAP_DRIVE,MAP_TURN))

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
        self.assertEqual(self.nav.block_reason,'OBSERVE')
        self.nav.mode='full'
        self.assertTrue(self.rescue(60,dist=180).source)
        self.assertFalse(self.rescue(61,dt=.4).source)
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

    def test_nav_420_and_breaks(self):
        self.assertTrue(Nav.parse(report(40,pwm=420)))
        self.assertIsNone(Nav.parse(report(40,pwm=421)))
        self.begin()
        n=self.nav
        n.receive('NAV2 invalid',1.37)
        n.receive(report(1440,2020,2040,24,pwm=420),1.44)
        self.assertFalse(n.fixed())
        n.receive(report(1480,2050,2070,24),1.48)
        self.assertTrue(n.fixed())
        n.receive(report(2400,2070,2090,24),2.40)
        self.assertTrue(n.relock_pending)
        self.assertIsNone(n._map_offset())
        for i in range(1,26):
            n.receive(report(2400+i*40,2070+i*55,2090+i*56,24),2.4+.04*i)
        # A gap followed by straight gray samples cannot prove orientation.
        self.assertFalse(n.fixed())
        self.assertTrue(n.relock_pending)
        trail=n.snapshot(3.4,True)['trail']
        self.assertIn(1,[p[5] for p in trail])
        frozen=n.snapshot(5.,True)
        self.assertEqual(frozen['quality'],'FROZEN')
        self.assertEqual(frozen['trail'],trail)

    def test_side_without_global_fix(self):
        for sign in (-1,1):
            n=Navigator('live',self.cal)
            pts=[(160-sign*55,y) for y in range(205,95,-10)]
            for i in range(4):
                t=1+i*.1
                n.receive(report(1000+i*100,phase=0,mask=24,dist=180),t)
                self.assertFalse(n.decide(self.line,pts,now=t,map_box=(145,45,30,90)).source)
            self.assertFalse(n.anchored)
            n.receive(report(1400,phase=1,mask=24,dist=180),1.4)
            cmd=n.command(1.4)
            self.assertEqual((cmd.source,cmd.obs_side,cmd.speed_hint),(SIDE,1 if sign<0 else 2,0))
            n.mode='observe'
            self.assertFalse(n.command(1.4).source)
            n.mode='live'
            n.camera_lost()
            self.assertFalse(n.command(1.4).source)
            n.receive(report(1440,phase=3,dist=180),1.44)
            self.assertFalse(n.side_votes)

    def test_approach_echo_dropout_and_recheck(self):
        n=Navigator('live',self.cal)
        ribbon=[(215,y) for y in range(205,95,-10)]
        for i in range(4):
            t=1+i*.1
            n.receive(report(1000+i*100,mask=24,dist=180),t)
            n.decide(self.line,ribbon,now=t,map_box=(145,45,30,90),plan=False)
        for i in range(4,13):
            t=1+i*.1
            n.receive(report(1000+i*100,phase=1 if i==4 else 2,dist=65535),t)
            cmd=n.decide(self.blank,[],now=t)
            self.assertEqual((cmd.source,cmd.obs_side,cmd.speed_hint),(SIDE,1,0))
        n.camera_lost()
        self.assertFalse(n.command(2.2).source)
        n.receive(report(2300,phase=2),2.3)
        self.assertFalse(n.decide(self.blank,[],now=2.3).source)
        n.receive(report(2400,phase=1,dist=180),2.4)
        self.assertFalse(n.command(2.4).source)

    def test_camera_thread_cannot_advance_turn(self):
        self.begin()
        n=self.nav
        n.pose[2]+=1.9
        self.rear_path(1.36)
        n.receive(report(1400,1957,1972,phase=11,allowed=1),1.4)
        n.decide(self.blank,[],now=1.4,plan=False)
        self.assertFalse(n.turning)
        self.assertEqual(n.command(1.4).source,MAP_TURN)
        n.clearance_points=[dict(x=n.pose[0]+10,y=n.pose[1]+30)]
        self.assertIn(n.command(1.4).source,(MAP_DRIVE,MAP_TURN))

    def test_serial_backlog_cannot_rearm(self):
        n=Navigator('live',self.cal)
        sender=Mock(); sender.send.return_value=bytes(8)
        with patch('navigation.time.monotonic') as clock:
            for i in range(35):
                clock.return_value=i*.04
                n.on_report(sender,report(i*40,56*i,57*i,24 if i else 255))
            clock.return_value=1.68
            # During rescue window, serial jitter/backlog does not wipe good_nav
            for i in range(35,39):
                n.on_report(sender,report(i*40,1957,1972,phase=11,allowed=1))
                self.assertIn(sender.send.call_args.args[0].source,(MAP_DRIVE,MAP_TURN))

    def test_replan_near_obstacle_and_angle_cap(self):
        self.begin()
        n=self.nav
        n.pose=np.array([840.9,746.7,np.deg2rad(-110.2)])
        n.progress=633
        n.error=230
        n.clearance_points=[dict(x=1016,y=724)]
        self.assertFalse(n._pivot_clear(1.36))
        self.assertLessEqual(abs(n._map_offset(False)),.48)
        n.goal=None
        n.clearance_points=[]
        n.pose=np.array([4744.8,463.9,np.deg2rad(-59.3)])
        n.progress=143
        n.error=281
        self.rear_path(1.36)
        n.nav=Nav.parse(report(1360,1957,1972,phase=11,allowed=1))
        cmd=n.command(1.36)
        self.assertEqual((cmd.source,cmd.line_offset),(MAP_TURN,-83))
        n.error=321
        self.assertIn(n.command(1.36).source,(MAP_DRIVE,MAP_TURN))

    def test_tx_from_nav_without_camera(self):
        n=Navigator('live')
        sender=Mock();sender.send.return_value=bytes(8)
        with patch('navigation.time.monotonic') as clock:
            for i in range(41):
                clock.return_value=.04*i
                n.on_report(sender,report(i*40,56*i,57*i,24 if i else 255))
            clock.return_value=1.64
            n.on_report(sender,report(1640,2240,2280,0,11,1))
            self.assertEqual(sender.send.call_args.args[0].source,MAP_DRIVE)
            self.assertTrue(n.last_tx[1])
            n.mode='observe'
            sender.reset_mock()
            n.on_report(sender,report(1680,2240,2280,0,11,1))
            sender.send.assert_not_called()

    def test_unverified_calibration_no_side_or_image_correction(self):
        cfg=json.loads(self.cal.read_text());cfg['verified_on_mat']=False
        self.cal.write_text(json.dumps(cfg))
        n=Navigator('live',self.cal)
        for i in range(12):
            n.receive(report(i*80,phase=int(i>8),mask=24 if i else 255,dist=180),i*.08)
            cmd=n.decide(self.line,[(215,y) for y in range(205,95,-10)],now=i*.08,map_box=(145,45,30,90))
            self.assertFalse(cmd.source or n.side_votes or n.observed)

    def test_non_map_observations_cannot_command(self):
        self.begin()
        self.nav.relock_pending=True
        self.rescue(0)
        for i in range(4):
            cmd=self.nav.decide(self.line,self.pts,now=1.4+i*.03)
            self.assertFalse(cmd.line_valid)
            self.assertIn(cmd.source,(MAP_DRIVE,MAP_TURN))
        self.nav.relock_pending=False
        self.assertEqual(self.nav.decide(self.blank,[],ambiguous=True,now=1.5).source,MAP_DRIVE)
        self.assertIn(self.rescue(4,dist=180).source,(MAP_DRIVE,MAP_TURN))
        self.assertIn(self.rescue(5,dist=0).source,(MAP_DRIVE,MAP_TURN))


if __name__=='__main__':
    unittest.main()
