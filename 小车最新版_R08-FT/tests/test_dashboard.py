"""Feed simulated firmware UART output through the same dashboard and log reader as the car."""
import json
import math
import numpy as np
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rdk"))
from mjpeg_server import MjpegStreamServer
from analyze_rescue import analyze
from navigation import Nav, Navigator, arrow
from uart_proto import VisionUartSender, MAP_TURN, MAP_DRIVE


class DashboardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.trace = Path(temp.name) / "trace"
        flags = next(s for s in (ROOT/"tests/run.sh").read_text().splitlines() if s.startswith("flags="))
        avoid = next(s for s in (ROOT/"tests/run.sh").read_text().splitlines() if s.startswith("avoid="))
        opts = [v for line in (flags, avoid) for v in line.split('"')[1].split()]
        subprocess.run(["cc", *opts, "-Itests", "-x", "c", "-", "src/obstacle_avoidance.c",
                        "src/vision_recovery.c", "src/line_follow.c", "-o", str(cls.trace)],
                       cwd=ROOT, check=True, text=True, input=r"""
#define main integrated_tests
#include "test_integrated.c"
#undef main
int main(int argc, char **argv) {
    assert(argc == 2);
    const int reverse = !strcmp(argv[1], "reverse");
    if (reverse || !strcmp(argv[1], "loop")) {
        if (reverse) {
            start_tracking();
            advance(1800);
            simulate_motion=true;
        } else reach_rescue();
        for (unsigned i=0; i<200; ++i) {
            ControlStatus snap=Control_Status();
            print_trace=true;
            report_nav(simulated_ms,&snap);
            fflush(stdout);
            print_trace=false;
            if (snap.guide_handoffs || snap.state!=DRIVING) break;
            unsigned char b[9];
            assert(fread(b,1,sizeof b,stdin)==sizeof b);
            assert(b[0]==0xaa && b[1]==0x55 && (b[2]^b[3]^b[4]^b[5]^b[6])==b[7]);
            camera.latest=(VisionDecision){.speed_hint=b[2],.obs_side=b[3],
                .line_offset=(int8_t)b[4],.flags=b[5],.seq=b[6]};
            camera.last_rx_ms=simulated_ms;
            camera.has_received=true;
            if (reverse) {
                if (!avoidance.realigning || avoidance.rescue_turn<30 || avoidance.rescue_turn>=430)
                    center_line();
                else set_gray(0,0);
                advance(40);
                continue;
            }
            if (b[8]==3) all_black_line();
            if (b[8]==4) set_gray(0xffff,CH4_B);
            if (b[8]==5) set_gray(0,(1u<<10)|(1u<<11));
            if (b[8]==6) set_gray(CH5_A|(1u<<5),(1u<<10)|(1u<<11)|(1u<<8)|CH4_B);
            if (b[8]==1) center_line();
            if (b[8]==2) set_gray(CH5_A,(1u<<10)|CH4_B);
            if (!b[8]) set_gray(0,0);
            advance(40);
        }
        return 0;
    }
    print_trace = true;
    reach_rescue();
    if (!strcmp(argv[1], "timeout")) {
        advance(5100);
    } else {
        if (strcmp(argv[1], "gray")) {
            for (unsigned i = 100; i < 130; ++i) publish((uint8_t)i, -31, VISION_MAP_DRIVE);
        }
        center_line();
        advance(30);
        if (!strcmp(argv[1], "split")) set_gray(CH5_A, (1u << 10) | CH4_B);
        advance(500);
    }
    return 0;
}
""")

    def play(self, scenario):
        rows = subprocess.check_output([str(self.trace), scenario], text=True).splitlines()
        dash = MjpegStreamServer()
        dash.navigator = Navigator()
        count = 0
        snapshots = []
        for row in rows:
            if row.startswith("NAV2"):
                n = Nav.parse(row)
                self.assertIsNotNone(n,row)
                dash.navigator.receive(row,n.ms/1000)
                count += 1
            else:
                dash.navigator.receive(row)
            dash.push_stm32_line(row)
            if row.startswith("DRIVE "):
                snapshots.append(json.loads(dash.get_telemetry_json())["stm32"])
        self.assertGreater(count,40)
        self.assertTrue(dash.navigator.anchored)
        episode, = analyze(rows)
        return snapshots, json.loads(dash.get_telemetry_json())["stm32"], episode

    def test_reverse_round_trip(self):
        from navigation import LINE, tangent, wrap
        from uart_proto import REALIGN, VisionDecision
        nav=Navigator('live')
        sender=VisionUartSender('none')
        actions=set()
        j=320
        with subprocess.Popen([str(self.trace),'reverse'],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as car:
            with patch('navigation.ALLOW_REALIGN', True), patch('navigation.time.monotonic') as clock:
                for data in car.stdout:
                    line=data.decode().strip()
                    v=Nav.parse(line)
                    self.assertIsNotNone(v,line)
                    t=v.ms/1000
                    clock.return_value=t
                    if nav.nav is None:
                        nav.receive(line,t)
                        head=wrap(tangent(j)+math.pi)
                        nav.anchored=nav.reverse_seen=nav.geo.calibrated=True
                        nav.pose=np.r_[LINE[j]-71*arrow(head),head]
                        nav.raw=nav.pose.copy()
                        nav.sign=-1
                        nav.progress,nav.station,nav.seen=j,j*10.,20
                        nav.votes=10
                        nav.curve_votes,nav.curve_sign,nav.streak=8,-1,6
                        nav.curve_at=nav.last_frame=t
                        nav.curve_path=0.
                        rear=nav.pose.copy()
                        rear[:2]-=180*arrow(head)
                        nav.clear.append((t-.5,rear))
                        nav.error=35.
                        car.stdin.write(sender.send(VisionDecision(speed_hint=0))+b"\0")
                        car.stdin.flush()
                        continue
                    nav.on_report(sender,line)
                    if v.hands:
                        break
                    tx=nav.last_tx[0]
                    if tx[5]:
                        actions.add(tx[5])
                    if tx[5]==MAP_TURN:
                        self.assertTrue(v.allowed and v.recovery==3)
                    car.stdin.write(tx+b'\0')
                    car.stdin.flush()
            self.assertEqual(car.wait(timeout=3),0)
        self.assertIn(REALIGN,actions)
        self.assertIn(MAP_TURN,actions)
        self.assertNotIn(MAP_DRIVE,actions)
        self.assertEqual((v.hands,v.phase,nav.sign),(1,0,1),nav.block_reason)

    def test_cross_round_trip(self):
        # Use the existing simulated approach, then a left edge, 6-channel
        # broad contact and a gap. STM32 must retain local control until verify.
        nav=Navigator('live')
        sender=VisionUartSender('none')
        forward=local_turns=0
        stage=0
        with subprocess.Popen([str(self.trace),'loop'],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as car:
            with patch('navigation.time.monotonic') as clock:
                for data in car.stdout:
                    line=data.decode().strip()
                    v=Nav.parse(line)
                    self.assertIsNotNone(v,line)
                    now=v.ms/1000
                    clock.return_value=now
                    nav.on_report(sender,line)
                    if not nav.anchored:
                        nav.anchored=True
                        nav.pose=np.array([3996.1,761.1,math.radians(105.8)])
                        nav.goal=240  # recorded first target, frame 139
                        nav.raw=nav.pose.copy()
                        nav.seen,nav.progress,nav.station,nav.error=25,203,2030.,248.
                        rear=nav.pose.copy()
                        rear[:2]-=180*arrow(rear[2])
                        nav.clear.append((now-.5,rear))
                    if v.hands:
                        break
                    tx=nav.last_tx[0]
                    if v.active and v.pwm_l>0 and v.pwm_r>0:
                        forward+=1
                    if 2 <= stage <= 6:
                        self.assertFalse(v.allowed or v.active)
                        self.assertNotIn(tx[5], (MAP_DRIVE, MAP_TURN))
                        self.assertEqual(v.pwm_l, 0)
                        if v.pwm_r > 0:
                            local_turns += 1
                    if not stage and forward and nav.pose[1]>=885:
                        stage=1
                    gray = [0,5,6,6,6,0,1][min(stage,6)]
                    if stage:
                        stage += 1
                    car.stdin.write(tx+bytes([gray]))
                    car.stdin.flush()
            self.assertEqual(car.wait(timeout=3),0)
        self.assertGreaterEqual(local_turns,4)
        self.assertEqual((v.phase,v.hands),(0,1))

    def test_map_round_trip(self):
        # Replay a large heading error (233430) at the start of a simulated
        # rescue. Feed real PWM-derived encoder changes to the Python planner.
        nav=Navigator('live')
        sender=VisionUartSender('none')
        actions=set()
        stage=0
        forward=0
        with subprocess.Popen([str(self.trace),'loop'],stdin=subprocess.PIPE,stdout=subprocess.PIPE) as car:
            with patch('navigation.time.monotonic') as clock:
                for data in car.stdout:
                    line=data.decode().strip()
                    sample=Nav.parse(line)
                    self.assertIsNotNone(sample,line)
                    now=sample.ms/1000
                    clock.return_value=now
                    nav.on_report(sender,line)
                    if not nav.anchored:
                        nav.anchored=True
                        nav.pose=np.array([4744.8,463.9,math.radians(-59.3)])
                        nav.raw=nav.pose.copy()
                        nav.seen,nav.progress,nav.station,nav.error=14,143,1430.,281.
                        rear=nav.pose.copy()
                        rear[:2]-=180*arrow(rear[2])
                        nav.clear.clear()
                        nav.clear.append((now-.5,rear))
                    if sample.hands:
                        break
                    tx=nav.last_tx[0]
                    if sample.active:
                        self.assertEqual(sample.active,4)
                        if sample.pwm_l*sample.pwm_r<0:
                            actions.add(MAP_TURN)
                        elif sample.pwm_l+sample.pwm_r>0:
                            actions.add(MAP_DRIVE)
                            forward+=1
                    if stage==0 and forward>=3:
                        stage=1
                    elif stage==1 and sample.phase==10:
                        stage=2
                        forward=0
                    elif stage==2:
                        self.assertEqual(sample.phase,11)
                        stage=3
                    elif stage==3 and forward>=3:
                        stage=4
                    gray=1 if stage in (1,4) else 2 if stage==2 else 0
                    car.stdin.write(tx+bytes([gray]))
                    car.stdin.flush()
            self.assertEqual(car.wait(timeout=3),0)
        self.assertEqual(actions,{MAP_DRIVE,MAP_TURN})
        self.assertEqual((stage,sample.phase,sample.hands),(4,0,1),nav.block_reason)

    def test_visual_handoff(self):
        samples, end, e = self.play("live")
        self.assertTrue(any(s["owner"] == "MAP" and s["pwm"] == "15% / 19%" for s in samples))
        self.assertTrue(e.returned and e.pwm_sources == {"MAP"})
        self.assertEqual((end["used"], end["handoffs"], end["result"]), (4, 1, "HANDOFF"))
        self.assertEqual((end["verify"], end["gray"]), ("OK", "00011000"))
        self.assertIn(end["trigger"], ("BLOCK_F", "NEAR_F"))

    def test_passive_gray_no_credit(self):
        samples, end, e = self.play("gray")
        self.assertFalse(any(s["owner"] == "MAP" for s in samples))
        self.assertFalse(e.guided_at)
        self.assertEqual((end["used"], end["handoffs"], end["result"]), (0, 0, "LOCAL"))

    def test_fault_report_only_once(self):
        trace = subprocess.check_output([str(self.trace),"timeout"],text=True)
        self.assertEqual(trace.count("STOP AVOIDANCE"),1)
        tail = trace.split("STOP AVOIDANCE")[1].strip().splitlines()
        self.assertTrue(tail[0].startswith("STOP GRAY"))
        self.assertTrue(tail[1].startswith("AVOID=STOPPED FAULT=LINE_TIMEOUT"))
        self.assertEqual(len(tail),3)
        self.assertTrue(tail[-1].startswith("VIS="))

    def test_timeout(self):
        _, end, e = self.play("timeout")
        self.assertEqual(e.result, "RESCUE_EXIT=TIME")
        self.assertFalse(e.guided_at)
        self.assertEqual((end["result"], end["handoffs"], end["state"]), ("TIME", 0, "STOP AVOIDANCE"))

    def test_failed_after_guide(self):
        _, end, e = self.play("split")
        self.assertTrue(e.guided_at and not e.returned)
        self.assertEqual((end["used"], end["handoffs"], end["verify"]), (4, 0, "SPLIT"))
        self.assertIn(end["result"], ("RETRY", "ACTIVE"))
        self.assertFalse(e.result)

    def test_stale_and_reboot(self):
        dash = MjpegStreamServer()
        row = "DRIVE T=16800 PH=VERIFY G=00000110 CTRL=LOCAL PWM10=220,0 USED=0 HANDOFF=0"
        with patch("mjpeg_server.time.monotonic", return_value=1.0):
            dash.push_stm32_line(row)
            dash.push_stm32_line("BB t=100 S=DRV P=FLW GUIDE_SRC=1 HANDOFF=1 VERIFY_EXIT=OK")
            dash.push_stm32_line("DRIVE T=999 PH=RESCUE G=00000000 CTRL=LIVE")
            state = json.loads(dash.get_telemetry_json())["stm32"]
            self.assertTrue(state["fresh"] and not state["used"] and state["owner"] == "LOCAL")
        with patch("mjpeg_server.time.monotonic", return_value=1.5):
            self.assertFalse(json.loads(dash.get_telemetry_json())["stm32"]["fresh"])
        dash.push_stm32_line("WAIT ALL_BLACK G=00000000 ST=LOST")
        self.assertNotIn("used", json.loads(dash.get_telemetry_json())["stm32"])

    def test_stopwatch_lifecycle_and_estop(self):
        from uart_proto import ESTOP

        def nav2(ms, l=0, r=0, mask=24, pwm_l=280, pwm_r=280):
            vals = [ms, l, r, mask, 0, 0, 0, 0, pwm_l, pwm_r, 0, 0, 0, 65535, 65535, 65535]
            check = 2
            for v in vals:
                u = v & 0xffffffff
                check = (check * 31 + (u ^ (u >> 16))) & 65535
            return "NAV2 " + " ".join(map(str, vals + [check]))

        dash = MjpegStreamServer()
        nav = Navigator("observe")
        sender = VisionUartSender("none")
        dash.navigator = nav
        dash.sender = sender

        snap = nav.snapshot(1.0)
        self.assertEqual((snap["timer_state"], snap["run_ms"]), ("IDLE", 0))

        nav.receive(nav2(5000, 0, 0, 255), 5.0)
        nav.receive(nav2(6250, 100, 100, 24), 6.25)
        snap = nav.snapshot(6.25)
        self.assertEqual((snap["timer_state"], snap["run_ms"]), ("RUNNING", 1250))

        nav.receive("STOP FINISH", 6.30)
        snap_end = nav.snapshot(20.0)
        self.assertEqual((snap_end["timer_state"], snap_end["run_ms"]), ("FINISHED", 1300))

        nav.receive("WAIT ALL_BLACK G=00000000 ST=LOST", 21.0)
        snap_wait = nav.snapshot(21.0)
        self.assertEqual((snap_wait["timer_state"], snap_wait["run_ms"]), ("IDLE", 0))

        nav.receive(nav2(10000, 0, 0, 255), 10.0)
        nav.receive(nav2(11500, 100, 100, 24), 11.5)
        nav.receive("STOP LIFTED", 11.52)
        snap_lift = nav.snapshot(15.0)
        self.assertEqual((snap_lift["timer_state"], snap_lift["run_ms"]), ("STOPPED", 1520))

        # E-stop works even in observe mode while driving.
        nav.receive("WAIT ALL_BLACK G=00000000 ST=LOST", 30.0)
        nav.receive(nav2(100, 0, 0, 255), 30.1)
        sent = nav.trigger_estop(sender, duration=0.5)
        self.assertFalse(sent)  # VisionUartSender('none') has no open serial port
        self.assertTrue(nav.estop_active())
        self.assertEqual(nav.last_tx[0][5], ESTOP)
        telemetry = json.loads(dash.get_telemetry_json())
        self.assertFalse(telemetry["estop"]["available"])
        self.assertTrue(telemetry["estop"]["active"])
        self.assertFalse(telemetry["estop"]["confirmed"])
        nav.receive("STOP ESTOP", 30.2)
        self.assertTrue(json.loads(dash.get_telemetry_json())["estop"]["confirmed"])
        nav.receive("WAIT ALL_BLACK G=00000000 ST=LOST", 32.0)
        self.assertFalse(json.loads(dash.get_telemetry_json())["estop"]["confirmed"])
        nav.receive("STOP LIFTED", 32.5)
        self.assertFalse(json.loads(dash.get_telemetry_json())["estop"]["confirmed"])


if __name__ == "__main__":
    unittest.main()
