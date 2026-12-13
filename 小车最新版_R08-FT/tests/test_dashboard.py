"""Feed simulated firmware UART output through the same dashboard and log reader as the car."""
import json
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
from navigation import Nav, Navigator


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
    print_trace = true;
    reach_rescue();
    if (!strcmp(argv[1], "timeout")) {
        advance(4100);
    } else {
        if (strcmp(argv[1], "gray")) {
            for (unsigned i = 100; i < 130; ++i) publish((uint8_t)i, -31, VISION_FLAG_LINE_VALID);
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

    def test_visual_handoff(self):
        samples, end, e = self.play("live")
        self.assertTrue(any(s["owner"] == "LIVE" and s["pwm"] == "18% / 22%" for s in samples))
        self.assertTrue(e.returned and e.pwm_sources == {"LIVE"})
        self.assertEqual((end["used"], end["handoffs"], end["result"]), (1, 1, "HANDOFF"))
        self.assertEqual((end["verify"], end["gray"]), ("OK", "00011000"))
        self.assertIn(end["trigger"], ("BLOCK_F", "NEAR_F"))

    def test_passive_gray_no_credit(self):
        samples, end, e = self.play("gray")
        self.assertFalse(any(s["owner"] == "LIVE" for s in samples))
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
        self.assertEqual((end["used"], end["handoffs"], end["verify"]), (1, 0, "SPLIT"))
        self.assertEqual(end["result"], "VERIFY")
        self.assertEqual(e.result, "RESCUE_EXIT=VERIFY")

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


if __name__ == "__main__":
    unittest.main()
