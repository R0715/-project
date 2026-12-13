from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rdk"))
from analyze_rescue import analyze


class RescueLogTest(unittest.TestCase):
    def test_old_probe_and_repeated_guidance(self):
        rows = ["PROBE", "VISION_GUIDE", "AVOID=FOLLOW", "VIS=OK(spd=60,off=81,rx=1)",
                "VISION_GUIDE", "AVOID=FOLLOW", "VISION_GUIDE", "PROBE", "AVOID=FOLLOW",
                "TRACK", "AVOID=FOLLOW FAULT=-", "STOP LINE_LOST"]
        e, = analyze("[STM32] " + line for line in rows)
        self.assertEqual((e.start, e.guided_at, e.end), (2, 2, 11))
        self.assertTrue(e.returned)
        self.assertFalse(e.pwm_sources)

    def test_bb_and_passive_frames_cannot_count(self):
        rows = ["BB t=2010 S=DRV P=RSCU GUIDE_SRC=2 HANDOFF=1 VERIFY_EXIT=OK",
                "VIS=OK(spd=50,off=20,rx=255)", "TRACK", "AVOID=FOLLOW",
                "WAIT_LINE", "AVOID=RESCUE", "VIS=OK(spd=50,off=127,rx=255)",
                "TRACK", "AVOID=VERIFY", "AVOID=FOLLOW", "STOP AVOIDANCE",
                "STOP AVOIDANCE", "STOP GRAY CH1-8=00000000"]
        e, = analyze(rows)
        self.assertEqual((e.start, e.guided_at, e.end), (5, 0, 11))
        self.assertEqual(e.reason, "VIS=OK(off=127)")
        self.assertFalse(e.returned)

    def test_new_guidance_then_failed_wait(self):
        rows = ["WAIT_LINE", "GUIDE=HOLD WHY=CONFIRM SEQ=1 PWM=0,0 USED=0 HANDOFF=0",
                "GUIDE=LIVE WHY=DRIVING SEQ=2 PWM=0,20 USED=1 HANDOFF=0",
                "VISION_GUIDE", "AVOID=RESCUE", "WAIT_LINE",
                "GUIDE=LIVE WHY=DRIVING SEQ=4 PWM=22,17 USED=1 HANDOFF=0",
                "GUIDE=LOCAL WHY=IDLE SEQ=0 PWM=0,0 USED=1 HANDOFF=0",
                "TRACK", "AVOID=VERIFY",
                "GUIDE=HANDOFF WHY=IDLE SEQ=0 PWM=0,0 USED=1 HANDOFF=1",
                "GUIDE=HANDOFF WHY=IDLE SEQ=0 PWM=0,0 USED=1 HANDOFF=1",
                "TRACK", "VERIFY_EXIT=OK EXT=1", "AVOID=FOLLOW",
                "GUIDE=HOLD WHY=STALE SEQ=0 PWM=0,0 USED=1 HANDOFF=1", "WAIT_LINE",
                "GUIDE=STOP WHY=IDLE SEQ=0 PWM=0,0 USED=1 HANDOFF=1", "STOP LINE_LOST"]
        a, b = analyze(rows)
        self.assertEqual(a.pwm_sources, {"LIVE"})
        self.assertEqual((a.start, a.guided_at, a.end), (1, 3, 11))
        self.assertTrue(a.returned)
        self.assertEqual((b.guided_at, b.reason, b.result), (0, "STALE", "GUIDE=STOP"))
        self.assertFalse(b.returned)

    def test_no_linking_across_boot_or_obstacles(self):
        rows = ["WAIT_LINE", "WAIT_LINE", "VISION_GUIDE", "=== LAST RUN BLACKBOX ===",
                "BB t=1330 S=DRV P=FLW", "TRACK", "AVOID=FOLLOW", "VISION_GUIDE",
                "TRACK", "AVOID=CHECK", "TRACK", "VERIFY_EXIT=OK", "AVOID=FOLLOW",
                "AVOID=RESCUE", "VISION_GUIDE", "TRACK", "AVOID=VERIFY",
                "TRACK", "VERIFY_EXIT=OK EXT=0"]
        a, b, c = analyze(rows, since=2)
        self.assertEqual((a.start, a.end), (2, 3))
        self.assertFalse(a.returned or b.returned)
        self.assertEqual(c.result, "VERIFY_EXIT=OK")
        self.assertTrue(c.returned)


if __name__ == "__main__":
    unittest.main()
