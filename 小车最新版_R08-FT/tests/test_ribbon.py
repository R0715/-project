"""Synthetic 640×480 scenes for RDK steering. No serial device or camera required."""
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rdk"))
from uart_proto import OFFSET_INVALID
from vision_pipeline import VisionTracker, has_both_sides_white


def scene(*paths):
    frame = np.full((480, 640, 3), 240, dtype=np.uint8)
    for path in paths:
        cv2.polylines(frame, [np.array(path, dtype=np.int32)], False, (10, 10, 10), 24)
    return frame


class TestRibbon(unittest.TestCase):
    def setUp(self):
        self.tracker = VisionTracker()

    def test_display_uses_full_base_without_changing_steering(self):
        frame=scene()
        cv2.rectangle(frame,(30,0),(350,439),(20,130,200),-1)
        d,_=self.tracker.process(frame)
        self.assertEqual(d.obs_side,0)
        self.assertIsNone(self.tracker.obstacle)
        x,y,w,h=self.tracker.map_box
        self.assertEqual(y+h,220)

    def detect(self, *paths):
        decision, preview = self.tracker.process(scene(*paths))
        self.assertEqual(preview.shape, (480, 640, 3))
        if decision.line_valid:
            self.assertFalse(self.tracker.ambiguous)
            for offset in (self.tracker.near_offset, self.tracker.far_offset, decision.line_offset):
                self.assertLessEqual(abs(offset), 100)
        else:
            self.assertEqual(decision.line_offset, OFFSET_INVALID)
            self.assertEqual(self.tracker.near_offset, OFFSET_INVALID)
            self.assertEqual(self.tracker.far_offset, OFFSET_INVALID)
        return decision

    def test_crossing_the_image_center_does_not_cancel_steering(self):
        for path in ([(70, 479), (570, 80)], [(20, 460), (340, 320), (620, 60)]):
            for sign in (-1, 1):
                with self.subTest(path=path, sign=sign):
                    decision = self.detect([(x if sign < 0 else 639 - x, y) for x, y in path])
                    self.assertTrue(decision.line_valid and decision.curve_ahead)
                    self.assertGreater(sign * decision.line_offset, 30)
                    self.assertGreater(sign * self.tracker.near_offset, sign * self.tracker.far_offset)

    def test_close_curve_and_reflection_gap(self):
        turn = self.detect([(120, 450), (250, 430), (320, 350), (330, 250), (620, 110)])
        self.assertTrue(turn.line_valid)
        self.assertLess(turn.line_offset, -15)
        gap = self.detect([(320, 479), (320, 390)], [(320, 335), (320, 80)])
        self.assertTrue(gap.line_valid)
        self.assertLess(abs(gap.line_offset), 5)
        self.assertTrue(self.detect([(10, 460), (10, 90)]).line_valid)

    def test_wide_core_and_print(self):
        frame=np.full((480,640,3),175,np.uint8)
        cv2.polylines(frame,[np.array([(280,479),(335,320),(375,100)])],False,(53,53,53),60)
        decision,_=self.tracker.process(frame)
        self.assertTrue(decision.line_valid)
        cv2.line(frame,(160,105),(355,300),(53,53,53),48)
        decision,_=self.tracker.process(frame)
        self.assertFalse(decision.line_valid)

    def test_invalid_current_frame_clears_offsets(self):
        self.assertTrue(self.detect([(490, 479), (490, 100)]).line_valid)
        self.assertFalse(self.detect().line_valid)
        self.assertFalse(self.tracker.ambiguous)
        for path in (
            [(0, 300), (639, 300)],             # Hough residual after deleting the bar
            [(0, 450), (639, 240)],             # near-horizontal diagonal
            [(350, 100), (350, 205)],           # remote isolated stroke
            [(100, 479), (300, 365), (540, 440)],  # path doubles back
        ):
            with self.subTest(path=path):
                self.assertFalse(self.detect(path).line_valid)
                self.assertTrue(self.tracker.ambiguous)

    def test_previous_anchor_cannot_choose_a_branch(self):
        for paths in (
            ([(150, 479), (150, 100)], [(490, 479), (490, 100)]),
            ([(150, 479), (490, 100)], [(490, 479), (150, 100)]),
            ([(320, 479), (320, 305), (100, 90)], [(320, 305), (540, 90)]),
            ([(320, 479), (320, 390)], [(90, 360), (90, 80)]),
        ):
            with self.subTest(paths=paths):
                self.assertTrue(self.detect([(150, 479), (150, 100)]).line_valid)
                self.assertFalse(self.detect(*paths).line_valid)
                self.assertTrue(self.tracker.ambiguous)
                self.assertIsNone(self.tracker.prev_anchor_x)

    def test_missing_white_edge_must_really_be_out_of_frame(self):
        mask = np.zeros((100, 100), np.uint8)
        mask[:, 44:70] = 255
        gray = 255 - mask
        points = [(50, y) for y in range(90, 5, -8)]
        self.assertFalse(has_both_sides_white(mask, gray, points)[0])


if __name__ == "__main__":
    unittest.main()
