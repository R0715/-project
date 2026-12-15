"""Fixed course mode. Replay NAV2 frames without a camera or serial device."""
from dataclasses import replace
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rdk'))
from navigation import CHECK, FOLLOW, SCAN, TURN_OUT, RESCUE, LINE, Navigator, arrow, tangent
from uart_proto import (ESTOP, MAP_DRIVE, MAP_TURN, OBS_LEFT, OBS_RIGHT, PRESET,
                        VisionUartSender, unpack_vision_frame)


def report(ms, phase, ranges=(900, 185, 900), mask=24):
    values = [ms, 0, 0, mask, phase, 0, 0, 0, 0, 0, 0, 0, 0, *ranges]
    check = 2
    for value in values:
        check = (check * 31 + value) & 65535
    return 'NAV2 ' + ' '.join(map(str, [*values, check]))


def approach(j=39, mode='rage'):
    nav = Navigator(mode)
    nav.receive(report(0, FOLLOW, mask=255), 0.)
    nav.receive(report(40, FOLLOW), .04)
    # Seed a localized car with the gray bar 200 mm upstream of the pin.
    nav.anchored = True
    nav.progress, nav.station, nav.seen = j, j * 10., 20
    head = tangent(j)
    nav.pose = np.r_[LINE[j] - nav.geo.lead * arrow(head), head]
    nav.raw = nav.pose.copy()
    nav.error = 45.
    return nav


class Rage(unittest.TestCase):
    def test_all_four_pins_send_obstacle_not_bypass_side(self):
        for number, (station, side) in enumerate([(59, OBS_RIGHT), (188, OBS_LEFT),
                                                    (341, OBS_RIGHT), (567, OBS_RIGHT)], 1):
            with self.subTest(number=number):
                nav = approach(station - 20)
                sender = VisionUartSender('none')
                for ms in (80, 120):
                    with patch('navigation.time.monotonic', return_value=ms / 1000):
                        nav.on_report(sender, report(ms, CHECK))
                    cmd, seq = unpack_vision_frame(nav.last_tx[0])
                    self.assertEqual((cmd.source, cmd.obs_side, cmd.speed_hint, cmd.line_offset),
                                     (PRESET, side, 0, number))
                    self.assertEqual(seq, ms // 40 - 2)
                    state = json.loads(json.dumps(nav.snapshot(ms / 1000)))
                    self.assertEqual(state['rage_pins'][number - 1]['station'], station)
                    self.assertEqual((state['rage_pin'], state['side_basis']), (number, 'PRESET'))
                    self.assertFalse(state['obstacles'])  # no fabricated camera detections

    def test_echo_and_pose_guards(self):
        for ranges in [(249, 65535, 65535), (249, 180, 900), (0, 180, 900),
                       (900, 180, 0)]:
            nav = approach()
            nav.receive(report(80, CHECK, ranges), .08)
            self.assertFalse(nav.command(.08).source, ranges)
        for attrs in [dict(gap=True), dict(sign=-1), dict(relock_pending=True),
                      dict(anchored=False), dict(seen=0), dict(error=500),
                      dict(disabled={'map'}), dict(heading_conflict=True)]:
            nav = approach()
            nav.receive(report(80, CHECK), .08)
            for key, value in attrs.items():
                setattr(nav, key, value)
            self.assertFalse(nav.command(.08).source, attrs)
        for j in (1, 65, 120, 610):
            nav = approach(j)
            nav.receive(report(80, CHECK), .08)
            self.assertFalse(nav.command(.08).source)
        nav = approach()
        nav.receive(report(80, CHECK), .08)
        self.assertFalse(nav.command(.3).source)
        nav.nav = replace(nav.nav, recovery=1)
        self.assertFalse(nav.command(.08).source)

    def test_false_alarm_retry_departure_and_reset(self):
        nav = approach()
        for ms, phase, expected in [(80, FOLLOW, 0), (120, CHECK, PRESET), (160, FOLLOW, 0),
                                    (200, CHECK, PRESET), (240, TURN_OUT, 0), (280, FOLLOW, 0),
                                    (320, CHECK, 0), (360, SCAN, 0)]:
            nav.receive(report(ms, phase), ms / 1000)
            self.assertEqual(nav.command(ms / 1000).source, expected, ms)
        self.assertEqual(nav.rage_passed, 1)
        nav.receive('STOP FINISH')
        nav.receive('WAIT ALL_BLACK G=00000000 ST=LOST')
        self.assertEqual((nav.mode, nav.rage_passed, nav.rage_pin), ('rage', 0, None))

    def test_preset_overrides_live_side_only_in_rage(self):
        nav = approach()
        nav.receive(report(80, CHECK), .08)
        with patch.object(nav, '_local_side', return_value=OBS_LEFT):
            self.assertEqual(nav.command(.08).obs_side, OBS_RIGHT)
            self.assertEqual((nav.side_basis, nav.rage_pin), ('PRESET', 1))
            nav.mode = 'live'
            self.assertEqual(nav.command(.08).obs_side, OBS_LEFT)

    def test_third_pin_183536(self):
        for left, front, x, y, angle, error in [(2165,2182,3393.2,847.1,131.4,28),
                                                 (2121,2142,3384.8,857.,129.,29)]:
            nav = approach(305)
            nav.receive(report(80, CHECK, (left, front, 92)), .08)
            nav.pose = np.array([x,y,np.deg2rad(angle)])
            nav.error, nav.rage_passed = error, 2
            cmd = nav.command(.08)
            self.assertEqual((cmd.source,cmd.line_offset,cmd.obs_side),(PRESET,3,OBS_RIGHT))
            nav.rage_passed = 1
            self.assertIsNone(nav._preset_pin(.08))
            nav.rage_passed, nav.error = 2, 58
            self.assertIsNone(nav._preset_pin(.08))

    def test_last_pin_182258_clear(self):
        nav = approach(543)
        nav.receive(report(80, CHECK, (65535,)*3), .08)
        nav.pose = np.array([1647.5, 1063.4, np.deg2rad(-123.2)])
        nav.error = 27
        cmd = nav.command(.08)
        self.assertEqual((cmd.source,cmd.obs_side,nav.rage_pin),(PRESET,OBS_RIGHT,4))
        nav.nav = replace(nav.nav, phase=SCAN)
        self.assertNotEqual(nav.command(.08).source,PRESET)
        for j in (515,530):
            nav = approach(j)
            nav.receive(report(80, CHECK, (65535,)*3), .08)
            self.assertNotEqual(nav.command(.08).source,PRESET)

    def test_isolation_rescue_and_estop(self):
        for mode in ('observe', 'live', 'full'):
            nav = approach(mode=mode)
            nav.receive(report(80, CHECK), .08)
            self.assertFalse(nav.command(.08).source)
            self.assertFalse(nav.snapshot(.08)['rage_pins'])
        nav = approach()
        nav.receive(report(80, CHECK), .08)
        sender = VisionUartSender('none')
        with patch('navigation.time.monotonic', return_value=.08):
            cmd = nav.command(.08)
            nav.trigger_estop(sender)
            self.assertEqual(nav.transmit(sender, cmd, nav.epoch)[0][5], ESTOP)
        nav.receive('STOP ESTOP', .09)
        self.assertFalse(nav.command(.09).source)
        nav = approach()
        nav.receive(report(80, CHECK), .08)
        nav.nav = replace(nav.nav, phase=RESCUE, allowed=1, mask=0)
        nav.window = .08
        self.assertIn(nav.command(.08).source, (MAP_DRIVE, MAP_TURN))


if __name__ == '__main__':
    unittest.main()
