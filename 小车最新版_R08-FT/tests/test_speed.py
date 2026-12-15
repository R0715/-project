"""Persistent WAIT-only speed configuration. No physical serial device."""
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rdk'))
from mjpeg_server import MjpegStreamServer
from navigation import Navigator
from speed_profile import FIELDS, PRESETS, SpeedProfile, encode
from uart_proto import VisionUartSender

WAIT = 'WAIT ALL_BLACK G=00000000 ST=LOST'
BLACK = 'WAIT ALL_BLACK G=11111111 ST=AMBIG'


class SpeedTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'speed-profile.json'

    def test_words_and_bounds(self):
        self.assertEqual(list(PRESETS.keys()), ['稳定', '进阶', '冲刺', '极速', '狂飙'])
        self.assertEqual(
            [encode(v) for v in PRESETS.values()],
            [170168457, 170201802, 170235155, 342535069, 498057191],
        )
        self.assertEqual(encode([f[2] for f in FIELDS]), 1 << 30)
        for i, (_, _, low, high) in enumerate(FIELDS):
            for v in (low - 20, high + 20, low + 10, low + 1, True, float(low)):
                values = PRESETS['稳定'].copy()
                values[i] = v
                with self.assertRaises(ValueError):
                    encode(values)
        with self.assertRaises(ValueError):
            encode([320] + PRESETS['稳定'][1:])

    def test_restart(self):
        s = SpeedProfile(self.path)
        custom = PRESETS['进阶'].copy()
        custom[9] += 20
        s.save(custom)
        self.assertEqual(SpeedProfile(self.path).values,custom)
        s.save(PRESETS['稳定'])
        self.assertEqual(SpeedProfile(self.path).custom,custom)
        self.path.write_text('broken')
        restored = SpeedProfile(self.path)
        self.assertEqual(restored.values,PRESETS['稳定'])
        self.assertTrue(restored.error)

    def test_uart(self):
        n = Navigator('live',speed_path=self.path)
        n.web_modes = True
        n.speed.save(PRESETS['进阶'])
        sender = VisionUartSender('none')
        sender.ser = io.BytesIO()
        for line in (BLACK, WAIT, WAIT, WAIT):
            n.on_report(sender,line)
            n.on_report(sender,'SPEED1 170168457')
        raw = sender.ser.getvalue()
        self.assertEqual(len(raw),24)
        self.assertEqual(raw[:8], raw[8:16])
        self.assertEqual(raw[:7],bytes.fromhex('aa550a2512f0ca'))
        self.assertEqual(raw[7],0x0a^0x25^0x12^0xf0^0xca)
        self.assertFalse(n.speed.status(True)['confirmed'])
        n.on_report(sender,'SPEED1 170201802')
        self.assertTrue(n.speed.status(True)['confirmed'])
        n.receive('DRIVE T=400 PH=FOLLOW')
        n.on_report(sender,'SPEED1 170168457')
        n.receive(WAIT)
        n.estop_until = float('inf')
        n.on_report(sender,'SPEED1 170168457')
        self.assertEqual(sender.ser.getvalue(),raw)

    def test_http(self):
        n = Navigator('rage',speed_path=self.path)
        n.web_modes = True
        s = MjpegStreamServer('127.0.0.1',0)
        s.navigator = n
        s.start()
        self.addCleanup(s.stop)
        base = 'http://127.0.0.1:%s'%s._server.server_port
        def change(values, token, origin=base):
            req = Request(base+'/speed',json.dumps(dict(values=values)).encode(),
                          {'Content-Type':'application/json','Origin':origin,'X-Mode-Token':token})
            try:
                with urlopen(req,timeout=2) as r:
                    return r.status
            except HTTPError as e:
                e.close()
                return e.code
        n.receive(WAIT)
        token = n.switch_status()['token']
        values = PRESETS['狂飙']
        with urlopen(base+'/speed',timeout=2) as r:
            body = json.load(r)
            self.assertEqual(body['step'], 20)
            self.assertEqual(body['presets']['极速'], PRESETS['极速'])
            self.assertEqual(body['presets']['狂飙'], values)
        self.assertEqual(change(values,token,'http://other.invalid'),403)
        self.assertEqual(change([1],token),400)
        self.assertEqual(change(values,token),200)
        self.assertEqual(change(PRESETS['稳定'],token),409)
        self.assertEqual(n.mode,'rage')
        token = n.switch_status()['token']
        n.receive(BLACK)
        self.assertEqual(change(PRESETS['稳定'],token),409)
        self.assertEqual(SpeedProfile(self.path).values,values)
