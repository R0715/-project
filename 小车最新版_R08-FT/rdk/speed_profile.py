"""SPEED1 persistent, mode-independent PWM targets. All units are per mille."""
import json
import os
from pathlib import Path
import tempfile
import time

# Key order is the wire ABI. Each slot represents steps of 20 per mille.
STEP = 20
FIELDS = [
    ('base', '直道巡航', 260, 400), ('curve', '弯道最低', 180, 320),
    ('corner', '急弯外轮', 280, 420), ('limit', '循迹上限', 340, 480),
    ('probe', '丢线探测上限', 230, 370), ('boost', '末障后巡航', 290, 430),
    ('shift', '向外移位', 240, 380), ('passing', '绕障通过', 265, 405),
    ('rejoin', '回线搜索', 215, 355), ('align', '对正前进', 200, 340),
]
PRESETS = {
    '稳定': [280,200,320,340,250,310,260,285,255,220],
    '进阶': [300,200,340,360,250,330,260,285,255,220],
    '冲刺': [320,220,360,380,250,350,260,285,255,220],
    '极速': [360,240,400,440,270,390,280,325,295,240],
    '狂飙': [400,260,420,480,290,430,300,365,315,260],
}


def encode(values):
    if not isinstance(values, list) or len(values) != len(FIELDS):
        raise ValueError('需要完整的十项速度')
    word = 0
    for i, (v, (_, label, lo, hi)) in enumerate(zip(values, FIELDS)):
        if type(v) is not int or not lo <= v <= hi or (v-lo) % STEP:
            raise ValueError(label+'超出范围或步长不符')
        word |= ((v-lo)//STEP) << (3*i)
    if values[0]+30 > values[3] or values[5]+20 > values[3] or values[1]+20 > values[0]:
        raise ValueError('循迹上限须比巡航高至少 3 个百分点、比末障后巡航高至少 2 个百分点，弯道最低须比巡航低至少 2 个百分点')
    return word or (1 << 30)  # zero is reserved for an unconfigured controller


class SpeedProfile:
    """Caller holds Navigator.lock. The board reports its actual word after WAIT."""
    def __init__(self, path=None):
        self.path = Path(path) if path else None
        self.values = PRESETS['稳定'].copy()
        self.custom = None
        self.actual = None
        self.updated = -100.
        self.error = ''
        if self.path and self.path.exists():
            try:
                data = json.loads(self.path.read_text(encoding='utf8'))
                if not isinstance(data, dict) or data.get('version') != 1:
                    raise ValueError()
                encode(data.get('values'))
                if data.get('custom') is not None:
                    encode(data['custom'])
                self.values, self.custom = data['values'], data.get('custom')
            except (ValueError, OSError):
                self.error = '配置读取失败，回退稳定档'

    def save(self, values):
        encode(values)
        if not self.path:
            raise OSError('no persistent path')
        custom = values if values not in PRESETS.values() else self.custom
        data = dict(version=1, values=values, custom=custom)
        with tempfile.NamedTemporaryFile(dir=self.path.parent, delete=False, mode='w') as f:
            name = f.name
            try:
                json.dump(data, f)
                f.flush()
                os.fsync(f.fileno())
                os.replace(name, self.path)
            finally:
                Path(name).unlink(missing_ok=True)
        self.values, self.custom, self.error = values.copy(), custom, ''

    def report(self, word, sender, can_send):
        self.actual, self.updated = word, time.monotonic()
        if self.error == '速度发送失败，待机时重试':
            self.error = ''
        desired = encode(self.values)
        if can_send and self.path and self.actual != desired:
            try:
                sender.send_speed(desired)
            except OSError:
                self.error = '速度发送失败，待机时重试'

    def status(self, idle):
        word = encode(self.values)
        ready = self.actual == word and (not idle or time.monotonic()-self.updated < 1.6)
        return dict(values=self.values, custom=self.custom, word=word, actual=self.actual,
                    confirmed=ready, error=self.error, writable=bool(self.path))
