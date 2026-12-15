"""Offline odometry fit. Never opens UART, writes firmware or commands motion."""
import argparse
import json
import math
from pathlib import Path
from statistics import median


def fit(rows):
    straight = []
    turns = {'pivot': [], 'arc': []}
    for row in rows:
        kind, value, left, right = row
        if not all(math.isfinite(x) for x in (value, left, right)):
            raise ValueError('non-finite sample')
        if kind == 'straight':
            if value < 500 or min(left, right) <= 0:
                raise ValueError('straight requires forward travel >=500 mm')
            straight.append((value/left, value/right))
        elif kind in turns and abs(value) >= 45:
            turns[kind].append((math.radians(value), left, right))
        else:
            raise ValueError('expected straight (mm), pivot or arc (degrees, right positive)')
    if len(straight) < 3:
        raise ValueError('need at least three straight rolls')
    scale = [median(axis) for axis in zip(*straight)]
    if not all(.08 <= x <= .35 for x in scale):
        raise ValueError('implausible rolling scale')
    if any(abs(x/s-1) > .04 for pair in straight for x,s in zip(pair,scale)):
        raise ValueError('straight samples disagree by more than 4%')
    result = dict(mm_per_count=scale)
    for kind, data in turns.items():
        if not data:
            continue
        if min(sum(a*sign>0 for a,_,_ in data) for sign in (-1,1)) < 2:
            raise ValueError('need at least two turns each way')
        values=[]
        for angle, left, right in data:
            l,r = left*scale[0], right*scale[1]
            if kind == 'pivot' and (l*r>=0 or abs(l+r)>.15*abs(l-r)):
                raise ValueError('not a centered pivot')
            if kind == 'arc' and min(l,r)<0:
                raise ValueError('arc requires two non-reversing wheels')
            values.append((l-r)/angle)
        track=median(values)
        lo,hi=(90,240) if kind=='pivot' else (100,200)
        if not lo<=track<=hi or any(abs(x/track-1)>.1 for x in values):
            raise ValueError('inconsistent turn geometry')
        result['track_pivot_mm' if kind=='pivot' else 'track_drive_mm']=round(track,3)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples',type=Path,help='JSON rows [kind, mm or signed degrees, deltaL, deltaR]')
    args=parser.parse_args()
    print(json.dumps(fit(json.loads(args.samples.read_text())),indent=2))
