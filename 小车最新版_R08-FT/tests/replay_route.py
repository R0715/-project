"""Offline comparison on local run files. Never sends commands. Input directory
contains timeline.json, one .mjpg and lap.nav (one NAV2 line per sample).
Old JPEG annotations bias detection; counts are not accuracy measurements.
"""
import argparse
import json
from pathlib import Path
import sys
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rdk'))
from navigation import Navigator,Nav,LINE
from vision_pipeline import VisionTracker


def replay(folder,calibration=None):
    rows=json.loads((folder/'timeline.json').read_text())
    samples=[]
    for line in (folder/'lap.nav').read_text().splitlines():
        line=line.split('[STM32] ')[-1].split('[')[0].strip()
        n=Nav.parse(line)
        if n:
            if samples and n.ms<=samples[-1][0]:
                raise ValueError('isolate a single lap first')
            samples.append((n.ms,line))
    if not samples:
        raise ValueError('missing navigation packets')
    nav=Navigator('observe',calibration)
    tracker=VisionTracker()
    seen=original=tracked=uncertain=bad=idx=history=0
    frames=[]
    video,=folder.glob('*.mjpg')
    with video.open('rb') as movie:
        for i,r in enumerate(rows):
            if not r['online']:
                continue
            while idx<len(samples) and samples[idx][0]<=r['ms']:
                ms,l=samples[idx]
                nav.receive(l,ms*.001)
                idx+=1
            if not nav.nav or abs(nav.nav.ms-r['ms'])>160:
                raise ValueError('check NAV2 to video alignment')
            t=r['ms']*.001
            if not r['size']:
                continue
            movie.seek(r['pos'])
            frame=cv2.imdecode(np.frombuffer(movie.read(r['size']),np.uint8),1)
            d,_=tracker.process(frame)
            nav.decide(d,tracker.ribbon,tracker.obstacle,tracker.dots,tracker.ambiguous,
                       r.get('healthy',True),now=t,map_box=tracker.map_box)
            new=nav.snapshot(t)
            original+=r.get('valid',0)
            tracked+=int(d.line_valid)
            seen+=1
            uncertain+=int(not new['localized'])
            history+=int(bool(nav.history))
            if new['localized']:
                x,y=new['pose'][:2]
                bad+=int(not (0<=x<=6200 and 0<=y<=2000))
            if d.finish_line and new['progress']>=len(LINE)-45:
                frames.append((i,new['localized'],new['progress'],new['pose'][:2],
                    round(np.linalg.norm(LINE[-1]-new['pose'][:2]))))
    print('Packets, images, valid before / after:',len(samples),seen,original,tracked)
    print('Obstacle estimates (section, side, station, votes):',
          [(o['section'],o['side'],o['station'],o['votes']) for o in nav.obstacles])
    print('Relocks, non-FIX, frames with trail, FIX outside mat:',nav.relocks,uncertain,history,bad)
    print('Bar candidates near end (frame, visible, station, axle, distance to end mm):',frames)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--calibration')
    args=p.parse_args()
    replay(args.folder,args.calibration)

