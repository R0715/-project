"""Open-loop replay of sampled archive observations. Never connects to UART.

The legacy archive stores ~10 Hz samples, not the original 25 Hz stream.
Restore the first recorded pose only if a recording missed the start bar.
New decisions do not affect the historical motion or the old STM32 phases.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rdk'))
from navigation import Navigator, PHASES
from uart_proto import VisionDecision, SIDE


def packet(row):
    # Missing old fields are not fed back as simulated steering or handoffs.
    allowed=int(row['allowed'])
    recovery=row.get('recovery',2 if row['phase']=='FOLLOW' and allowed else 0)
    fields=[row['ms'],*row['enc'],int(row['mask'][::-1],2),PHASES.index(row['phase']),
            recovery,allowed,0,*row['pwm'],0,0,0,*row['ranges']]
    check=2
    for v in fields:
        u=v&0xffffffff
        check=(check*31+(u^(u>>16)))&65535
    return 'NAV2 '+' '.join(map(str,fields+[check]))


def replay(file,calibration):
    nav=Navigator('live',calibration)
    counts=Counter()
    restored=False
    encounters={}
    first=None
    for line in file.read_text().splitlines():
        r=json.loads(line)
        if not r['online'] or (nav.nav and r['ms']==nav.nav.ms):
            continue
        t=r['ms']/1000
        initial=nav.nav is None
        if not nav.receive(packet(r),t):
            raise ValueError(f"invalid sample at {r['ms']}")
        if initial and not nav.anchored and r['anchored']:
            nav.anchored=restored=True
            nav.pose=np.r_[r['pose'][:2],np.deg2rad(r['pose'][2])]
            nav.raw=np.r_[r['raw'],nav.pose[2]]
            nav.progress=r['progress']
            nav.station=10.*nav.progress
            nav.error=r['error']
        cmd=nav.decide(VisionDecision(line_offset=r.get('offset',127),line_valid=r.get('valid',0),
             finish_line=r.get('fin',False)),r.get('ribbon',[]),r.get('box'),(),r.get('ambiguous',True),
             r.get('healthy',False),t,map_box=r.get('map_box'))
        if r['phase'] in ('CHECK','SCAN'):
            enc=encounters.setdefault(nav.n_obstacle,dict(ms=r['ms'],check=[],scan=[]))
            phase=r['phase'].lower()
            if cmd.source==SIDE and cmd.obs_side not in enc[phase]:
                enc[phase].append(cmd.obs_side)
        if r['allowed']:
            counts[nav.proposal+'/'+nav.block_reason]+=1
            if first is None and cmd.speed_hint:
                first=dict(ms=r['ms'],proposal=nav.proposal,offset=cmd.line_offset,goal=nav.target)
    return dict(run=file.stem,initial_pose_restored=restored,checks=encounters,
                authorized_samples=counts,first_command=first)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration',type=Path,required=True)
    parser.add_argument('files',type=Path,nargs='+')
    args=parser.parse_args()
    for path in args.files:
        print(json.dumps(replay(path,args.calibration),ensure_ascii=False))
