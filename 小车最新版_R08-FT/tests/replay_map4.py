"""Open-loop comparison. Use NAV2 when available and sampled JSONL elsewhere."""
import json
import math
import argparse
from pathlib import Path
from collections import Counter
from replay_map3 import packet
from navigation import Navigator, Nav, COURSE, LINE, ALLOW_REALIGN
from uart_proto import VisionDecision


def stream(file, rows):
    # Identify the same lap by timestamp AND both absolute wheel counts.
    samples = {(r['ms'], *r['enc']):i for i,r in enumerate(rows) if r.get('online')}
    # Keep runs isolated even when the MCU restarts at a similar timestamp.
    segments=[]
    for log in file.parent.glob('*.log'):
        segment={}
        for line in log.read_text(errors='replace').splitlines():
            if not line.startswith('[STM32] NAV2 '):
                continue
            v=Nav.parse(line[8:])
            if not v:
                continue
            if segment and v.ms<=next(reversed(segment))[0]:
                segments.append(segment)
                segment={}
            segment[v.ms,v.l,v.r]=line[8:]
        segments.append(segment)
    best=max(segments,key=lambda seg:len(seg.keys() & samples.keys()),default={})
    hits=sorted(samples.keys() & best.keys())
    if len(hits)>=3:
        times={k[0] for k in samples}
        for key,line in best.items():
            if hits[0]<key<hits[-1] and key[0] not in times:
                yield line,None,None
    for k,i in samples.items():
        yield best.get(k) or packet(rows[i]),rows[i],i


def replay(file,calibration,out):
    rows=list(map(json.loads,file.read_text().splitlines()))
    nav=Navigator('live',calibration)
    summary=Counter()
    points=[]
    previous=last_request=None
    for line,r,i in sorted(stream(file,rows),key=lambda item:int(item[0].split()[1])):
        v=Nav.parse(line)
        if not v:
            raise ValueError(line)
        t=v.ms/1000
        initial=nav.nav is None
        nav.receive(line,t)
        if initial and not nav.anchored and r and r['anchored']:
            nav.anchored=True
            nav.error=35.
            summary['missed_bar']=1
        # UART makes its decision first. The associated image becomes
        # available only for subsequent packets, as on the vehicle.
        nav.command(t)
        if nav.proposal=='REALIGN':
            summary['request_nav']+=1
            summary.setdefault('first_request_ms',v.ms)
            if last_request and v.ms-last_request<=100:
                summary.setdefault('first_pair_ms',v.ms)
            last_request=v.ms
        else:
            last_request=None
        if nav.confidence=='LOST' and nav.proposal=='MAP' and not (v.window and v.allowed):
            raise AssertionError('drive on invalid pose outside rescue')
        if r:
            nav.decide(VisionDecision(line_offset=r.get('offset',127),line_valid=r.get('valid',0),
                finish_line=r.get('fin',False)),r.get('ribbon',[]),r.get('box'),(),
                r.get('ambiguous',True),r.get('healthy',False),t,map_box=r.get('map_box'),plan=False)
        else:
            summary['extra_nav']+=1
        if not r:
            continue
        s=nav.snapshot(t)
        if previous:
            for key,p in [('old',r['pose']),('new',s['pose'])]:
                if math.dist(previous[key][:2],p[:2])>180:
                    summary[key+'_jumps']+=1
        previous=dict(old=r['pose'],new=s['pose'])
        if r['allowed']:
            summary[nav.proposal+'/'+nav.block_reason]+=1
            summary['lost_drive']+=int(nav.confidence=='LOST' and nav.proposal=='MAP')
            summary['pred_hit']+=int(s['pred_line_hit'])
            summary['actual_hit']+=int(s['actual_line_hit'])
            if s['white_falsified']:
                summary['white_falsified']+=1
            if s['reloc_reason']:
                summary['reloc:'+s['reloc_reason']]+=1
            if s['s_interrupt_reason']:
                summary['s_int:'+s['s_interrupt_reason']]+=1
        if nav.proposal=='REALIGN':
            summary['request']+=1
        summary[s['direction']]+=1
        points.append(dict(i=i,t=r['t'],old=r['pose'],old_s=r['progress'],old_action=r['proposal'],
                           **{k:s[k] for k in ('phase','pose','progress','direction','confidence','error',
                             'proposal','block_reason','plan_angle','hypotheses','correction','matches','curve_votes',
                             'pred_line_hit','actual_line_hit','white_miss_mm','white_falsified',
                             'reloc_reason','s_latch','s_interrupt_reason')}))
    (out/(file.stem+'-comparison.jsonl')).write_text(''.join(json.dumps(p)+'\n' for p in points))
    if '213554-' in file.name:
        pair=[p['pose'] for p in points if p['i'] in (262,263)]
        assert math.dist(pair[0][:2],pair[1][:2])<60
        assert abs((pair[1][2]-pair[0][2]+180)%360-180)<20
        assert any(p['direction']=='REVERSE' for p in points if 262<=p['i']<=280)
        assert nav.progress<500
        if ALLOW_REALIGN:
            assert summary['first_pair_ms']
        else:
            assert not summary['request_nav']
    if '213437-' in file.name:
        assert not any(p['proposal'] in ('MAP','MAP_TURN') for p in points if 165<=p['i']<=211)
    if any(k in file.name for k in ('211141-','195010-','194605-')):
        assert not summary['request_nav'] and not summary['REVERSE'] and nav.progress>=730
    if file.name.startswith(('run-20261215-074048-', 'run-20261215-074210-')) and nav.geo.measured_scale:
        assert not summary['request_nav'] and not summary['REVERSE']
        assert abs(nav.peak-COURSE['length']) < 120
        assert points[-1]['progress'] >= len(LINE)-3
        assert all(p['progress'] < len(LINE)-1 for p in points if p['t'] < points[-1]['t']-500)
    print(file.stem,dict(summary),'end',nav.progress,'peak',nav.peak,'relock',nav.relocks)
    return points


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('calibration',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('files',nargs='+',type=Path)
    args=p.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    for file in args.files:
        replay(file,args.calibration,args.out)
