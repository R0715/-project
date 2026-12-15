"""Replay the 2026-12-14 logs on the host. No devices or motor I/O.
Run from the firmware directory, passing the 1951复盘 folder and calibration.
"""
import argparse
from dataclasses import replace
from pathlib import Path
import subprocess
import tempfile

import cv2
import numpy as np
from replay_map3 import replay
from vision_pipeline import VisionTracker
from navigation import Navigator, Nav
from uart_proto import MAP_TURN

# The 25 Hz snapshots are held for eight 5 ms controller ticks.
# Inject real GPIO masks and sonar, interpolating the recorded encoder counts.
HARNESS = r"""
#define main integrated_tests
#include "test_integrated.c"
#undef main
int main(void) {
    start_tracking();
    advance(10680);
    completed_bypasses=2;
    slow_handoff=true;
    last_avoid_end_ms=simulated_ms;
    const unsigned pins[8]={10,11,8,1,4,5,12,15};
    unsigned t,m,l,f,r,first=0,peak=0;
    int lc,rc;
    while(scanf("%u%u%u%u%u%d%d",&t,&m,&l,&f,&r,&lc,&rc)==7) {
        unsigned a=0,b=0;
        for(unsigned i=0;i<8;i++) if(m&(1u<<i)) {
            if(i<4) b|=1u<<pins[i]; else a|=1u<<pins[i];
        }
        set_gray((uint16_t)a,(uint16_t)b);
        unsigned ranges_mm[]={l,f,r};
        for(int i=0;i<3;i++)
            set_range((Pa6SonarSensor)i,ranges_mm[i]==65535 ? PA6_SONAR_CLEAR : PA6_SONAR_ECHO,
                      (uint16_t)ranges_mm[i]);
        for(int j=1;j<=8;j++) {
            count_left+=(lc-count_left)/(9-j);
            count_right+=(rc-count_right)/(9-j);
            advance(5);
            assert(run_state==DRIVING);
            if(guide.allowed && !first) first=t+5*j;
            if(pwm_left>(int)peak) peak=(unsigned)pwm_left;
            if(pwm_right>(int)peak) peak=(unsigned)pwm_right;
            if(t==15995) assert(pwm_left<=220 && pwm_right<=220);
        }
    }
    all_black_line();advance(30);
    assert(first && first<18400 && peak<=340 && run_state!=FINISHED);
    printf("195146 first_authorized_ms=%u peak_pwm=%u false_finish=0\n",first,peak);
}
"""


def with_camera(folder,logs,calibration,first,map4=False):
    """Apply decoded frames at their stored NAV timestamp, without UART latency."""
    import json
    for key,index in (('194605',2),('195125',4),('195146',5)):
        root=folder.parent/'194605复盘' if index==2 else folder
        file=next(root.glob('*'+key+'*.jsonl'))
        nav=Navigator('live',calibration)
        rows=[json.loads(line) for line in file.read_text().splitlines()]
        frames=iter(r for r in rows if r['online'] and r['size'])
        row=next(frames,None)
        tracker=VisionTracker()
        decisions=[]
        with file.with_suffix('.mjpg').open('rb') as video:
            for line in logs[index].splitlines():
                if not line.startswith('[STM32] NAV2 '):
                    continue
                v=Nav.parse(line[8:])
                t=v.ms*.001
                nav.receive(line[8:],t)
                while row and row['ms']<=v.ms:
                    video.seek(row['pos'])
                    frame=cv2.imdecode(np.frombuffer(video.read(row['size']),np.uint8),1)
                    dec,_=tracker.process(frame)
                    nav.decide(dec,tracker.ribbon,tracker.obstacle,tracker.dots,tracker.ambiguous,
                               row.get('healthy',True),now=t,map_box=tracker.map_box,plan=False)
                    row=next(frames,None)
                if index==5 and v.ms>=first:
                    nav.nav=replace(v,recovery=2,allowed=1)
                cmd=nav.command(t)
                if index==2 and 31150<=v.ms<=31280:
                    assert cmd.obs_side==2
                    decisions.append((v.ms,nav.side_basis,'R'))
                elif nav.nav.allowed and index==5 and map4:
                    assert not cmd.speed_hint and nav.proposal=='HOLD' and nav.block_reason=='CONFLICT'
                    decisions.append((v.ms,nav.confidence,nav.block_reason))
                elif nav.nav.allowed:
                    assert cmd.source==MAP_TURN and cmd.line_offset>0
                    decisions.append((v.ms,nav.confidence,cmd.line_offset*2))
                if index==5 and len(decisions)>=3:
                    break
        assert len(decisions)>1
        print(key,'camera + NAV2, 195146 uses hypothetical authorization',decisions)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs',type=Path)
    parser.add_argument('calibration',type=Path)
    parser.add_argument('--map4',action='store_true',help='require braking on disputed 195146 heading')
    args=parser.parse_args()
    logs=(args.logs/'live.log').read_text().split('[STM32] SONAR AVOIDANCE')
    nav=Navigator('live',args.calibration)
    turns=[]
    for line in logs[4].splitlines():
        if not line.startswith('[STM32] NAV2 '):
            continue
        n=Nav.parse(line[8:])
        t=n.ms/1000
        nav.receive(line[8:],t)
        cmd=nav.command(t)
        if n.allowed:
            assert cmd.source==MAP_TURN and cmd.line_offset>0
            turns.append((n.ms,cmd.line_offset*2))
        else:
            assert not cmd.speed_hint
    assert len(turns)==3
    print('195125 authorized NAV2 (ms, right degrees)',turns,flush=True)
    rows=[Nav.parse(l[8:]) for l in logs[5].splitlines() if l.startswith('[STM32] NAV2 ')]
    assert len(rows)==412 and not any(n.allowed for n in rows)
    inputs=''.join(f'{v.ms} {v.mask} {v.left} {v.front} {v.right} {v.l-21826} {v.r-21685}\n'
                   for v in rows if v.ms>=15835)
    flags=[flag for line in Path('tests/run.sh').read_text().splitlines()
           if line.startswith(('flags="','avoid="')) for flag in line.split('"')[1].split()]
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/'replay'
        subprocess.run(['cc',*flags,'-Itests','-x','c','-','src/obstacle_avoidance.c',
                        'src/vision_recovery.c','src/line_follow.c','-o',str(exe)],
                       input=HARNESS,text=True,check=True)
        result=subprocess.run([str(exe)],input=inputs,text=True,check=True,capture_output=True)
        print(result.stdout.strip())
        first=int(result.stdout.split('first_authorized_ms=')[1].split()[0])
    # Inject only the new authorization at the next recorded NAV2 samples.
    # Do not feed earlier motion back into the historical pose.
    nav=Navigator('live',args.calibration)
    actions=[]
    for line in logs[5].splitlines():
        if not line.startswith('[STM32] NAV2 '):
            continue
        v=Nav.parse(line[8:])
        t=v.ms/1000
        nav.receive(line[8:],t)
        if v.ms>=first:
            assert not v.mask
            nav.nav=replace(v,recovery=2,allowed=1)
        d=nav.command(t)
        if v.ms>=first:
            actions.append((v.ms,nav.confidence,nav.proposal,d.line_offset))
            if len(actions)>=3:
                break
    print('195146 hypothetical authorized responses',actions)
    if args.map4:
        assert len(actions)==3 and all(a[2]=='HOLD' and a[3]==127 for a in actions)
        assert nav.block_reason=='CONFLICT'
    else:
        assert len(actions)==3 and all(a[1]=='HIGH' and a[2]=='MAP_TURN' and a[3]>0 for a in actions)
    old=next((args.logs.parent/'194605复盘').glob('*194605*.jsonl'))
    sides=replay(old,args.calibration)['checks'][4]
    assert sides['check']==sides['scan']==[2]
    print('194605 fourth encounter (2 = right obstacle)',sides)
    with_camera(args.logs,logs,args.calibration,first,args.map4)


if __name__=='__main__':
    main()
