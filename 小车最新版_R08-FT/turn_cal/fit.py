"""Fit a candidate from measured angles and the final CAL2 line of each run."""
import argparse
import csv
import json
import re
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'rdk'))
from calibrate_odometry import fit

# Two 1000 mm straight rolls measured on 2026-12-15 (plus mean as 3rd entry for median fit).
ROLLS = [['straight',1000,6889,6839],['straight',1000,6973,6848],['straight',1000,6931,6843.5]]

def candidate(rows):
    samples=ROLLS.copy()
    for i,row in enumerate(rows,2):
        if not any(row.values()): continue
        m=re.search(r'CAL2 (PIVOT|ARC)_([LR]) LOCKED WHY=TARGET MASK=0 CLEAR=1 ENC=(-?\d+),(-?\d+)\s*$',row['log'])
        if not m:
            raise ValueError(f'row {i}: require clear, successful final CAL2 line')
        kind,side,l,r=m.groups()
        l,r=int(l),int(r)
        angle=float(row['degrees'])
        sign=1 if side=='R' else -1
        pivot=kind=='PIVOT'
        if not 45<=angle<=360 or not 0<sign*(l-r) or max(abs(l),abs(r))>9000:
            raise ValueError(f'row {i}: invalid angle, direction or counts')
        if pivot and abs(l+r)>350:
            raise ValueError(f'row {i}: asymmetric pivot after settling')
        samples.append([kind.lower(),sign*angle,l,r])
    out=fit(samples)
    if not {'track_drive_mm','track_pivot_mm'}<=out.keys():
        raise ValueError('both arc and pivot required')
    return out

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('csv',type=Path)
    a=parser.parse_args()
    try:
        with a.csv.open(encoding='utf-8-sig',newline='') as f:
            result=candidate(csv.DictReader(f))
    except (ValueError,KeyError,TypeError) as e:
        parser.error(str(e))
    print(json.dumps(result,indent=2))
