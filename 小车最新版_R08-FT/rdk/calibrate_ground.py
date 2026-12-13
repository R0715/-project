"""Fit a flat ground plane from measured cross-sections of a centered sheet.
Input JSON: width_mm, image_size, rows [forward_mm, left_x, left_y, right_x, right_y].
Use edge intersections, not the inner edges of rounded paper corners.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def fit(data):
    width = float(data['width_mm'])
    size = np.asarray(data['image_size'],float)
    rows = np.asarray(data['rows'],float)
    if rows.ndim!=2 or rows.shape[1]!=5 or len(rows)<3 or not np.isfinite(rows).all():
        raise ValueError('need at least three measured cross-sections')
    if not (50<width<800 and size.shape==(2,) and min(size)>0 and
            min(rows[:,0])>0 and np.ptp(rows[:,0])>=120 and len(set(rows[:,0]))>=3):
        raise ValueError('invalid scale or insufficient depth coverage')
    pix=rows[:,1:].reshape(-1,2)/size*[320,240]
    floor=np.array([[x,z] for z in rows[:,0] for x in (-width/2,width/2)])
    if np.any(pix<0) or np.any(pix>=[320,240]) or np.any(pix[::2,0]>=pix[1::2,0]):
        raise ValueError('check left/right image points')
    def residual(train,test):
        H,_=cv2.findHomography(pix[train],floor[train])
        if H is None:
            raise ValueError('degenerate ground geometry')
        pred=cv2.perspectiveTransform(pix[test][None,:,:],H)[0]
        return float(np.linalg.norm(pred-floor[test],axis=1).max())
    ids=np.arange(len(pix))
    err=residual(ids,ids)
    # Leave out each complete cross-section, so a swapped distance or a
    # sideways shift cannot be hidden by a fit using those same points.
    held=[residual(ids//2!=k,ids//2==k) for k in range(len(rows))]
    if not err<=25 or not np.isfinite(held).all():
        raise ValueError('inconsistent measurements')
    return dict(pixels_320x240=pix.tolist(),floor_mm=floor.tolist(),verified_on_mat=False,
                max_residual_mm=round(err,1),holdout_mm=[round(v,1) for v in held])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('measurements',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    result=fit(json.loads(args.measurements.read_text()))
    with args.output.open('x') as out:
        json.dump(result,out,indent=2)
    print('Unverified; maximum fit error (mm)',result['max_residual_mm'],
          'cross-section holdouts (mm)',result['holdout_mm'])

