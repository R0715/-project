"""Offline conversion of the supplied 2548x834 print layout to millimetres."""
import heapq
import json
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).parent
START, FINISH = (2343, 640), (193, 358)


def trace(im):
    # Weighted centre path. Endpoints are the junctions, not ends of the crossbars.
    dist = cv2.distanceTransform((cv2.cvtColor(im, cv2.COLOR_BGR2GRAY) < 110).astype('uint8'),
                                 cv2.DIST_L2, 5)
    work, cost, prev = [(0, START)], {START: 0}, {}
    while work:
        d, xy = heapq.heappop(work)
        if xy == FINISH:
            break
        if cost[xy] != d:
            continue
        x, y = xy
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                n = (x+i, y+j)
                r = float(dist[y+j, x+i])
                if r:
                    nd = d + (1.414 if i*j else 1) / (r*r)
                    if nd < cost.get(n, float('inf')):
                        prev[n], cost[n] = xy, nd
                        heapq.heappush(work, (nd, n))
    path = [FINISH]
    while path[-1] != START:
        path.append(prev[path[-1]])
    return np.array(path[::-1], np.float64)


def generate():
    im = cv2.imread(str(ROOT / "course.png"))
    assert im.shape[:2] == (834, 2548)
    scale = np.array([6200/2541, 2000/820])

    def world(p):
        return (np.asarray(p) - (6, 10)) * scale

    raw = world(trace(im))
    path = cv2.GaussianBlur(raw, (1, 21), 4)
    path[0], path[-1] = raw[0], raw[-1]
    arc = np.r_[0., np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()]
    s = np.linspace(0, arc[-1], round(arc[-1]/10)+1)
    line = np.stack([np.interp(s, arc, v) for v in path.T], axis=1)
    # Printed red dots provide occasional anchors without adding markers.
    b, g, r = cv2.split(im)
    _, _, stats, pts = cv2.connectedComponentsWithStats(
        ((r > 120) & (b < 75) & (g < 75)).astype('uint8'))
    dots = [world(pt).round(1).tolist() for pt, st in zip(pts[1:], stats[1:])
            if 20 < st[4] < 115 and 5 <= st[2] <= 13 and 5 <= st[3] <= 13]
    gates = [int(np.argmin(np.linalg.norm(line-world(p), axis=1)))
             for p in [(1941, 248), (1570, 411), (922, 682)]]
    out = dict(line=line.round(1).tolist(), dots=dots, gates=gates,
               bars=[world(pair).round(1).tolist() for pair in
                     [[(2304,736),(2385,547)],[(137,443),(254,271)]]],
               size=[6200, 2000], crop=[6,10,2541,820], length=round(arc[-1]))
    assert gates == sorted(gates) and 7000 < arc[-1] < 12000
    (ROOT / 'course.json').write_text(json.dumps(out, separators=(',', ':'))+'\n')
    print('Length mm', out['length'], 'gates', gates, 'landmarks', len(dots))


if __name__ == '__main__':
    generate()
