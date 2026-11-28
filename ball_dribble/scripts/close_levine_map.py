#!/usr/bin/env python3
"""Close the open side corridors / junction of the Levine 2nd-floor map so the loop is a closed rectangle, as it will be
for the real-car tests: every free pixel farther than --max-dist from the ball path becomes wall.  Writes
maps/levine_2nd_closed.png/.yaml (registered as map 'levineclosed' in scenarios.MAPS).

    python3 scripts/close_levine_map.py [--max-dist 1.25]
The straights have ~1.0 m of free space either side of the path and the corners up to ~1.56 m; 1.25 m closes the openings
without leaving pockets a kicked ball can roll into (1.6 m did), trimming the widest corners by up to ~0.3 m. Cut:
openings (2-3 m).  Also usable for the ROS simulator: pass the new YAML as the gym map.
"""
import argparse
import os

import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-dist", type=float, default=1.25)
    a = ap.parse_args()
    src = os.path.join(PKG, 'maps', 'levine_2nd.yaml')
    meta = yaml.safe_load(open(src))
    img = np.array(Image.open(os.path.join(PKG, 'maps', meta['image'])))
    gray = img if img.ndim == 2 else img[..., 0]
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = gray.shape
    path = np.genfromtxt(os.path.join(PKG, 'paths', 'ball_path_levine2nd.csv'), delimiter=',', skip_header=1)[:, :2]
    seg = np.diff(np.vstack([path, path[:1]]), axis=0)
    dense = np.vstack([path[i] + np.outer(np.linspace(0, 1, 10, endpoint=False), seg[i]) for i in range(len(path))])
    rows, cols = np.mgrid[0:h, 0:w]
    x = ox + (cols + 0.5) * res
    y = oy + (h - rows - 0.5) * res                      # image row 0 is the top (max y)
    d, _ = cKDTree(dense).query(np.column_stack([x.ravel(), y.ravel()]))
    d = d.reshape(h, w)
    free = gray > 250 if meta.get('negate', 0) == 0 else gray < 5
    out = gray.copy()
    close = free & (d > a.max_dist)
    out[close] = 0
    print('closed %d free pixels (%.1f m^2)' % (close.sum(), close.sum() * res * res))
    name = 'levine_2nd_closed'
    Image.fromarray(out).save(os.path.join(PKG, 'maps', name + '.png'))
    meta2 = dict(meta, image=name + '.png')
    meta2.pop('centerline', None)
    with open(os.path.join(PKG, 'maps', name + '.yaml'), 'w') as f:
        f.write('# levine_2nd.yaml with the side corridors closed (scripts/close_levine_map.py --max-dist %.2f)\n' % a.max_dist)
        yaml.safe_dump(meta2, f, sort_keys=False)


if __name__ == '__main__':
    main()
