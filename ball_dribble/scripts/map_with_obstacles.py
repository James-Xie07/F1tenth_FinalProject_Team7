#!/usr/bin/env python3
"""Write a copy of an occupancy map (yaml + png) with a scenario's static obstacles drawn in as occupied cells.

Used by launch/sim_obstacles.launch.py for the f1tenth gym: the gym ray-casts its LiDAR against this map, so the
simulated /scan sees the obstacles, while map_server keeps publishing the CLEAN /map (lidar_obstacle_node and
ball_push_node must not see obstacles as walls).  Moving obstacles are not drawn (the gym map is static).

    python3 scripts/map_with_obstacles.py maps/levine_2nd.yaml scenario.json out_dir/   -> out_dir/<map>_obstacles.{yaml,png}
"""
import json
import os
import sys

import numpy as np
import yaml
from PIL import Image


def write_map_with_obstacles(map_yaml, obstacles, out_dir, inflate=0.0):
    """obstacles: list of obstacle dicts (scenario JSON format) or obstacles.Obstacle.  Returns the new yaml path."""
    here = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    if here not in sys.path:
        sys.path.insert(0, here)
    from ball_dribble.obstacles import Obstacle
    meta = yaml.safe_load(open(map_yaml))
    img_path = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(map_yaml), meta['image'])
    img = np.array(Image.open(img_path).convert('L'))
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    occ = 255 if int(meta.get('negate', 0)) else 0
    h, w = img.shape
    for o in obstacles:
        o = o if isinstance(o, Obstacle) else Obstacle.from_dict(o)
        if o.dynamic:
            continue
        c, r = o.center(0.0), o.bound_radius + inflate + res
        c0, c1 = int((c[0] - r - ox) / res), int((c[0] + r - ox) / res) + 1
        r0, r1 = int((c[1] - r - oy) / res), int((c[1] + r - oy) / res) + 1
        cols, rows_ = np.arange(max(c0, 0), min(c1, w)), np.arange(max(r0, 0), min(r1, h))
        if not len(cols) or not len(rows_):
            continue
        X, Y = np.meshgrid(ox + (cols + 0.5) * res, oy + (rows_ + 0.5) * res)
        inside = o.sdf(X, Y, 0.0) <= inflate + 0.5 * res
        img[h - 1 - rows_[:, None].repeat(len(cols), 1)[inside], cols[None, :].repeat(len(rows_), 0)[inside]] = occ
    os.makedirs(out_dir, exist_ok=True)
    stem = os.path.splitext(os.path.basename(map_yaml))[0] + '_obstacles'
    Image.fromarray(img).save(os.path.join(out_dir, stem + '.png'))
    meta['image'] = stem + '.png'
    for key in ('centerline', 'raceline'):                    # the bridge's own keys: keep them resolvable
        if key in meta and not os.path.isabs(meta[key]):
            meta[key] = os.path.join(os.path.dirname(os.path.realpath(map_yaml)), meta[key])
    out = os.path.join(out_dir, stem + '.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    return out


if __name__ == '__main__':
    scn = json.load(open(sys.argv[2]))
    print(write_map_with_obstacles(sys.argv[1], scn.get('obstacles', []), sys.argv[3]))
