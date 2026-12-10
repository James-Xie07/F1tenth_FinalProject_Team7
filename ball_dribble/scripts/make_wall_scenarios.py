"""Ball-against-the-wall pickup scenarios on the closed Levine loop (EXPERIMENT_LOG E41): the ball touching the wall to the
left or right of the path at several path positions (straights and corners), the car 2 m behind on the path, the target
5 m ahead of the ball.  Writes <out>/wall_sXX_{L,R}.json and <out>/list.txt; run them with
    TMAX=90 python3 scripts/sim_car_config.py base car_obstacles.yaml $(cat <out>/list.txt)
Usage: python3 scripts/make_wall_scenarios.py <out folder>"""
import copy
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ball_dribble.benchmark import scenario_from_name
from ball_dribble.scenarios import base_path, load_walls


def main(out):
    os.makedirs(out, exist_ok=True)
    base = scenario_from_name('levineclosed_lap0x0_s0')
    bp, W = base_path('levineclosed'), load_walls('levineclosed')
    L = bp.length
    names = []
    for s_b in (5.0, 9.0, 20.0, 32.0, 40.0, 50.0):
        for side in (+1, -1):
            p, p2 = np.asarray(bp.to_world(s_b, 0.0)), np.asarray(bp.to_world(s_b + 0.05, 0.0))
            yaw = math.atan2(p2[1] - p[1], p2[0] - p[0])
            n = np.array([-math.sin(yaw), math.cos(yaw)]) * side
            d = 0.0
            while W.dist(*(p + n * d)) > 0.0345 and d < 2.0:      # ball radius 0.0335 + 1 mm
                d += 0.002
            ball = p + n * d
            sc = copy.deepcopy(base)
            sc.name, sc.family = 'wall_s%02d_%s' % (s_b, 'L' if side > 0 else 'R'), 'wall'
            sc.ball_xy = [float(ball[0]), float(ball[1])]
            q, q2 = bp.to_world(s_b - 2.0, 0.0), bp.to_world(s_b - 1.95, 0.0)
            sc.car_pose = [float(q[0]), float(q[1]), math.atan2(q2[1] - q[1], q2[0] - q[0])]
            sc.start_s, sc.target_s = (s_b - 2.0) % L, (s_b + 5.0) % L
            sc.target_xy = list(map(float, bp.to_world(sc.target_s, 0.0)))
            sc.t_max = 90.0
            fn = os.path.join(out, sc.name + '.json')
            sc.save(fn)
            names.append(fn)
    with open(os.path.join(out, 'list.txt'), 'w') as f:
        f.write(' '.join(names))


if __name__ == '__main__':
    main(sys.argv[1])
