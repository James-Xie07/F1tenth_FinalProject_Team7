#!/usr/bin/env python3
"""Ball path for the REAL car from its map, with enough room for the car body; and a clearance check of any path.

Why (2026-12-02): the real car clipped walls in the Levine corners.  paths/levine_ball_path.csv (the original team's
path) is a minimum-curvature line that keeps only 0.30 m between the BALL centre and the walls (0.28-0.31 m in the
corners, 0.31-0.36 m on the straights: it hugs one wall).  The car follows 0.55 m behind the ball, so in a corner its
body runs inside the ball's line (rear-axle off-tracking ~d^2/(2R)) and its 0.15 m half-width uses most of the rest:
with a few cm of tracking / localisation error the body touches the inner wall.  The simulator's path
(ball_path_levine2nd.csv, scripts/setup_levine2nd.py) is the most centred line instead: >= 0.43 m, median 0.72 m.

    # check a path against a map: wall clearance of the ball and of the car outline (car behind the ball, steady state)
    python3 scripts/make_car_path.py check --map /path/to/levine2.yaml --path paths/levine_ball_path.csv

    # build a centred path (as for the simulator) with `clearance` between the ball and the walls
    python3 scripts/make_car_path.py build --map /path/to/levine2.yaml --out paths/levine_ball_path_centred.csv \
        [--clearance 0.45] [--kcap 0.5] [--reverse]

    then: waypoint_file: "levine_ball_path_centred.csv" in config/ball.yaml (after `colcon build`, or give an absolute
    path).  The direction of travel is the order of the points: counter-clockwise by default, --reverse for clockwise
    (use the direction you drive).  Needs cvxpy (the workspace venv).

The map must contain ONE loop around a central block (side openings closed or blocked in the image).
"""
import argparse
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))


def car_clearance(track, path, scoop_apex=0.52, ball_radius=0.0335):
    """Per path point: wall distance of the ball centre and the smallest wall distance of the car outline when the ball
    is at that point and the car follows the path behind it (rear axle on the path x_b behind, heading towards the
    ball: steady-state off-tracking)."""
    from ball_dribble.physics import footprint_points, make_scoop, rider_x, wall_clearance
    scoop = make_scoop('channel', apex_x=scoop_apex)
    xb = rider_x(scoop, ball_radius)
    foot = footprint_points(scoop)
    xy = path[:, :2]
    seg = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])[:-1]
    L = s[-1] + seg[-1]
    ball_d = track.dist(xy[:, 0], xy[:, 1])
    car_d = np.empty(len(xy))
    for i in range(len(xy)):
        # rear axle: the path point whose distance to the ball is x_b (search backwards)
        j = i
        for _ in range(len(xy)):
            j = (j - 1) % len(xy)
            if np.hypot(*(xy[i] - xy[j])) >= xb:
                break
        yaw = math.atan2(xy[i, 1] - xy[j, 1], xy[i, 0] - xy[j, 0])
        car_d[i] = wall_clearance(track, (xy[j, 0], xy[j, 1], yaw), foot)
    return s, L, ball_d, car_d


def report(track, path, label):
    s, L, ball_d, car_d = car_clearance(track, path)
    k = np.abs(path[:, 3]) if path.shape[1] > 3 else np.zeros(len(path))
    print('%s: %d points, %.1f m' % (label, len(path), L))
    print('  ball centre to wall: min %.3f  p5 %.3f  median %.3f m' % (ball_d.min(), np.percentile(ball_d, 5), np.median(ball_d)))
    print('  car outline to wall: min %.3f  p5 %.3f  median %.3f m   (steady state, no tracking error)'
          % (car_d.min(), np.percentile(car_d, 5), np.median(car_d)))
    bad = car_d < 0.10
    if bad.any():
        # stretches with less than 10 cm for the car body
        idx = np.flatnonzero(bad)
        groups = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
        for g in groups[:12]:
            i = g[np.argmin(car_d[g])]
            print('    s %5.1f-%5.1f m: car clearance down to %.3f m (ball %.3f m, |kappa| %.2f) at (%.2f, %.2f)'
                  % (s[g[0]], s[g[-1]], car_d[i], ball_d[i], k[i], path[i, 0], path[i, 1]))
        print('  -> %d stretches with < 10 cm for the car body: a few cm of tracking or localisation error touches the wall'
              % len(groups))
    else:
        print('  car body keeps >= 10 cm everywhere (steady state)')
    return car_d


def build(a):
    import setup_levine2nd as sl
    import yaml
    from ball_dribble.track import Track
    meta = yaml.safe_load(open(a.map))
    img = pathlib.Path(a.map).resolve().parent / meta['image']
    sl.ORIGIN, sl.RES = list(meta['origin']), float(meta['resolution'])
    free, hole = sl.clean_map(str(img))
    loop = sl.loop_through_corridor(free, hole)
    if a.reverse:
        loop = loop[::-1]
    track = Track.from_map_yaml(a.map)
    arr = sl.centered_path(track, loop, a.clearance, a.kcap, a.out)
    print('wrote %s' % a.out)
    report(track, arr, 'new path')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('check')
    c.add_argument('--map', required=True)
    c.add_argument('--path', required=True, nargs='+')
    b = sub.add_parser('build')
    b.add_argument('--map', required=True)
    b.add_argument('--out', required=True)
    b.add_argument('--clearance', type=float, default=0.45, help='ball centre to wall [m] (car body ~0.25 m less in corners)')
    b.add_argument('--kcap', type=float, default=0.5, help='curvature cap [1/m]')
    b.add_argument('--reverse', action='store_true', help='clockwise instead of counter-clockwise')
    a = ap.parse_args()
    if a.cmd == 'build':
        return build(a)
    from ball_dribble.track import Track
    track = Track.from_map_yaml(a.map)
    for p in a.path:
        report(track, np.loadtxt(p, delimiter=',', skiprows=1), p)
    return 0


if __name__ == '__main__':
    sys.exit(main())
