"""Detector variants on the bags: coverage of real non-wall objects near the car and phantom obstacles.
  RUN_DIR=<folder of run_NAME.pkl from bag_to_run.py> [RUNS=name,name,...] python3 scripts/eval_detector_bags.py variant [key=value ...]
  variant: base | nozone | ...
Coverage: scans with >= 3 non-wall points (not ball, not car) in the box x in [-0.1, 1.5] (car frame, rear axle), |y| < 0.45:
fraction of those points inside a reported obstacle (+5 cm).  Phantom: reported obstacles whose circle contains the free
ball (> 0.3 m from the notch) estimate, and reported obstacles whose core the current scan sees through (free space)
within 2.5 m of the LiDAR."""
import sys, math, pickle, pathlib, os
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import replay_detector as det_replay
from replay_detector import FakeMap, run
from ball_dribble.mapwalls import MapWalls

RUNS = os.environ.get('RUNS', '2044,2046,2047,2052,2102,2104').split(',')   # run_<name>.pkl in RUN_DIR
variant = sys.argv[1]
over = dict(a.split('=') for a in sys.argv[2:] if '=' in a)
orig_update = det_replay.LidarObstacleDetector.update
LOX = 0.275
acc = {}


def evaluate(D, name):
    walls = MapWalls(FakeMap(D['map']))
    t0 = D['pf'][0, 0]
    be = D['ballest']
    res = dict(n=0, pts=0, cov=0, scans_uncov=0, ball_hit=0, see_thru=0, n_obs=0)
    def upd(self, ranges, angles, pose, ball, t=None):
        if variant == 'nozone':
            self._moving_zones = []
        out = orig_update(self, ranges, angles, pose, ball, t=t)
        lx, ly, lyaw = pose
        rx, ry = lx - LOX * math.cos(lyaw), ly - LOX * math.sin(lyaw)
        r = np.asarray(ranges, float)
        ok = np.isfinite(r) & (r > 0.35) & (r < 3.0)
        x = lx + r[ok] * np.cos(lyaw + angles[ok]); y = ly + r[ok] * np.sin(lyaw + angles[ok])
        dx, dy = x - rx, y - ry
        cx = dx * math.cos(lyaw) + dy * math.sin(lyaw); cy = -dx * math.sin(lyaw) + dy * math.cos(lyaw)
        box = (cx > -0.1) & (cx < 1.5) & (np.abs(cy) < 0.45)
        obs = self.obstacles()
        res['n_obs'] += len(obs)
        if box.any():
            xb, yb = x[box], y[box]
            nw = walls.dist(xb, yb) > 0.12
            if ball is not None:
                nw &= np.hypot(xb - ball[0], yb - ball[1]) > 0.15
            if nw.sum() >= 3:
                cov = np.zeros(int(nw.sum()), bool)
                for o in obs:
                    cov |= np.hypot(xb[nw] - o.x, yb[nw] - o.y) < o.radius + 0.05
                res['n'] += 1; res['pts'] += int(nw.sum()); res['cov'] += int(cov.sum())
                res['scans_uncov'] += int((~cov).sum() >= 3)
                if (~cov).sum() >= 3 and __import__('os').environ.get('SHOW'):
                    xu, yu = xb[nw][~cov], yb[nw][~cov]
                    ccx = (xu - rx) * math.cos(lyaw) + (yu - ry) * math.sin(lyaw); ccy = -(xu - rx) * math.sin(lyaw) + (yu - ry) * math.cos(lyaw)
                    print('   %s %.2f uncovered %d at car x %.2f..%.2f y %.2f..%.2f' % (name, t - t0, (~cov).sum(), ccx.min(), ccx.max(), ccy.min(), ccy.max()))
        if ball is not None:
            bx, by = ball[0] - rx, ball[1] - ry
            bcx = bx * math.cos(lyaw) + by * math.sin(lyaw); bcy = -bx * math.sin(lyaw) + by * math.cos(lyaw)
            free = not (0.45 < bcx < 0.75 and abs(bcy) < 0.12)
            if free and any(math.hypot(ball[0] - o.x, ball[1] - o.y) < o.radius for o in obs):
                res['ball_hit'] += 1
        for tr in self.tracks:
            if tr['hits'] >= self.p.confirm and math.hypot(tr['c'][0] - lx, tr['c'][1] - ly) < 2.5:
                if self._sees_through(tr, ranges, angles, pose):
                    res['see_thru'] += 1
        return out
    det_replay.LidarObstacleDetector.update = upd
    det, life, events = run(D, over)
    det_replay.LidarObstacleDetector.update = orig_update
    res['drops'] = dict(det.dropped)
    return res


tot = dict(n=0, pts=0, cov=0, scans_uncov=0, ball_hit=0, see_thru=0, n_obs=0)
for rn in RUNS:
    D = pickle.load(open(os.path.join(os.environ.get('RUN_DIR', '.'), 'run_%s.pkl' % rn), 'rb'))
    r = evaluate(D, rn)
    for k in tot:
        tot[k] += r[k]
    print('%s scans with objects %4d  covered pts %5.1f%%  scans with >=3 uncovered %4d | free ball inside obstacle %3d | '
          'see-through obstacle-scans %4d | obstacles/scan %.2f | %s' % (rn, r['n'], 100 * r['cov'] / max(r['pts'], 1),
          r['scans_uncov'], r['ball_hit'], r['see_thru'], r['n_obs'] / max(len(D['scan']), 1),
          {k: v for k, v in r['drops'].items() if v}))
print('ALL  scans with objects %4d  covered pts %5.1f%%  scans with >=3 uncovered %4d | free ball inside obstacle %3d | see-through %4d' % (
    tot['n'], 100 * tot['cov'] / max(tot['pts'], 1), tot['scans_uncov'], tot['ball_hit'], tot['see_thru']))
