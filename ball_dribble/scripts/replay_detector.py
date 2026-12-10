"""Replay the LiDAR obstacle detector on a run pickle (as lidar_obstacle_node does) and log every track's life:
birth, confirmation, drop reason, distance to the LiDAR at the drop.
  python3 scripts/replay_detector.py run.pkl [key=value ...]   (DetectorParams overrides)"""
import sys, math, pickle, pathlib
import numpy as np
REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from ball_dribble.lidar_obstacles import DetectorParams, LidarObstacleDetector, LidarParams
from ball_dribble.mapwalls import MapWalls
import yaml

CFG = yaml.safe_load(open(REPO / 'config' / 'ball.yaml'))['lidar_obstacle_node']['ros__parameters']


class FakeMap:
    def __init__(self, M):
        class Info: pass
        self.info = Info()
        self.info.width, self.info.height, self.info.resolution = M['w'], M['h'], M['res']
        class P: pass
        self.info.origin = P(); self.info.origin.position = P(); self.info.origin.orientation = P()
        o = self.info.origin.orientation; o.x = o.y = o.z = 0.0; o.w = 1.0
        self.info.origin.position.x, self.info.origin.position.y = M['ox'], M['oy']
        self.data = M['data'].ravel().tolist()


def make_det(D, over):
    from dataclasses import fields
    kw = {}
    names = {f.name: f for f in fields(DetectorParams)}
    for k, v in CFG.items():
        if k in names:
            kw[k] = type(names[k].default)(v)
    for k, v in over.items():
        d = names[k].default
        kw[k] = (str(v).lower() in ('1', 'true', 'yes')) if isinstance(d, bool) else type(d)(v)
    walls = MapWalls(FakeMap(D['map']))
    return LidarObstacleDetector(walls, DetectorParams(**kw), LidarParams())


def run(D, over, verbose=True, t_range=None):
    det = make_det(D, over)
    pf = D['pf']
    t0 = pf[0, 0]
    stamps = pf[:, 1]
    be = D['ballest']
    events = []
    life = {}
    for (t_recv, t_scan, amin, ainc, rng) in D['scan']:
        # poses received before this scan was received (as the node would have them)
        n = np.searchsorted(pf[:, 0], t_recv)
        if n < 2:
            continue
        h = pf[max(0, n - 50):n]
        # interpolate (node pose_at)
        i = len(h) - 1
        while i > 0 and h[i - 1][1] > t_scan:
            i -= 1
        a, b = (h[i - 1], h[i]) if i > 0 else (h[0], h[1])
        if b[1] - a[1] < 1e-4:
            pose = (b[2], b[3], b[4])
        else:
            u = (t_scan - a[1]) / (b[1] - a[1])
            u = min(max(u, -0.1 / (b[1] - a[1])), 1.0 + 0.1 / (b[1] - a[1]))
            dyaw = (b[4] - a[4] + math.pi) % (2 * math.pi) - math.pi
            pose = (a[2] + u * (b[2] - a[2]), a[3] + u * (b[3] - a[3]), a[4] + u * dyaw)
        if abs(t_scan - h[-1][1]) > 0.3:
            continue
        k = np.searchsorted(be[:, 0], t_recv) - 1 if len(be) else -1
        ball = (be[k, 1], be[k, 2]) if k >= 0 and t_recv - be[k, 0] < 1.0 else None
        angles = amin + ainc * np.arange(len(rng))
        det.lidar.fov = float(angles[-1] - angles[0])
        before = {tr['id']: (tr['c'].copy(), tr['r'], tr['hits']) for tr in det.tracks}
        dr0 = dict(getattr(det, 'dropped', {}))
        det.update(np.asarray(rng, float), angles, pose, ball, t=t_scan)
        dr1 = dict(det.dropped)
        diff = {k2: dr1.get(k2, 0) - dr0.get(k2, 0) for k2 in dr1 if dr1.get(k2, 0) != dr0.get(k2, 0)}
        after = {tr['id']: tr for tr in det.tracks}
        tt = t_scan - t0
        for tr in det.tracks:
            if tr['id'] not in life:
                life[tr['id']] = dict(born=tt, c=tr['c'].copy(), conf=None, moved_born=tr.get('moved', False))
            if tr['hits'] >= det.p.confirm and life[tr['id']]['conf'] is None:
                life[tr['id']]['conf'] = tt
            life[tr['id']]['c'] = tr['c'].copy(); life[tr['id']]['r'] = tr['r']; life[tr['id']]['hits'] = tr['hits']
        gone = [i2 for i2 in before if i2 not in after]
        for i2 in gone:
            c, r, hits = before[i2]
            d = float(np.hypot(c[0] - pose[0], c[1] - pose[1]))
            if i2 not in life:
                life[i2] = dict(born=tt, c=c, conf=None, moved_born=None)
            life[i2]['drop'] = (tt, d, diff, hits)
            events.append((tt, i2, c, r, hits, d, diff))
    return det, life, events


if __name__ == '__main__':
    D = pickle.load(open(sys.argv[1], 'rb'))
    over = dict(a.split('=') for a in sys.argv[2:] if '=' in a)
    det, life, events = run(D, over)
    print('dropped totals', det.dropped)
    # confirmed tracks that got dropped
    for i2, L in sorted(life.items()):
        if L.get('conf') is None and 'drop' in L and L['drop'][3] < 3:
            continue
        dd = L.get('drop')
        print('track %3d born %5.1f conf %s at (%.2f, %.2f) r %.2f hits %s moved_born %s -> %s' % (
            i2, L['born'], '%.1f' % L['conf'] if L['conf'] is not None else '-', L['c'][0], L['c'][1], L.get('r', 0),
            L.get('hits'), L['moved_born'],
            'dropped %.1f at %.2f m (%s, hits %d)' % (dd[0], dd[1], dd[2], dd[3]) if dd else 'alive'))
    # unconfirmed tracks born 'moved' (never reportable)
    nm = [L for L in life.values() if L['moved_born']]
    print('tracks born moved:', len(nm))
    if nm:
        cs = np.array([L['c'] for L in nm])
        # group them
        groups = []
        for c in cs:
            for g in groups:
                if np.hypot(*(g[0] - c)) < 0.6:
                    g[1] += 1; break
            else:
                groups.append([c, 1])
        print('  places:', ', '.join('(%.1f,%.1f) x%d' % (g[0][0], g[0][1], g[1]) for g in groups))
