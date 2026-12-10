"""E39 open item (EXPERIMENT_LOG E40 §8): LiDAR tracks at the scan edge (|bearing| > 115 deg) beside the car, replayed
with the current detector (config/ball.yaml) and as recorded on the car (/lidar_obstacles in the bag).  Per run: scans
with a track within 0.35 m of the body, split standing (odometry < 0.03 m/s) / moving, and the standing periods with the
deadman (joystick button 8), the modes and the commanded speed.
  python3 scripts/edge_tracks_bags.py <folder of run_HHMM.pkl> 2044 2046 ...   (pickles: scripts/bag_to_run.py)"""
import sys, math, pickle, os
import numpy as np
import pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import replay_detector as R
from ball_dribble.obstacles import body_polygon
LOX = 0.275
body = body_polygon()
seg = np.concatenate([np.linspace(a, b, 30) for a, b in zip(body[:-1], body[1:])])

def clear_and_bearing(lp, c, r):
    lx, ly, lyaw = lp
    rx, ry = lx - LOX * math.cos(lyaw), ly - LOX * math.sin(lyaw)
    dx, dy = c[0] - rx, c[1] - ry
    cx = dx * math.cos(lyaw) + dy * math.sin(lyaw); cy = -dx * math.sin(lyaw) + dy * math.cos(lyaw)
    inside = body[0, 0] <= cx <= body[1, 0] and abs(cy) <= body[2, 1]
    d = float(np.min(np.hypot(seg[:, 0] - cx, seg[:, 1] - cy)))
    clr = (-d if inside else d) - r
    bear = math.degrees(math.atan2(cy, cx - LOX))           # from the LiDAR
    return clr, bear, cx, cy

def speed_at(D, t):
    o = D['odom']; k = np.searchsorted(o[:, 0], t) - 1
    return abs(o[max(k, 0), 2])

for rn in sys.argv[2:]:
    D = pickle.load(open(os.path.join(sys.argv[1], 'run_%s.pkl' % rn), 'rb'))
    t0 = D['pf'][0, 0]
    rec = dict(stand=[], move=[])
    orig = R.LidarObstacleDetector.update
    def upd(self, ranges, angles, pose, ball, t=None):
        out = orig(self, ranges, angles, pose, ball, t=t)
        v = speed_at(D, t)
        for o in out:
            clr, bear, cx, cy = clear_and_bearing(pose, (o.x, o.y), o.radius)
            if clr < 0.35 and abs(bear) > 115:
                rec['stand' if v < 0.03 else 'move'].append((t - t0, clr, bear, o.radius, cx, cy))
        return out
    R.LidarObstacleDetector.update = upd
    R.run(D, {}, verbose=False)
    R.LidarObstacleDetector.update = orig
    # recorded on the car
    pf = D['pf']; carrec = dict(stand=0, move=0, over=0)
    for (t, lst) in D['obs']:
        k = np.searchsorted(pf[:, 0], t) - 1
        if k < 0: continue
        lp = tuple(pf[k, 2:5]); v = speed_at(D, t)
        for it in lst:
            if it[0] == 'del' or len(it) < 7: continue
            clr, bear, _, _ = clear_and_bearing(lp, (it[2], it[3]), it[4])
            if clr < 0.35 and abs(bear) > 115:
                carrec['stand' if v < 0.03 else 'move'] += 1
                carrec['over'] += clr < 0
    st = np.array([r[1] for r in rec['stand']]) if rec['stand'] else np.zeros(0)
    print('%s replay: edge tracks near body: standing %d scans (overlapping %d, min clr %s), moving %d | on the car: standing %d moving %d overlapping %d'
          % (rn, len(rec['stand']), int((st < 0).sum()), '%.2f' % st.min() if len(st) else '-', len(rec['move']),
             carrec['stand'], carrec['move'], carrec['over']))
    for r in rec['stand'][::max(1, len(rec['stand']) // 6)]:
        print('    t %.1f clr %.2f bearing %.0f r %.2f car (%.2f, %.2f)' % r)

    # standing periods > 1 s: deadman (button 8), modes, commanded speed
    o = D['odom']
    J = D['joy']; jt = np.array([j[0] for j in J]); jb = np.array([j[2] for j in J])
    mt = np.array([m[0] for m in D['mode']]); mm = [m[1] for m in D['mode']]
    dr = D['drive']
    still = np.abs(o[:, 2]) < 0.03
    iv, s0 = [], None
    for i in range(len(o)):
        if still[i] and s0 is None:
            s0 = o[i, 0]
        if (not still[i] or i == len(o) - 1) and s0 is not None:
            if o[i, 0] - s0 > 1.0:
                iv.append((s0, o[i, 0]))
            s0 = None
    for a, b in iv:
        k = (jt >= a) & (jt <= b); dm = jb[k][:, 8].mean() if k.any() else float('nan')
        km = (mt >= a) & (mt <= b); modes = sorted(set(m for m, kk in zip(mm, km) if kk))
        kd = (dr[:, 0] >= a) & (dr[:, 0] <= b); vcmd = dr[kd, 2]
        print('   standing %.1f-%.1f s: deadman held %.0f %% | modes %s | v_cmd mean %.2f max %.2f' % (
            a - t0, b - t0, 100 * dm, modes, vcmd.mean() if len(vcmd) else np.nan, vcmd.max() if len(vcmd) else np.nan))
