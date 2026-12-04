"""Lap scenarios on the Levine loop for the hybrid dribble / kick phase (HYBRID_KICK_DESIGN.md §8).

One (almost) full lap: the car starts with the ball on the first long straight and must bring it to a target 1.5 m short
of the start, i.e. ~61.5 m round the 63 m loop through all four corners.  Obstacles follow the project owner's real setup:
at most `n_long` per long side and `n_short` per short side, static, sparse, never within `corner_clear` metres after a
corner exit.  Name: <map>_lap<n_long>x<n_short>_s<seed>  (e.g. levineclosed_lap5x2_s0; lap0x0 = no obstacles).
Use map 'levineclosed' (side corridors closed, like the real test setup); 'levine2nd' has open side corridors.
"""
import math

import numpy as np

from .scenarios import MAPS, Scenario, _Gen

# Levine loop (ball_path_levine2nd.csv, s in metres): long straights and the straight bits of the short ends, from the path
# curvature (|kappa| < 0.25).  Corners: 61.0-2.3, 3.7-4.5, 6.7-10.5, 29.6-34.1, 35.2-36.4, 38.0-42.0.
LONG_SIDES = ((10.5, 29.6), (42.0, 60.0))
SHORT_SIDES = ((2.3, 6.7), (34.1, 38.0))
START_S = 14.0


def straights(path, kmax=0.25, min_len=3.0):
    """(start, end) arc lengths of the straight stretches (|curvature| < kmax, at least min_len long) of a closed path."""
    k = np.abs(path.kappa)
    ok = k < kmax
    if ok.all():
        return [(0.0, path.length)]
    i0 = int(np.flatnonzero(~ok)[0])                         # start the scan at a curved point (wrap-around)
    order = np.roll(np.arange(len(k)), -i0)
    out, start = [], None
    for i in list(order) + [order[0]]:
        if ok[i] and start is None:
            start = path.s[i]
        elif not ok[i] and start is not None:
            end = path.s[i]
            ln = (end - start) % path.length
            if ln >= min_len:
                out.append((float(start), float(start + ln)))
            start = None
    return out


def generate_lap(n_long=5, n_short=2, seed=0, map_name='levine2nd', corner_clear=3.0, start_s=START_S, n_dyn=0,
                 dyn_speed=(0.2, 0.5)):
    """Levine: the owner's layout rules on the known sides.  Other maps (SpatialTrajoptRacing tracks, scenarios.MAPS
    'st*'): straights from the path curvature, >= 8 m long ones get n_long obstacles, 3-8 m ones n_short; the start is
    2 m into the longest straight."""
    g = _Gen(map_name, 7000 + seed)
    L = g.path.length
    if map_name in ('levine2nd', 'levineclosed'):
        long_sides, short_sides = LONG_SIDES, SHORT_SIDES
    else:
        st = []
        for kmax in (0.25, 0.4, 0.6, 0.9):                 # curvy tracks (race1): the least curved stretches
            st = straights(g.path, kmax)
            if st:
                break
        long_sides = [ab for ab in st if ab[1] - ab[0] >= 8.0]
        short_sides = [ab for ab in st if ab[1] - ab[0] < 8.0]
        a, b = max(st, key=lambda ab: ab[1] - ab[0])
        start_s = (a + 2.0) % L
    # fixed start (setup() draws a random one): car with the ball in the scoop, target ~1.5 m short of a full lap
    g.s0, g.D = start_s, L - 1.5
    g.s_ball = g.s0
    g.ball = g.path.to_world(g.s_ball, 0.0)
    p, yaw, _ = g.path.at(g.s0)
    rear = g.ball - g.x_b * np.array([math.cos(float(yaw)), math.sin(float(yaw))])
    g.car = [float(rear[0]), float(rear[1]), float(yaw)]
    g.target_s = (g.s_ball + g.D) % L
    g.target = g.path.to_world(g.target_s, 0.0)
    g.target_r = 0.35
    for a, b in long_sides:
        lo = a + corner_clear
        if a <= start_s < b or a <= start_s + L < b:
            lo = max(lo, start_s + 2.0)                         # not right in front of the start
        hi = b - 1.0
        for _ in range(n_long):
            g.try_add(lambda lo=lo, hi=hi: g.make(g.u(lo, hi), g.u(-0.45, 0.45), size=(0.08, 0.18)), excl_obs=1.5,
                      excl_target=0.6)
    for a, b in short_sides:
        for _ in range(n_short):
            g.try_add(lambda a=a, b=b: g.make(g.u(a + 0.3, b - 0.3), g.rng.choice([-1, 1]) * g.u(0.35, 0.55), size=(0.07, 0.13)),
                      excl_obs=1.2, excl_target=0.6)
    # simple moving obstacles (simulation only): circles patrolling across the track at points on the long straights,
    # spread evenly round the lap, starting their motion at a random time
    from .scenarios import _add_crossing
    if n_dyn > 0 and long_sides:
        tot = sum(b - a for a, b in long_sides)
        for k in range(n_dyn):
            u = (k + 0.5) / n_dyn * tot
            for a, b in long_sides:
                if u <= b - a:
                    break
                u -= b - a
            s = a + min(max(u, corner_clear), b - a - 1.0)
            g.try_add(lambda s=s: _add_crossing(g, s, g.u(*dyn_speed)), tries=10, excl_obs=0.5, excl_target=0.6)
    fam = 'lap%dx%d' % (n_long, n_short) + ('d%d' % n_dyn if n_dyn else '')
    name = '%s_%s_s%d' % (map_name, fam, seed)
    t_max = 400.0 if map_name in ('levine2nd', 'levineclosed') else max(400.0, round(1.5 * L + 100.0))
    return Scenario(name=name, level=0, family=fam, seed=seed, map=map_name,
                    path_file=MAPS[map_name]['path'], start_s=float(g.s0 % L), target_s=float(g.target_s),
                    target_xy=[float(v) for v in g.target], target_radius=g.target_r, car_pose=g.car,
                    ball_xy=[float(v) for v in g.ball], obstacles=[o.to_dict() for o in g.obs],
                    obstacle_sensing=dict(range=4.0, noise=0.0, reveal_range=0.0), t_max=t_max,
                    feasible=True, feasibility=dict(note='lap layout: sparse by construction, not checked'))
