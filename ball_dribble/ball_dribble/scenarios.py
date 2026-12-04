"""Reproducible dribbling scenarios: start, target, ball placement and randomised obstacles on an existing map (ROS-free).

A scenario is the car with the ball (or the ball somewhere ahead), a target point further along the map's ball path, and
obstacles placed in the path's Frenet frame (s along the path, e to its left).  Everything is drawn from
`numpy.random.default_rng(seed)`, so (level, family, seed, map) -> the same scenario on every machine.

Difficulty levels
    0  no obstacles (reference)
    1  sparse: 2 small obstacles at the corridor edges, open path
    2  moderate: 4 circles/boxes anywhere in the corridor
    3  narrow passages: gates (an obstacle on each side, 0.55-0.75 m gap) and an obstacle near the target
    4  slalom: 5 obstacles on the path, alternating sides, 1.8-2.6 m apart
    5  stress: level-4 layout plus crossing (moving) obstacles, a knock to the ball, noisier sensing, ball not in the scoop

Scenario families (targeted situations, level-independent): see FAMILIES.

Feasibility, two checks (static obstacles; moving ones leave a gap at some time):
  * `check_feasibility`: bottleneck clearance of the free space between the ball and the target (the largest disc that
    can travel from one to the other without leaving the corridor stretch) must exceed the car's half width;
  * `kinematic_feasibility`: a Hybrid-A* search finds a forward-only drive of the whole car footprint, with its minimum
    turning radius, until the ball in its scoop is inside the target circle.  A disc fitting through is not enough: a
    0.8 m car with a 1 m turning radius cannot always follow it through a slalom on a corner.
A scenario failing either is flagged `feasible = False`; the generator re-draws such layouts unless the family asks for
a blocked passage on purpose.
"""
import json
import glob
import math
import os
from dataclasses import asdict, dataclass, field

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .obstacles import Obstacle, ObstacleSet, car_outline, exact_clearance
from .physics import HALF_WIDTH, LEGACY_SCOOP_APEX_X, make_scoop, rider_x

# Scenario generation keeps the car geometry it was written with (scoop apex 0.475, kinematic check wheelbase 0.46), so
# scenario sets stay identical across plant / controller parameter changes (E21).
GEN_APEX_X = LEGACY_SCOOP_APEX_X


def start_pose(car_pose, ball_xy, apex_x=None, scoop='channel'):
    """The scenario's car start pose for the actual scoop geometry: a scenario that starts with the ball in the scoop
    (generated with GEN_APEX_X) gets the car moved back/forward along its heading so the ball sits in the real scoop."""
    x, y, yaw = (float(v) for v in car_pose)
    xb_gen = rider_x(make_scoop(scoop, apex_x=GEN_APEX_X), 0.033)
    c, s_ = math.cos(yaw), math.sin(yaw)
    if math.hypot(ball_xy[0] - (x + xb_gen * c), ball_xy[1] - (y + xb_gen * s_)) > 0.03:
        return [x, y, yaw]                                   # ball not in the scoop at the start: keep the pose
    shift = rider_x(make_scoop(scoop, apex_x=apex_x), 0.033) - xb_gen
    return [x - shift * c, y - shift * s_, yaw]

PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))   # realpath: the source tree also via a colcon symlink build
MAPS = {
    'levine2nd': dict(yaml=os.path.join(PKG, 'maps', 'levine_2nd.yaml'), path=os.path.join(PKG, 'paths', 'ball_path_levine2nd.csv')),
    # the same loop with the side corridors / junction closed (as for the real-car tests): scripts/close_levine_map.py
    'levineclosed': dict(yaml=os.path.join(PKG, 'maps', 'levine_2nd_closed.yaml'),
                         path=os.path.join(PKG, 'paths', 'ball_path_levine2nd.csv')),
    'race2': dict(yaml=None, path=os.path.join(PKG, 'paths', 'ball_path.csv')),
}
# SpatialTrajoptRacing tracks (scripts/setup_trajopt_maps.py): maps/st_<name>.yaml + paths/st_<name>.csv -> map 'st<name>'
# f1tenth_racetracks tracks (scripts/setup_racetracks.py, simulation only): maps/rt_<name>.yaml -> map 'rt<name>'
for _pre in ('st', 'rt'):
    for _y in sorted(glob.glob(os.path.join(PKG, 'maps', '%s_*.yaml' % _pre))):
        _n = os.path.basename(_y)[3:-5]
        _p = os.path.join(PKG, 'paths', '%s_%s.csv' % (_pre, _n))
        if os.path.exists(_p):
            MAPS[_pre + _n] = dict(yaml=_y, path=_p)
_WALLS = {}


def load_walls(name):
    """Wall distance field of a registered map (cached)."""
    if name not in _WALLS:
        from .track import Track
        y = MAPS[name]['yaml']
        _WALLS[name] = Track.from_map_yaml(y) if y else Track()
    return _WALLS[name]


class BasePath:
    """The map's ball path as arrays, with Frenet conversion (closed loop)."""

    def __init__(self, path_file=None, data=None):
        d = np.genfromtxt(path_file, delimiter=',', skip_header=1) if data is None else np.asarray(data, float)
        self.xy, self.yaw, self.kappa = d[:, :2], d[:, 2], d[:, 3]
        seg = np.hypot(*(np.roll(self.xy, -1, 0) - self.xy).T)
        self.s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
        self.length = float(seg.sum())
        self.normal = np.column_stack([-np.sin(self.yaw), np.cos(self.yaw)])
        self.tree = cKDTree(self.xy)

    def at(self, s):
        """(point, yaw, normal) at arc length s (linear interpolation, wraps)."""
        s = np.asarray(s, float) % self.length
        x = np.interp(s, self.s, self.xy[:, 0], period=self.length)
        y = np.interp(s, self.s, self.xy[:, 1], period=self.length)
        c = np.interp(s, self.s, np.cos(self.yaw), period=self.length)
        sn = np.interp(s, self.s, np.sin(self.yaw), period=self.length)
        yaw = np.arctan2(sn, c)
        return np.stack([x, y], -1), yaw, np.stack([-np.sin(yaw), np.cos(yaw)], -1)

    def to_world(self, s, e):
        p, _, n = self.at(s)
        return p + np.asarray(e, float)[..., None] * n

    def to_frenet(self, pts):
        """(s, e) of world points (nearest vertex, refined on its two segments)."""
        pts = np.atleast_2d(np.asarray(pts, float))
        _, i = self.tree.query(pts)
        best_s, best_e, best_d = np.zeros(len(pts)), np.zeros(len(pts)), np.full(len(pts), np.inf)
        n = len(self.xy)
        for off in (-1, 0):
            a = (i + off) % n
            b = (a + 1) % n
            ab = self.xy[b] - self.xy[a]
            L2 = np.maximum((ab ** 2).sum(1), 1e-12)
            t = np.clip(((pts - self.xy[a]) * ab).sum(1) / L2, 0.0, 1.0)
            q = self.xy[a] + t[:, None] * ab
            d = np.hypot(*(pts - q).T)
            e = (ab[:, 0] * (pts[:, 1] - q[:, 1]) - ab[:, 1] * (pts[:, 0] - q[:, 0])) / np.sqrt(L2)
            better = d < best_d
            best_d = np.where(better, d, best_d)
            best_s = np.where(better, self.s[a] + t * np.sqrt(L2), best_s)
            best_e = np.where(better, e, best_e)
        return best_s, best_e


_PATHS = {}


def base_path(name):
    if name not in _PATHS:
        _PATHS[name] = BasePath(MAPS[name]['path'])
    return _PATHS[name]


@dataclass
class Scenario:
    name: str
    level: int
    family: str
    seed: int
    map: str
    path_file: str
    start_s: float
    target_s: float
    target_xy: list
    target_radius: float
    car_pose: list
    ball_xy: list
    ball_v: list = field(default_factory=lambda: [0.0, 0.0])
    obstacles: list = field(default_factory=list)
    disturb: list = field(default_factory=list)            # [t, along, side] knocks to the ball [s, m/s, m/s]
    sensing: dict = field(default_factory=dict)            # overrides: pose_noise, cam (CameraParams fields)
    obstacle_sensing: dict = field(default_factory=dict)   # range, noise, reveal_range (see episode.ObstaclePerception)
    t_max: float = 90.0
    feasible: bool = True
    feasibility: dict = field(default_factory=dict)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        d = dict(d)
        d['path_file'] = MAPS[d['map']]['path'] if not os.path.exists(d.get('path_file', '')) else d['path_file']
        return cls(**{k: v for k, v in d.items() if k in cls.__dataclass_fields__})

    def save(self, fn):
        with open(fn, 'w') as f:
            json.dump(self.to_dict(), f, indent=1)

    @classmethod
    def load(cls, fn):
        with open(fn) as f:
            return cls.from_dict(json.load(f))


# =============================================================================================
# Feasibility
# =============================================================================================
def check_feasibility(walls, path, obstacles, start_xy, target_xy, s_from, s_to, res=0.05, margin_back=1.0, reach=2.0):
    """Bottleneck clearance between start_xy and target_xy through the corridor stretch s_from-margin_back .. s_to+1.

    Clearance = distance to the nearest wall or static obstacle.  Returns dict(bottleneck=..., ...): the largest r such that a
    disc of radius r can move from start to target.  Dynamic obstacles are ignored (they leave a gap at some time)."""
    s_lo, span = s_from - margin_back, (s_to - s_from) % path.length + margin_back + 1.0
    ss = s_lo + np.arange(0.0, span, 0.25)
    pts = path.at(ss)[0]
    lo, hi = pts.min(0) - reach, pts.max(0) + reach
    gx, gy = np.arange(lo[0], hi[0], res), np.arange(lo[1], hi[1], res)
    X, Y = np.meshgrid(gx, gy)
    P = np.column_stack([X.ravel(), Y.ravel()])
    s_p, e_p = path.to_frenet(P)
    ds = (s_p - s_lo) % path.length
    region = (ds <= span) & (np.abs(e_p) <= reach)
    clear = walls.dist(P[:, 0], P[:, 1])
    static = ObstacleSet([o for o in obstacles if not o.dynamic])
    if len(static):
        clear = np.minimum(clear, static.sdf(P[:, 0], P[:, 1], 0.0))
    clear = np.where(region, clear, -1.0).reshape(X.shape)
    # start / goal = every cell within `near` of the point: an obstacle placed right next to the ball on purpose must not
    # count as the bottleneck of the whole route
    near = 0.35
    in_a = (np.hypot(X - start_xy[0], Y - start_xy[1]) <= near) & (clear > 0)
    in_b = (np.hypot(X - target_xy[0], Y - target_xy[1]) <= near) & (clear > 0)
    if not in_a.any() or not in_b.any():
        return dict(bottleneck=0.0, connected=False)

    def connected(r):
        lab, _ = ndimage.label(clear >= r)
        la = set(np.unique(lab[in_a])) - {0}
        return bool(la & (set(np.unique(lab[in_b])) - {0}))

    lo_r, hi_r = 0.0, float(min(clear[in_a].max(), clear[in_b].max()))
    if hi_r <= 0 or not connected(1e-3):
        return dict(bottleneck=0.0, connected=False)
    for _ in range(12):
        mid = 0.5 * (lo_r + hi_r)
        lo_r, hi_r = (mid, hi_r) if connected(mid) else (lo_r, mid)
    return dict(bottleneck=round(lo_r, 4), connected=True)


def kinematic_feasibility(walls, path, obstacles, car_pose, target_xy, target_r, s_from, s_to, x_b=0.5081,
                          wheelbase=0.46, max_steer=0.4189, step=0.2, clearance=0.0, max_expand=40000, scoop=None):
    """Can the car itself (forward only, minimum turning radius wheelbase / tan(max_steer)) drive from car_pose until the
    ball position in its scoop (x_b ahead of the rear axle) is inside the target circle, with its whole footprint
    (footprint_discs, i.e. body + scoop, slightly conservative) at least `clearance` from walls and static obstacles?

    Hybrid A* over the rear-axle pose: arc primitives of length `step` at 5 curvatures, cells 0.1 m x 0.1 m x 10 deg,
    heuristic = distance to go along the ball path (weighted by 1.3), confined to the corridor stretch
    s_from - 1 .. s_to + 1 so it cannot go round the loop.  A disc passing (check_feasibility) is necessary, not sufficient:
    a 0.8 m long car with a 1 m turning radius may not fit through a slalom or a corner that a disc does.
    Returns dict(kinematic=bool, expanded=int, path_len=float or None)."""
    import heapq
    from .obstacles import footprint_discs
    xs, rs = footprint_discs(scoop if scoop is not None else make_scoop('channel', apex_x=GEN_APEX_X))
    static = [o for o in obstacles if not o.dynamic]
    f = walls.sdist if hasattr(walls, 'sdist') else walls.dist
    kmax = math.tan(max_steer) / wheelbase
    kappas = np.array([-kmax, -0.5 * kmax, 0.0, 0.5 * kmax, kmax])
    L = path.length
    span = (s_to - s_from) % L
    tgt = np.asarray(target_xy, float)

    def free(px, py, yaw):
        """px, py, yaw arrays (M,) -> bool (M,) footprint clear."""
        cx = px[:, None] + np.cos(yaw)[:, None] * xs[None]
        cy = py[:, None] + np.sin(yaw)[:, None] * xs[None]
        d = f(cx.ravel(), cy.ravel()).reshape(cx.shape) - rs[None]
        for o in static:
            d = np.minimum(d, o.sdf(cx, cy, 0.0) - rs[None])
        return d.min(axis=1) >= clearance

    def togo(px, py):
        s, _ = path.to_frenet(np.column_stack([px + 0.0, py + 0.0]))
        rel = (s - s_from) % L
        return np.where(rel > L - 1.5, -1.0, span - rel), rel

    def key(x, y, yaw):
        return (int(round(x / 0.1)), int(round(y / 0.1)), int(round((yaw % (2 * math.pi)) / math.radians(10))) % 36)

    x0, y0, h0 = car_pose
    rx0, ry0 = x0 + x_b * math.cos(h0), y0 + x_b * math.sin(h0)
    g0, _ = togo(np.array([rx0]), np.array([ry0]))
    openq = [(1.3 * max(g0[0], 0.0), 0.0, x0, y0, h0)]
    seen = {key(x0, y0, h0)}
    expanded = 0
    while openq and expanded < max_expand:
        _, g, x, y, h = heapq.heappop(openq)
        expanded += 1
        if math.hypot(x + x_b * math.cos(h) - tgt[0], y + x_b * math.sin(h) - tgt[1]) <= target_r:
            return dict(kinematic=True, expanded=expanded, path_len=round(g, 2))
        # arc end points (and the mid point for the collision check) for every curvature
        nx, ny, nh, ok = [], [], [], []
        for frac in (0.5, 1.0):
            ds_ = step * frac
            hh = h + kappas * ds_
            with np.errstate(divide='ignore', invalid='ignore'):
                ex = np.where(np.abs(kappas) > 1e-9, x + (np.sin(hh) - math.sin(h)) / kappas, x + ds_ * math.cos(h))
                ey = np.where(np.abs(kappas) > 1e-9, y - (np.cos(hh) - math.cos(h)) / kappas, y + ds_ * math.sin(h))
            nx.append(ex), ny.append(ey), nh.append(hh)
        good = free(nx[0], ny[0], nh[0]) & free(nx[1], ny[1], nh[1])
        hx, hy = nx[1] + x_b * np.cos(nh[1]), ny[1] + x_b * np.sin(nh[1])
        rem, rel = togo(hx, hy)
        for k in np.flatnonzero(good & (rem > -1.0) & (rel <= span + 1.0)):
            kk = key(nx[1][k], ny[1][k], nh[1][k])
            if kk in seen:
                continue
            seen.add(kk)
            g2 = g + step + 0.02 * abs(kappas[k])
            heapq.heappush(openq, (g2 + 1.3 * max(rem[k], 0.0), g2, float(nx[1][k]), float(ny[1][k]), float(nh[1][k])))
    return dict(kinematic=False, expanded=expanded, path_len=None)


# =============================================================================================
# Generator
# =============================================================================================
LEVELS = (0, 1, 2, 3, 4, 5)
FAMILIES = {
    'direct': 'obstacles on the direct path (level-2 density)',
    'near_vehicle': 'obstacles a few cm beside and just ahead of the car at the start',
    'near_ball': 'an obstacle 0.4-0.8 m ahead of the ball on the path',
    'between': 'the ball rests 1.8-2.5 m ahead of the car with an obstacle between them',
    'narrow': 'a narrow gate (0.55-0.65 m) and wall-attached obstacles',
    'near_target': 'obstacles close to the target',
    'sudden': 'obstacles hidden until the car is within 1.2-1.8 m (pop-up)',
    'approach_angle': 'ball off the path, car at an angle to it',
    'separation': 'the ball is knocked away near obstacles',
    'dynamic': 'obstacles crossing the corridor',
    'blocked': 'the corridor is fully blocked (infeasible on purpose: the car must stop safely)',
}

CAR_HALF = max(HALF_WIDTH, 0.17)       # body or scoop mouth, whichever is wider [m]


class _Gen:
    def __init__(self, map_name, seed, scoop='channel'):
        self.map, self.seed = map_name, seed
        self.rng = np.random.default_rng(seed)
        self.walls, self.path = load_walls(map_name), base_path(map_name)
        self.scoop = make_scoop(scoop, apex_x=GEN_APEX_X)
        self.x_b = rider_x(self.scoop, 0.033)
        self.outline = car_outline(self.scoop)
        self.obs = []

    def u(self, a, b):
        return float(self.rng.uniform(a, b))

    def setup(self, D=None, ball_gap=0.0, ball_e=0.0, car_yaw_off=0.0):
        L = self.path.length
        self.s0 = self.u(0.0, L)
        self.D = D if D is not None else self.u(11.0, 16.0)
        self.s_ball = self.s0 + ball_gap
        self.ball = self.path.to_world(self.s_ball, ball_e)
        p, yaw, _ = self.path.at(self.s0)
        yaw = float(yaw) + car_yaw_off
        ball_seat = self.path.to_world(self.s0, 0.0) if ball_gap > 0 or ball_e != 0 else self.ball
        rear = ball_seat - self.x_b * np.array([math.cos(yaw), math.sin(yaw)])
        self.car = [float(rear[0]), float(rear[1]), yaw]
        self.target_s = (self.s_ball + self.D) % L
        self.target = self.path.to_world(self.target_s, 0.0)
        self.target_r = 0.35

    def frenet_ok(self, o, excl_car=0.25, excl_ball=0.30, excl_target=0.30, excl_obs=0.10, wall_ok=True):
        c = o.center(0.0)
        if wall_ok and float(self.walls.dist(c[0], c[1])) < min(o.bound_radius * 0.5, 0.08):
            return False                                                   # centre (almost) inside a wall
        if exact_clearance(tuple(self.car), self.outline, ObstacleSet([o]), 0.0) < excl_car:
            return False
        if float(o.sdf(self.ball[0], self.ball[1])) < 0.033 + excl_ball:
            return False
        if float(o.sdf(self.target[0], self.target[1])) < self.target_r + excl_target:
            return False
        for q in self.obs:
            cq = q.center(0.0)
            if math.hypot(*(c - cq)) < o.bound_radius + q.bound_radius + excl_obs:
                return False
        return True

    def make(self, s, e, kind=None, size=(0.08, 0.18), yaw_rand=True):
        kind = kind or ('circle' if self.rng.random() < 0.6 else 'box')
        c = self.path.to_world(s, e)
        yaw = float(self.path.at(s)[1])
        if kind == 'circle':
            return Obstacle('circle', float(c[0]), float(c[1]), radius=self.u(*size))
        hx, hy = self.u(*size), self.u(*size)
        return Obstacle('box', float(c[0]), float(c[1]), hx=hx, hy=hy, yaw=yaw + (self.u(-0.8, 0.8) if yaw_rand else 0.0))

    def try_add(self, sampler, tries=40, **excl):
        for _ in range(tries):
            o = sampler()
            if o is not None and self.frenet_ok(o, **excl):
                self.obs.append(o)
                return o
        return None

    def lateral_room(self, s, e_from, direction):
        """Distance from lateral offset e_from to the wall, in the given direction (+1 left, -1 right)."""
        a = np.arange(0.0, 2.0, 0.02)
        p = self.path.to_world(np.full(len(a), s), e_from + direction * a)
        d = self.walls.dist(p[:, 0], p[:, 1])
        k = np.argmax(d < 0.02) if (d < 0.02).any() else len(a) - 1
        return float(a[k])


def _feasibility(g):
    f = check_feasibility(g.walls, g.path, g.obs, g.ball, g.target, g.s_ball, g.target_s, reach=3.0)
    f['car_half_width'] = CAR_HALF
    f['disc_feasible'] = bool(f['connected'] and f['bottleneck'] >= CAR_HALF + 0.01)
    if f['disc_feasible']:
        s_car = float(g.path.to_frenet(np.array(g.car[:2]))[0][0])
        k = kinematic_feasibility(g.walls, g.path, g.obs, g.car, g.target, g.target_r, s_car, g.target_s, x_b=g.x_b,
                                  scoop=g.scoop)
        f['kinematic'], f['kin_expanded'], f['kin_path_len'] = k['kinematic'], k['expanded'], k['path_len']
    else:
        f['kinematic'] = False
    f['feasible'] = bool(f['disc_feasible'] and f['kinematic'])
    f['comfortable'] = bool(f['bottleneck'] >= CAR_HALF + 0.08)
    blocking = 0
    for o in g.obs:
        _, e = g.path.to_frenet(o.center(0.0))
        if abs(float(e[0])) < o.bound_radius + CAR_HALF + 0.05:
            blocking += 1
    f['n_blocking'] = blocking
    return f


def _level_layout(g, level):
    L = g.path.length
    s_a, s_b = g.s_ball + 1.2, g.s_ball + g.D - 0.9

    def s_uniform():
        return g.u(s_a, s_b)

    if level == 1:
        for _ in range(2):
            g.try_add(lambda: g.make(s_uniform(), g.rng.choice([-1, 1]) * g.u(0.38, 0.58), size=(0.07, 0.13)), excl_obs=3.0)
    elif level == 2:
        for _ in range(4):
            g.try_add(lambda: g.make(s_uniform(), g.u(-0.45, 0.45), size=(0.08, 0.20)), excl_obs=1.2)
    elif level == 3:
        n_gates = 2
        for k in range(n_gates):
            s = s_a + (k + 0.5) * (s_b - s_a - 1.5) / n_gates + g.u(-0.6, 0.6)
            gap = g.u(0.55, 0.75)
            centre = g.u(-0.15, 0.15)
            for side in (-1, 1):
                def mk(side=side, s=s, gap=gap, centre=centre):
                    o = g.make(s, 0.0, size=(0.10, 0.18), yaw_rand=False)
                    e = centre + side * (gap / 2 + (o.radius if o.kind == 'circle' else o.hy))
                    c = g.path.to_world(s, e)
                    o.x, o.y = float(c[0]), float(c[1])
                    return o
                g.try_add(mk, tries=5, excl_obs=0.0)
        g.try_add(lambda: g.make((g.target_s - g.u(1.0, 1.8)), g.u(-0.3, 0.3), size=(0.08, 0.15)), excl_target=0.25)
    elif level in (4, 5):
        n = 5
        spacing = g.u(1.8, 2.6)
        side = g.rng.choice([-1, 1])
        s = s_a + 0.3
        for _ in range(n):
            if (s - g.s_ball) > g.D - 1.0:
                break
            g.try_add(lambda s=s, side=side: g.make(s + g.u(-0.2, 0.2), side * g.u(0.0, 0.2), size=(0.10, 0.20)), tries=15, excl_obs=0.3)
            s += spacing
            side = -side
    return s_a, s_b


def _add_crossing(g, s, speed, r=None):
    """A circle crossing the corridor at s, patrolling wall to wall."""
    r = r or g.u(0.10, 0.16)
    left = g.lateral_room(s, 0.0, +1) - r - 0.05
    right = g.lateral_room(s, 0.0, -1) - r - 0.05
    if left + right < 0.3:
        return None
    start_side = g.rng.choice([-1, 1])
    e0 = left if start_side > 0 else -right
    p0 = g.path.to_world(s, e0)
    n = g.path.at(s)[2]
    v = -start_side * speed * n
    o = Obstacle('circle', float(p0[0]), float(p0[1]), radius=r, vx=float(v[0]), vy=float(v[1]),
                 t_span=(left + right) / speed, t0=g.u(0.0, 4.0))
    return o


def generate(level=0, seed=0, map_name='levine2nd', family=None, max_redraw=20):
    """Build one scenario.  family=None -> a difficulty level; else one of FAMILIES (level is then only a label)."""
    fam = family or 'level%d' % level
    for attempt in range(max_redraw):
        g = _Gen(map_name, seed * 1000 + attempt)
        disturb, sensing, osense = [], {}, dict(range=4.0, noise=0.0, reveal_range=0.0)
        ball_v = [0.0, 0.0]
        if family is None:
            if level == 5:
                g.setup(ball_gap=g.u(0.5, 1.2), ball_e=g.u(-0.2, 0.2))
            else:
                g.setup()
            _level_layout(g, level)
            if level == 5:
                for _ in range(int(g.rng.integers(1, 3))):
                    s = g.u(g.s_ball + 3.0, g.s_ball + g.D - 2.0)
                    g.try_add(lambda s=s: _add_crossing(g, s, g.u(0.15, 0.35)), tries=10, excl_obs=0.2)
                disturb = [[g.u(8.0, 20.0), g.u(-0.5, 0.9), g.u(-0.5, 0.5)]]
                sensing = dict(pose_noise=[0.02, 0.01], cam=dict(p_detect=0.9))
                osense['noise'] = 0.02
        else:
            if family == 'between':
                g.setup(ball_gap=g.u(1.8, 2.5))
            elif family == 'approach_angle':
                g.setup(ball_gap=g.u(0.8, 1.4), ball_e=g.rng.choice([-1, 1]) * g.u(0.25, 0.45), car_yaw_off=g.u(-0.5, 0.5))
            else:
                g.setup()
            s_a, s_b = g.s_ball + 1.2, g.s_ball + g.D - 0.9
            if family == 'direct':
                _level_layout(g, 2)
            elif family == 'near_vehicle':
                side = g.rng.choice([-1, 1])
                g.try_add(lambda: g.make(g.s0 - g.x_b + g.u(-0.1, 0.3), side * g.u(0.36, 0.45), size=(0.07, 0.12)),
                          excl_car=0.06, excl_ball=0.15)
                g.try_add(lambda: g.make(g.s_ball + g.u(0.6, 1.0), -side * g.u(0.25, 0.40), size=(0.07, 0.12)),
                          excl_car=0.06, excl_ball=0.15)
                _level_layout(g, 1)
            elif family == 'near_ball':
                g.try_add(lambda: g.make(g.s_ball + g.u(0.45, 0.8), g.u(-0.12, 0.12), size=(0.08, 0.15)), excl_ball=0.2)
                _level_layout(g, 1)
            elif family == 'between':
                g.try_add(lambda: g.make(g.s0 + g.u(0.9, 1.3), g.u(-0.1, 0.1), size=(0.08, 0.14)), excl_car=0.12, excl_ball=0.25)
            elif family == 'narrow':
                _level_layout(g, 3)
                for _ in range(2):                                         # wall-attached boxes narrowing the corridor
                    def wall_box():
                        s = g.u(s_a, s_b)
                        side = g.rng.choice([-1, 1])
                        room = g.lateral_room(s, 0.0, side)
                        o = g.make(s, 0.0, kind='box', size=(0.15, 0.25), yaw_rand=False)
                        c = g.path.to_world(s, side * (room - o.hy + 0.05))
                        o.x, o.y = float(c[0]), float(c[1])
                        return o
                    g.try_add(wall_box, excl_obs=0.4)
            elif family == 'near_target':
                for _ in range(2):
                    g.try_add(lambda: g.make(g.target_s - g.u(0.7, 1.6), g.u(-0.35, 0.35), size=(0.08, 0.14)),
                              excl_target=0.12, excl_obs=0.25)
                g.try_add(lambda: g.make(g.target_s + g.u(0.0, 0.3), g.rng.choice([-1, 1]) * g.u(0.55, 0.7), size=(0.08, 0.12)),
                          excl_target=0.12)
            elif family == 'sudden':
                _level_layout(g, 2)
                osense['reveal_range'] = g.u(1.2, 1.8)
            elif family == 'approach_angle':
                _level_layout(g, 1)
            elif family == 'separation':
                _level_layout(g, 2)
                disturb = [[g.u(4.0, 10.0), g.u(0.6, 1.2), g.u(-0.3, 0.3)], [g.u(14.0, 22.0), g.u(-0.6, 0.6), g.u(-0.6, 0.6)]]
            elif family == 'dynamic':
                for k in range(2):
                    s = s_a + 1.0 + k * (s_b - s_a - 2.0) / 2 + g.u(0.0, 1.0)
                    g.try_add(lambda s=s: _add_crossing(g, s, g.u(0.15, 0.35)), tries=10, excl_obs=0.2)
                _level_layout(g, 1)
            elif family == 'blocked':
                # a barrier across the corridor; lengthened until nothing (not even a detour through a junction) gets past
                s = g.u(s_a + 2.0, s_b - 1.0)
                left, right = g.lateral_room(s, 0.0, +1), g.lateral_room(s, 0.0, -1)
                hy = (left + right) / 2 + 0.05
                c = g.path.to_world(s, (left - right) / 2)
                for _ in range(8):
                    box = Obstacle('box', float(c[0]), float(c[1]), hx=0.15, hy=hy, yaw=float(g.path.at(s)[1]))
                    chk = check_feasibility(g.walls, g.path, [box], g.ball, g.target, g.s_ball, g.target_s, reach=4.0)
                    if chk['bottleneck'] < 0.05:
                        break
                    hy += 0.25
                g.obs.append(box)
            else:
                raise ValueError('unknown family %s' % family)
        feas = _feasibility(g)
        if feas['feasible'] or family == 'blocked':
            break
    feas['redraws'] = attempt
    D = g.D
    name = '%s_%s_s%d' % (map_name, fam, seed)
    return Scenario(name=name, level=level, family=fam, seed=seed, map=map_name, path_file=MAPS[map_name]['path'],
                    start_s=float(g.s0 % g.path.length), target_s=float(g.target_s), target_xy=[float(v) for v in g.target],
                    target_radius=g.target_r, car_pose=[float(v) for v in g.car], ball_xy=[float(v) for v in g.ball], ball_v=ball_v,
                    obstacles=[o.to_dict() for o in g.obs], disturb=disturb, sensing=sensing, obstacle_sensing=osense,
                    t_max=float(round(15.0 + 5.0 * D, 1)), feasible=feas['feasible'], feasibility=feas)


def suite(levels=LEVELS, families=(), seeds=range(10), map_name='levine2nd', family_seeds=None):
    """List of scenarios: every level x seed, then every family x family_seed."""
    out = [generate(lv, s, map_name) for lv in levels for s in seeds]
    for fam in families:
        out += [generate(0, s, map_name, family=fam) for s in (family_seeds if family_seeds is not None else seeds)]
    return out
