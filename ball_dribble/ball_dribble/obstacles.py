"""Obstacles for the ball-pushing car: geometry, motion, signed distance, contact and collision checks (ROS-free).

An obstacle is a circle or an oriented box, static or moving.  A moving obstacle either drifts at constant velocity or
patrols back and forth (it reverses every `t_span` seconds).  Everything here works in the world frame of the map.

`World` combines the map's wall field with obstacles behind the same `dist(x, y)` / `grad(x, y)` interface as `track.Track`
and `mapwalls.MapWalls`, so the existing ball physics (`physics.ball_step`), camera occlusion (`physics.Camera.sense`),
wall clearance (`physics.wall_clearance`) and the approach planner (`BallPusher._plan_stage`) see obstacles without changes.

The car's footprint is the body rectangle plus the scoop (`physics.footprint_points`); `footprint_discs` covers the same
outline with a few discs for the MPC's clearance constraints.
"""
import math
from dataclasses import asdict, dataclass

import numpy as np

from .physics import BODY_FRONT, BODY_REAR, HALF_WIDTH, car_to_world


@dataclass
class Obstacle:
    kind: str = 'circle'      # 'circle' or 'box'
    x: float = 0.0            # centre at t = 0 [m]
    y: float = 0.0
    radius: float = 0.15      # circle radius [m]
    hx: float = 0.15          # box half length along its own x [m]
    hy: float = 0.15          # box half width [m]
    yaw: float = 0.0          # box orientation [rad]
    vx: float = 0.0           # velocity [m/s] (0 = static)
    vy: float = 0.0
    t_span: float = 0.0       # > 0: reverse direction every t_span seconds (patrol); 0: constant velocity forever
    t0: float = 0.0           # motion starts at this time (before it, the obstacle stands still)

    def __post_init__(self):
        if self.kind not in ('circle', 'box'):
            raise ValueError("obstacle kind must be 'circle' or 'box'")
        if (self.radius if self.kind == 'circle' else min(self.hx, self.hy)) <= 0:
            raise ValueError('obstacle size must be positive')

    # ---- motion ----
    @property
    def dynamic(self):
        return self.vx != 0.0 or self.vy != 0.0

    def _phase(self, t):
        """Distance travelled along (vx, vy), in seconds of motion, and the current direction (+1 / -1)."""
        tau = max(0.0, t - self.t0)
        if self.t_span <= 0.0:
            return tau, 1.0
        period = 2.0 * self.t_span
        ph = tau % period
        return (ph, 1.0) if ph < self.t_span else (period - ph, -1.0)

    def center(self, t=0.0):
        a, _ = self._phase(t)
        return np.array([self.x + self.vx * a, self.y + self.vy * a])

    def velocity(self, t=0.0):
        if not self.dynamic or t < self.t0:
            return np.zeros(2)
        _, d = self._phase(t)
        return d * np.array([self.vx, self.vy])

    # ---- geometry ----
    @property
    def bound_radius(self):
        """Radius of the smallest circle around the centre that contains the obstacle."""
        return self.radius if self.kind == 'circle' else math.hypot(self.hx, self.hy)

    def sdf(self, x, y, t=0.0):
        """Signed distance from (x, y) to the obstacle surface [m]: negative inside."""
        c = self.center(t)
        dx, dy = np.asarray(x, float) - c[0], np.asarray(y, float) - c[1]
        if self.kind == 'circle':
            return np.hypot(dx, dy) - self.radius
        cs, sn = math.cos(self.yaw), math.sin(self.yaw)
        lx, ly = np.abs(cs * dx + sn * dy) - self.hx, np.abs(-sn * dx + cs * dy) - self.hy
        outside = np.hypot(np.maximum(lx, 0.0), np.maximum(ly, 0.0))
        return outside + np.minimum(np.maximum(lx, ly), 0.0)

    def sdf_grad(self, x, y, t=0.0):
        """Gradient of sdf (unit vector pointing away from the obstacle) at scalar (x, y)."""
        c = self.center(t)
        dx, dy = float(x) - c[0], float(y) - c[1]
        if self.kind == 'circle':
            d = math.hypot(dx, dy)
            return np.array([dx / d, dy / d]) if d > 1e-9 else np.array([1.0, 0.0])
        cs, sn = math.cos(self.yaw), math.sin(self.yaw)
        lx, ly = cs * dx + sn * dy, -sn * dx + cs * dy
        qx, qy = abs(lx) - self.hx, abs(ly) - self.hy
        if qx > 0 or qy > 0:                                   # outside: towards the nearest point of the box
            gx, gy = math.copysign(max(qx, 0.0), lx), math.copysign(max(qy, 0.0), ly)
        elif qx > qy:                                          # inside: towards the nearest face
            gx, gy = math.copysign(1.0, lx), 0.0
        else:
            gx, gy = 0.0, math.copysign(1.0, ly)
        n = math.hypot(gx, gy)
        gx, gy = gx / n, gy / n
        return np.array([cs * gx - sn * gy, sn * gx + cs * gy])

    def centers(self, ts):
        """Centres (M, 2) at the times ts (M,) — vectorised center()."""
        ts = np.asarray(ts, float)
        if not self.dynamic:
            return np.tile([self.x, self.y], (len(ts), 1))
        tau = np.maximum(0.0, ts - self.t0)
        if self.t_span > 0.0:
            ph = tau % (2.0 * self.t_span)
            tau = np.where(ph < self.t_span, ph, 2.0 * self.t_span - ph)
        return np.column_stack([self.x + self.vx * tau, self.y + self.vy * tau])

    def sdf_grad_vec(self, x, y, ts):
        """Signed distance and its gradient at points (x, y) (M,), each at its own time ts (M,).  Returns (d, gx, gy)."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        c = self.centers(np.broadcast_to(np.asarray(ts, float), x.shape))
        dx, dy = x - c[:, 0], y - c[:, 1]
        if self.kind == 'circle':
            r = np.hypot(dx, dy)
            safe = np.maximum(r, 1e-9)
            return r - self.radius, np.where(r > 1e-9, dx / safe, 1.0), np.where(r > 1e-9, dy / safe, 0.0)
        cs, sn = math.cos(self.yaw), math.sin(self.yaw)
        lx, ly = cs * dx + sn * dy, -sn * dx + cs * dy
        qx, qy = np.abs(lx) - self.hx, np.abs(ly) - self.hy
        out_x, out_y = np.maximum(qx, 0.0), np.maximum(qy, 0.0)
        outside = (qx > 0) | (qy > 0)
        d = np.hypot(out_x, out_y) + np.minimum(np.maximum(qx, qy), 0.0)
        gx = np.where(outside, np.sign(lx) * out_x, np.where(qx > qy, np.sign(lx), 0.0))
        gy = np.where(outside, np.sign(ly) * out_y, np.where(qx > qy, 0.0, np.sign(ly)))
        n = np.maximum(np.hypot(gx, gy), 1e-12)
        gx, gy = gx / n, gy / n
        return d, cs * gx - sn * gy, sn * gx + cs * gy

    def corners(self, t=0.0):
        """Outline for plotting: box corners or a 24-gon for a circle."""
        c = self.center(t)
        if self.kind == 'circle':
            a = np.linspace(0, 2 * math.pi, 25)
            return np.column_stack([c[0] + self.radius * np.cos(a), c[1] + self.radius * np.sin(a)])
        loc = np.array([[self.hx, self.hy], [-self.hx, self.hy], [-self.hx, -self.hy], [self.hx, -self.hy], [self.hx, self.hy]])
        return car_to_world((c[0], c[1], self.yaw), loc)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        return cls(**{k: v for k, v in d.items() if k in cls.__dataclass_fields__})


class ObstacleSet:
    """A list of obstacles with vectorised queries."""

    def __init__(self, obstacles=()):
        self.obs = [o if isinstance(o, Obstacle) else Obstacle.from_dict(o) for o in obstacles]

    def __len__(self):
        return len(self.obs)

    def __iter__(self):
        return iter(self.obs)

    def sdf(self, x, y, t=0.0):
        x = np.asarray(x, float)
        out = np.full(x.shape, np.inf)
        for o in self.obs:
            out = np.minimum(out, o.sdf(x, y, t))
        return out

    def nearest(self, x, y, t=0.0):
        """(index, signed distance) of the closest obstacle to the scalar point (x, y), or (-1, inf)."""
        best, bd = -1, math.inf
        for i, o in enumerate(self.obs):
            d = float(o.sdf(x, y, t))
            if d < bd:
                best, bd = i, d
        return best, bd

    def to_list(self):
        return [o.to_dict() for o in self.obs]


class World:
    """Map walls plus obstacles at a given time, with the wall-field interface (dist / grad) of track.Track."""

    def __init__(self, walls, obstacles=(), t=0.0):
        self.walls = walls
        self.obstacles = obstacles if isinstance(obstacles, ObstacleSet) else ObstacleSet(obstacles)
        self.t = t

    def set_time(self, t):
        self.t = t
        return self

    def dist(self, x, y):
        d = self.walls.dist(x, y) if self.walls is not None else np.full(np.shape(x), np.inf)
        if len(self.obstacles):
            d = np.minimum(d, np.maximum(self.obstacles.sdf(x, y, self.t), 0.0))
        return d

    def sdist(self, x, y):
        """Signed distance (negative inside a wall or an obstacle)."""
        d = self.walls.sdist(x, y) if self.walls is not None else np.full(np.shape(x), np.inf)
        if len(self.obstacles):
            d = np.minimum(d, self.obstacles.sdf(x, y, self.t))
        return d

    def grad(self, x, y, h=0.02):
        gx = (self.dist(x + h, y) - self.dist(x - h, y)) / (2 * h)
        gy = (self.dist(x, y + h) - self.dist(x, y - h)) / (2 * h)
        return gx, gy


# ---------------------------------------------------------------------------------------------
# Contact of the ball with (possibly moving) obstacles
# ---------------------------------------------------------------------------------------------
def ball_obstacle_contact(p, v, prm, obstacles, t):
    """Push the ball (centre p, velocity v, BallParams prm) out of every obstacle and reflect its velocity relative to the
    obstacle's surface velocity.  Returns (p, v, touching, impact_speed)."""
    touching, impact = False, 0.0
    for o in obstacles:
        d = float(o.sdf(p[0], p[1], t))
        if d < prm.radius + 0.004:
            touching = True
        if d < prm.radius:
            n = o.sdf_grad(p[0], p[1], t)
            p = p + n * (prm.radius - d)
            vo = o.velocity(t)
            vrel = float(np.dot(v - vo, n))
            if vrel < 0.0:
                impact = max(impact, -vrel)
                e = prm.e_wall if -vrel > prm.e_speed else 0.0
                v = v - (1.0 + e) * vrel * n
    return p, v, touching, impact


# ---------------------------------------------------------------------------------------------
# Car footprint
# ---------------------------------------------------------------------------------------------
def body_polygon():
    """Car body rectangle in the car frame (closed)."""
    return np.array([[BODY_REAR, -HALF_WIDTH], [BODY_FRONT, -HALF_WIDTH], [BODY_FRONT, HALF_WIDTH], [BODY_REAR, HALF_WIDTH],
                     [BODY_REAR, -HALF_WIDTH]])


def footprint_discs(scoop, n_body=4):
    """Discs covering the car: n_body equal discs over the body rectangle plus one disc around the scoop.

    Returns (x offsets ahead of the rear axle, radii).  Every point of the body rectangle and of the scoop polyline is inside
    a disc; the discs overshoot the true half width by ~1.6 cm (body 0.155 -> 0.171 m with 4 discs)."""
    half = (BODY_FRONT - BODY_REAR) / (2 * n_body)
    xs = list(BODY_REAR + half + 2 * half * np.arange(n_body))
    rs = [math.sqrt(half * half + HALF_WIDTH * HALF_WIDTH)] * n_body
    sx0, sx1 = float(scoop[:, 0].min()), float(scoop[:, 0].max())
    if sx1 > BODY_FRONT:
        pts = np.vstack([np.linspace(a, b, 11) for a, b in zip(scoop[:-1], scoop[1:])])
        best = None
        for cx in np.linspace(sx0, sx1, 81):                     # smallest disc centred on the axis that holds the scoop
            r = float(np.max(np.hypot(pts[:, 0] - cx, pts[:, 1])))
            if best is None or r < best[1]:
                best = (float(cx), r)
        xs.append(best[0])
        rs.append(best[1])
    return np.array(xs), np.array(rs)


def _inside_polygon(px, py, poly):
    """Even-odd point-in-polygon for a closed polygon (last point = first)."""
    inside = False
    for (x0, y0), (x1, y1) in zip(poly[:-1], poly[1:]):
        if (y0 > py) != (y1 > py) and px < x0 + (py - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside


def obstacle_clearance(pose, foot_pts, obstacles, t):
    """Smallest signed distance between the car outline (sampled points, car frame) and any obstacle.  An obstacle whose centre
    is inside the body rectangle counts as a collision even if no outline point is inside it.  Approximate (misses up to
    ~1 cm at box corners between samples); use exact_clearance for collision counting."""
    if not len(obstacles):
        return math.inf
    w = car_to_world(pose, foot_pts)
    d = float(np.min(obstacles.sdf(w[:, 0], w[:, 1], t)))
    if d > 0.0:
        body = car_to_world(pose, body_polygon())
        for o in obstacles:
            c = o.center(t)
            if _inside_polygon(c[0], c[1], body):
                return -o.bound_radius
    return d


def car_outline(scoop):
    """Car-frame segments (K, 2, 2) of the body rectangle and the scoop polyline: the exact collision outline."""
    body = body_polygon()
    segs = [np.stack([a, b]) for a, b in zip(body[:-1], body[1:])] + [np.stack([a, b]) for a, b in zip(scoop[:-1], scoop[1:])]
    return np.array(segs)


def _point_seg_dist(P, A, B):
    """Distances (len(P), len(A)) from points P (N,2) to segments A->B (M,2)."""
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    AP = P[:, None, :] - A[None, :, :]
    u = np.clip((AP * AB[None]).sum(2) / L2[None], 0.0, 1.0)
    Q = A[None] + u[..., None] * AB[None]
    return np.hypot(*(P[:, None, :] - Q).transpose(2, 0, 1))


def _segments_cross(A, B, C, D):
    """True if any segment A->B (M,2) properly intersects any segment C->D (K,2)."""
    def orient(p, q, r):
        return (q[..., 0] - p[..., 0]) * (r[..., 1] - p[..., 1]) - (q[..., 1] - p[..., 1]) * (r[..., 0] - p[..., 0])
    A, B, C, D = A[:, None], B[:, None], C[None], D[None]
    o1, o2, o3, o4 = orient(A, B, C), orient(A, B, D), orient(C, D, A), orient(C, D, B)
    return bool(np.any((o1 * o2 < 0) & (o3 * o4 < 0)))


def exact_clearance(pose, outline, obstacles, t):
    """Exact smallest distance between the car outline (car_outline segments) and any obstacle; negative = collision.

    Circles: centre to every outline segment minus the radius.  Boxes: the minimum distance between two polygonal chains is
    attained at a vertex of one of them, so check outline vertices against the box and box corners against the outline,
    plus a segment-crossing test (a thin scoop wall can cut a box corner without any vertex inside).  An obstacle centre
    inside the body rectangle is a collision.  The returned value is exact when positive; when negative it is a
    penetration indicator, not a depth."""
    if not len(obstacles):
        return math.inf
    c, s = math.cos(pose[2]), math.sin(pose[2])
    R = np.array([[c, -s], [s, c]])
    W = outline @ R.T + np.array(pose[:2])
    A, B = W[:, 0], W[:, 1]
    verts = np.vstack([A, B[-1:]])
    body = car_to_world(pose, body_polygon())
    best = math.inf
    for o in obstacles:
        cen = o.center(t)
        if o.kind == 'circle':
            d = float(_point_seg_dist(cen[None], A, B).min()) - o.radius
        else:
            corners = o.corners(t)
            d_v = float(np.min(o.sdf(verts[:, 0], verts[:, 1], t)))
            d_c = float(_point_seg_dist(corners[:-1], A, B).min())
            d = min(d_v, d_c)
            if d > 0 and (_segments_cross(A, B, corners[:-1], corners[1:]) or
                          any(_inside_polygon(q[0], q[1], body) for q in corners[:-1])):
                d = -1e-3
        if _inside_polygon(cen[0], cen[1], body):
            d = min(d, -1e-3)
        best = min(best, d)
    return best
