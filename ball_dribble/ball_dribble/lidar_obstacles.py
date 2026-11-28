"""Obstacle detection from a 2D LiDAR scan against the known map (ROS-free; used by lidar_obstacle_node.py and by the
offline simulator through episode.run(perception='lidar')).

Idea: everything the LiDAR sees that is not a mapped wall is an obstacle.
  1. scan -> map-frame points with the localisation pose (LiDAR pose = particle-filter pose);
  2. drop points within `wall_reject` of a mapped wall (pose error, map resolution), beyond `max_range`, on the ball
     (around its estimate) or on the car itself;
  3. split the remaining points into clusters at range jumps / gaps larger than `cluster_gap`;
  4. each cluster of >= `min_points` and at most `max_size` across -> a circle: the points lie on the near side of the
     object, so the centre is pushed away from the LiDAR by the estimated radius;
  5. tracks: a detection is associated with the nearest track within `merge_dist`; a track is reported once confirmed
     (`confirm` hits) and kept while it is not seen (static obstacles stay known behind the car, as with the old
     "perception" model), but dropped after `forget` scans in which it should have been visible and was not (an obstacle
     that was moved).
The output is a list of obstacles.Obstacle circles (static), i.e. exactly what BallPusher.set_obstacles takes.

simulate_scan() ray-casts a scan against the wall distance field and the true obstacles (sphere tracing), for testing.
"""
import math
from dataclasses import dataclass

import numpy as np

from .obstacles import Obstacle


@dataclass
class LidarParams:
    n_beams: int = 1081
    fov: float = math.radians(270.0)
    range_min: float = 0.06
    range_max: float = 10.0
    noise: float = 0.01            # range noise (1 sigma) [m]
    x_offset: float = 0.27         # LiDAR ahead of the rear axle [m] (lidar_offset_x of ball_push_node)
    rate: float = 40.0             # scans per second


@dataclass
class DetectorParams:
    wall_reject: float = 0.12      # points closer than this to a mapped wall are wall [m]
    max_range: float = 8.0         # ignore points farther than this [m] (look-ahead at speed; the LiDAR reaches ~10 m)
    cluster_gap: float = 0.12      # neighbouring points farther apart than this start a new cluster [m]
    min_points: int = 3
    max_size: float = 0.8          # clusters larger than this across are not obstacles (unmapped wall, person, ...) [m]
    min_radius: float = 0.05
    radius_pad: float = 0.03       # added to the estimated radius [m]
    radius_scale: float = 1.15     # visible extent / 2 x this = radius (the far side of the object is not seen)
    ball_exclude: float = 0.15     # points within this of the ball estimate are the ball [m]
    car_exclude: float = 0.35      # points within this of the LiDAR are the car itself (scoop, ball in it) [m]
    merge_dist: float = 0.30       # detection-to-track association distance [m]
    confirm: int = 3               # hits before a track is reported
    max_points: int = 600          # points kept per track for the enclosing-circle fit
    views_trust: int = 1000000     # after this many hits the multi-view enclosing circle is used alone (less inflated,
                                   # but up to ~6-9 cm of a box can stick out; off by default)
    unseen_pad: float = 0.02       # extra radius for the part of the object no viewpoint has seen [m]
    forget: int = 15               # scans in which a confirmed track should have been seen but was not -> dropped


def scan_angles(prm):
    return -prm.fov / 2 + prm.fov * np.arange(prm.n_beams) / (prm.n_beams - 1)


def simulate_scan(lidar_pose, walls, obstacles, t=0.0, prm=None, rng=None, eps=0.005, iters=80):
    """Ranges of a 2D scan from lidar_pose (x, y, yaw) against the wall field (dist) and the obstacles (sdf)."""
    prm = prm or LidarParams()
    ang = lidar_pose[2] + scan_angles(prm)
    dx, dy = np.cos(ang), np.sin(ang)
    r = np.full(prm.n_beams, prm.range_min)
    done = np.zeros(prm.n_beams, bool)
    for _ in range(iters):
        x, y = lidar_pose[0] + r * dx, lidar_pose[1] + r * dy
        d = walls.dist(x, y)
        for o in obstacles:
            d = np.minimum(d, o.sdf(x, y, t))
        hit = d < eps
        done |= hit | (r >= prm.range_max)
        if done.all():
            break
        r = np.where(done, r, r + np.maximum(d, eps))
    r = np.minimum(r, prm.range_max)
    if rng is not None and prm.noise > 0:
        r = r + rng.normal(0.0, prm.noise, r.shape)
    return r


class LidarObstacleDetector:
    def __init__(self, walls, prm=None, lidar=None):
        self.walls, self.p, self.lidar = walls, prm or DetectorParams(), lidar or LidarParams()
        self.tracks = []                       # dict(id, c, r, hits, misses, pts, ...)
        self._next_id = 0

    def detect(self, ranges, angles, lidar_pose, ball_xy=None):
        """Detections (centre, radius) of one scan."""
        p = self.p
        ranges, angles = np.asarray(ranges, float), np.asarray(angles, float)
        ok = np.isfinite(ranges) & (ranges > self.lidar.range_min) & (ranges < min(p.max_range, self.lidar.range_max - 0.05))
        ok &= ranges > p.car_exclude
        a = lidar_pose[2] + angles
        x, y = lidar_pose[0] + ranges * np.cos(a), lidar_pose[1] + ranges * np.sin(a)
        idx = np.flatnonzero(ok)
        if len(idx):
            wd = self.walls.dist(x[idx], y[idx])
            keep = wd > p.wall_reject
            if ball_xy is not None:
                keep &= np.hypot(x[idx] - ball_xy[0], y[idx] - ball_xy[1]) > p.ball_exclude
            idx = idx[keep]
        dets = []
        if len(idx) == 0:
            return dets
        pts = np.column_stack([x[idx], y[idx]])
        # clusters: consecutive beams (by index) with neighbouring points closer than cluster_gap
        breaks = np.flatnonzero((np.diff(idx) > 2) | (np.hypot(*np.diff(pts, axis=0).T) > p.cluster_gap)) + 1
        for c in np.split(np.arange(len(idx)), breaks):
            if len(c) < p.min_points:
                continue
            q = pts[c]
            span = float(np.max(np.hypot(*(q[:, None, :] - q[None, :, :]).transpose(2, 0, 1))))
            if span > p.max_size:
                continue
            # a box seen from one side shows less than its diagonal: inflate (radius_scale) to stay conservative
            rad = max(p.min_radius, p.radius_scale * span / 2) + p.radius_pad
            m = q.mean(axis=0)
            away = m - np.asarray(lidar_pose[:2], float)
            away /= max(float(np.hypot(*away)), 1e-6)
            dets.append((m + away * (rad - p.radius_pad) * 0.8, rad, q))
        return dets

    def update(self, ranges, angles, lidar_pose, ball_xy=None):
        """One scan -> list of confirmed static obstacles (Obstacle circles, map frame)."""
        p = self.p
        dets = self.detect(ranges, angles, lidar_pose, ball_xy)
        used = set()
        for c, r, q in dets:
            best, bd = None, p.merge_dist
            for i, tr in enumerate(self.tracks):
                d = float(np.hypot(*(tr['c'] - c)))
                if d < max(bd, tr['r'] + r):                     # several fragments of one object may join one track
                    if best is None or d < bd:
                        best, bd = i, d
            if best is None:
                self.tracks.append(dict(id=self._next_id, c=np.array(c, float), r=float(r), c1=np.array(c, float), r1=float(r),
                                        hits=1, misses=0, pts=np.array(q, float)))
                self._next_id += 1
                used.add(len(self.tracks) - 1)
            else:
                tr = self.tracks[best]
                n = min(tr['hits'], 20)
                tr['c1'] = (tr['c1'] * n + c) / (n + 1)                # single-scan estimate (near side pushed back)
                tr['r1'] = max(tr['r1'], r) if tr['hits'] < p.confirm else max(0.9 * tr['r1'] + 0.1 * r, r)
                tr['pts'] = np.vstack([tr['pts'], q])[-p.max_points:]
                tr['hits'] += 1
                tr['misses'] = 0
                self._fit(tr)
                used.add(best)
        # a confirmed track that should be visible (in range and field of view, not hidden behind a nearer return) but
        # was not detected counts a miss
        ang_all = np.asarray(angles, float)
        for i, tr in enumerate(self.tracks):
            if i in used:
                continue
            rel = tr['c'] - np.asarray(lidar_pose[:2], float)
            dist = float(np.hypot(*rel))
            if dist > p.max_range - 0.3 or dist < p.car_exclude + tr['r']:
                continue
            b = math.atan2(rel[1], rel[0]) - lidar_pose[2]
            b = (b + math.pi) % (2 * math.pi) - math.pi
            if abs(b) > self.lidar.fov / 2 - 0.05:
                continue
            k = int(np.argmin(np.abs(ang_all - b)))
            if np.isfinite(ranges[k]) and ranges[k] < dist - tr['r'] - 0.15:
                continue                                         # occluded by something nearer
            tr['misses'] += 1
        self.tracks = [tr for tr in self.tracks if not (tr['misses'] >= p.forget or (tr['hits'] < p.confirm and tr['misses'] >= 3))]
        self._merge()
        return self.obstacles()

    def _fit(self, tr):
        """Circle of a track: the smallest circle enclosing the points seen from all viewpoints so far (Badoiu-Clarkson),
        unioned with the single-scan estimate (whose centre is pushed behind the visible surface)."""
        P = tr['pts'][::max(1, len(tr['pts']) // 120)]
        c = P.mean(axis=0)
        for i in range(60):
            far = P[int(np.argmax(np.hypot(*(P - c).T)))]
            c = c + (far - c) / (i + 2)
        r = float(np.max(np.hypot(*(P - c).T))) + self.p.radius_pad
        if tr['hits'] >= self.p.views_trust:                     # seen from enough viewpoints: the enclosing fit alone
            tr['c'], tr['r'] = c, r + self.p.unseen_pad
            return
        # union of the two circles
        d = float(np.hypot(*(tr['c1'] - c)))
        if d + tr['r1'] <= r:
            tr['c'], tr['r'] = c, r
        elif d + r <= tr['r1']:
            tr['c'], tr['r'] = tr['c1'].copy(), tr['r1']
        else:
            u = (tr['c1'] - c) / max(d, 1e-6)
            lo, hi = -r, d + tr['r1']
            tr['c'], tr['r'] = c + u * (lo + hi) / 2, (hi - lo) / 2

    def _merge(self):
        """Merge tracks whose circles overlap (two fragments of one object): the merged circle covers both."""
        merged = True
        while merged:
            merged = False
            for i in range(len(self.tracks)):
                for j in range(i + 1, len(self.tracks)):
                    a, b = self.tracks[i], self.tracks[j]
                    d = float(np.hypot(*(a['c'] - b['c'])))
                    if d < a['r'] + b['r'] - 0.02:
                        u = (b['c'] - a['c']) / max(d, 1e-6)
                        lo = min(-a['r'], d - b['r'])
                        hi = max(a['r'], d + b['r'])
                        a['c'] = a['c'] + u * (lo + hi) / 2
                        a['r'] = (hi - lo) / 2
                        a['hits'] = max(a['hits'], b['hits'])
                        a['pts'] = np.vstack([a['pts'], b['pts']])[-self.p.max_points:]
                        a['c1'], a['r1'] = a['c'].copy(), a['r']
                        a['misses'] = min(a['misses'], b['misses'])
                        del self.tracks[j]
                        merged = True
                        break
                if merged:
                    break

    def obstacles(self):
        return [o for _, o in self.obstacles_with_ids()]

    def obstacles_with_ids(self):
        """[(stable track id, Obstacle)] of the confirmed tracks (stable ids: a consumer estimating velocities from
        successive messages, like ros_obstacles.ObstacleTracker, must not see a renumbered static obstacle move)."""
        return [(tr['id'], Obstacle('circle', float(tr['c'][0]), float(tr['c'][1]), radius=float(tr['r'])))
                for tr in self.tracks if tr['hits'] >= self.p.confirm]


class SimLidarPerception:
    """Drop-in for episode.ObstaclePerception: simulated scans of the true world -> LidarObstacleDetector."""

    def __init__(self, obstacles, walls, seed=0, lidar=None, det=None, **_ignored):
        self.obs, self.walls = list(obstacles), walls
        self.lidar = lidar or LidarParams()
        self.det = LidarObstacleDetector(walls, det, self.lidar)
        self.rng = np.random.default_rng(seed)
        self.angles = scan_angles(self.lidar)
        self.next_t = -1.0
        self.last = []

    def perceive(self, pose, t, ball_xy=None, pose_est=None):
        """pose: true car pose (rear axle) for the ray casting; pose_est: the localisation estimate the detector uses to
        put the points in the map (default: the true pose).  The ball is not in the scan (LiDAR plane above a 6.6 cm
        ball); obstacles are assumed tall enough to cross the LiDAR plane."""
        if t + 1e-9 >= self.next_t:
            self.next_t = t + 1.0 / self.lidar.rate

            def lidar_pose(q):
                return (q[0] + self.lidar.x_offset * math.cos(q[2]), q[1] + self.lidar.x_offset * math.sin(q[2]), q[2])
            ranges = simulate_scan(lidar_pose(pose), self.walls, self.obs, t, self.lidar, self.rng)
            self.last = self.det.update(ranges, self.angles, lidar_pose(pose_est if pose_est is not None else pose), ball_xy)
        return self.last
