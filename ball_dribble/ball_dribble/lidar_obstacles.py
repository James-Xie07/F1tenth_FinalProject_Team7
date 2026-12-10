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
    # --- free-space clearing (0 = off): the scan SEES THROUGH a remembered obstacle -> it is gone (moved, a person who
    # walked on, a phantom).  Positive evidence, unlike `forget` (only "not detected", which any detection associated
    # with the track resets).  Beams aimed at the core of the track's circle (clear_core x radius) that return from
    # beyond its far side (+ clear_margin), or not at all, in clear_frac of those beams for clear_scans scans in a row.
    clear_scans: int = 0
    clear_core: float = 0.6
    clear_margin: float = 0.15
    clear_frac: float = 0.8
    stale_time: float = 0.0        # a track not detected for this long [s] and farther than stale_dist from the LiDAR is
    stale_dist: float = 2.0        # dropped (0 = off): out of view (behind the car) it can never be cleared otherwise
    # --- real-car robustness (0 = off; the real-car values are in config/ball.yaml; see REAL_CAR_GUIDE "LiDAR obstacles")
    wall_reject_per_m: float = 0.0  # wall_reject grows by this per metre of range (pose yaw error / scan-pose timing:
                                    # 0.02 rad of yaw error moves a wall point 10 cm at 5 m) [m/m]
    min_width: float = 0.0         # clusters narrower than this ACROSS the beam are ignored [m]: the 6.7 cm ball (and
                                   # other small things the scan clips) is never an obstacle; across-beam width does not
                                   # depend on the range noise
    ball_track_clear: float = 0.0  # a track no larger than ball_track_rmax whose CENTRE is within this of the ball
                                   # estimate is the ball: dropped [m] (ball-sized only: a real obstacle the ball touches
                                   # must stay)
    ball_track_rmax: float = 0.11
    max_track_radius: float = 0.0  # a track whose circle grows beyond this radius is a moving thing (a person, the
                                   # ball being pushed) or a smeared wall, not a static obstacle: dropped [m]
    move_tol: float = 0.0          # a track whose single-scan centre moves farther than this from where it was first
                                   # confirmed is moving: dropped [m].  OFF on the car: a static box seen from changing
                                   # viewpoints shifts its single-scan centre by ~0.3 m and was dropped (E28: collision);
                                   # moving things are caught by max_track_radius instead
    moving_zone_scans: int = 40    # a track dropped as moving / large (or seen through right after a hit) leaves a "moving
                                   # zone" (0.5 m) for this many scans: new tracks there are born moving and dropped.  0 = no
                                   # zones.  OFF on the car (EXPERIMENT_LOG E40): every track born in a zone was dropped and
                                   # renewed the zone, so a static chair / backpack stayed invisible for seconds
    shadow_fill: float = 0.0       # > 0: a cluster bordering a nearer return (the held ball's shadow straight ahead) is
                                   # extended this far [m] behind it, so its circle covers the hidden side (E41, sim)
    large_reseed: bool = False     # a confirmed track whose circle grows beyond max_track_radius restarts from its latest
                                   # detection (stays reported) instead of being dropped, and tracks are not merged into a
                                   # circle larger than max_track_radius.  ON on the car (E40): chairs seen from new
                                   # viewpoints (and with pose drift) grew past 0.5 m right beside the car and vanished


# Real-car detector settings (config/ball.yaml, lidar_obstacle_node; `benchmark --lidar-det car`).  After the first
# real-car test with the LiDAR in the loop (owner, 2026-12-01: the car swerved away from the ball and stalled; the
# /lidar_obstacles log showed obstacles on an empty track): the ball is never an obstacle (min_width, ball_track_clear,
# a wider ball_exclude), people / the pushed ball are not static (move_tol, max_track_radius), wall points with pose
# error stay walls at long range (wall_reject_per_m). confirm stays 3: 5 confirmed obstacles too late (E28); move_tol off (E28).
# Free-space clearing (clear_scans 3) and stale_time 20 s added 2026-12-04 (bag lidar_dbg_1203_1648: a track the scan
# saw through in 26 of 30 scans stayed reported ~2 s; obstacles behind the car were never re-checked).
# 2026-12-09 evening (bags lidar_dbg_1209_20xx/21xx, E40): obstacles vanished as the car came close -> no moving zones,
# oversized tracks restart from their latest detection.
CAR_DETECTOR = dict(wall_reject=0.12, wall_reject_per_m=0.02, min_width=0.10, ball_exclude=0.25, ball_track_clear=0.12,
                    max_track_radius=0.5, move_tol=0.0, confirm=3, clear_scans=3, stale_time=20.0,
                    moving_zone_scans=0, large_reseed=True)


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
        self.narrow_at = []
        st = dict(points=int(len(idx)), nonwall=0, ball_pts=0, wall_resid=math.nan, clusters=0, narrow=0, large=0)
        self.stats = st
        if len(idx):
            wd = self.walls.dist(x[idx], y[idx])
            near = wd[wd < 0.5]
            if len(near) > 20:                                   # how well the scan lies on the map (localisation check)
                st['wall_resid'] = float(np.median(near))
            keep = wd > p.wall_reject + p.wall_reject_per_m * ranges[idx]
            if ball_xy is not None:
                on_ball = np.hypot(x[idx] - ball_xy[0], y[idx] - ball_xy[1]) <= p.ball_exclude
                st['ball_pts'] = int(np.count_nonzero(keep & on_ball))
                keep &= ~on_ball
            idx = idx[keep]
        st['nonwall'] = int(len(idx))
        self.last_points = np.column_stack([x[idx], y[idx]]) if len(idx) else np.zeros((0, 2))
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
            if p.shadow_fill > 0:
                q = self._fill_shadow(q, idx[c], ranges, angles, lidar_pose)
            span = float(np.max(np.hypot(*(q[:, None, :] - q[None, :, :]).transpose(2, 0, 1))))
            st['clusters'] += 1
            if span > p.max_size:
                st['large'] += 1
                continue
            if p.min_width > 0:
                # across-beam width: angular extent x range (+ one beam), insensitive to the range noise
                ia = idx[c]
                width = float((angles[ia[-1]] - angles[ia[0]] + abs(angles[1] - angles[0])) * np.median(ranges[ia]))
                # a narrow cluster next to a NEARER return is the visible edge of a partly hidden object (behind the
                # held ball, which shadows ~14 deg straight ahead when the scan hits it, or behind another obstacle):
                # kept.  Only a free-standing narrow cluster (a ball) is rejected.
                rc = float(np.median(ranges[ia]))
                nb = [j for j in (ia[0] - 1, ia[0] - 2, ia[-1] + 1, ia[-1] + 2) if 0 <= j < len(ranges)]
                occluded = any(np.isfinite(ranges[j]) and ranges[j] < rc - 0.15 for j in nb)
                # ... and a narrow piece of an obstacle already confirmed (its visible part shrinks as the car passes it
                # or the ball shadows it) is kept, or the track would count misses and be forgotten (E29)
                mc = q.mean(axis=0)
                known = any(tr['hits'] >= p.confirm and float(np.hypot(*(tr['c'] - mc))) < tr['r'] + p.merge_dist
                            for tr in self.tracks)
                if width < p.min_width and not occluded and not known:
                    st['narrow'] += 1
                    self.narrow_at = getattr(self, 'narrow_at', [])[-50:] + [(*q.mean(axis=0), width)]
                    continue
            # a box seen from one side shows less than its diagonal: inflate (radius_scale) to stay conservative
            rad = max(p.min_radius, p.radius_scale * span / 2) + p.radius_pad
            m = q.mean(axis=0)
            away = m - np.asarray(lidar_pose[:2], float)
            away /= max(float(np.hypot(*away)), 1e-6)
            dets.append((m + away * (rad - p.radius_pad) * 0.8, rad, q))
        return dets

    def _fill_shadow(self, q, ia, ranges, angles, lidar_pose):
        """A cluster whose end beam borders a nearer return (the held ball shadows ~13 deg straight ahead, or another
        object) may go on behind it: add points at the cluster's edge range on up to shadow_fill metres of the hidden
        beams, so its circle covers that side too (E41).  Returns the points."""
        p = self.p
        da = abs(float(angles[1] - angles[0]))
        extra = []
        for end, step in ((ia[0], -1), (ia[-1], 1)):
            r_e = float(ranges[end])
            nb = [end + step, end + 2 * step]
            if not any(0 <= j < len(ranges) and np.isfinite(ranges[j]) and ranges[j] < r_e - 0.15 for j in nb):
                continue
            for k in range(1, int(math.ceil(p.shadow_fill / max(da * r_e, 1e-3))) + 1):
                j = end + step * k
                if not (0 <= j < len(ranges) and np.isfinite(ranges[j]) and ranges[j] < r_e - 0.15):
                    break                                        # the shadow ends: that beam sees past or onto the object
                a = lidar_pose[2] + angles[end] + step * k * da
                extra.append((lidar_pose[0] + r_e * math.cos(a), lidar_pose[1] + r_e * math.sin(a)))
        return np.vstack([q, np.asarray(extra, float)]) if extra else q

    def update(self, ranges, angles, lidar_pose, ball_xy=None, t=None):
        """One scan -> list of confirmed static obstacles (Obstacle circles, map frame).  t: scan time [s] (default: scans
        counted at the LiDAR rate), used by stale_time."""
        p = self.p
        self._n_scans = getattr(self, '_n_scans', 0) + 1
        t = self._n_scans / max(self.lidar.rate, 1e-3) if t is None else float(t)
        self._t = t
        dets = self.detect(ranges, angles, lidar_pose, ball_xy)
        used = set()
        if not hasattr(self, '_moving_zones'):
            self._moving_zones = []                              # [centre, scans left] of tracks dropped as moving
        self._moving_zones = [[z[0], z[1] - 1] for z in self._moving_zones if z[1] > 1]
        zone_scans = int(p.moving_zone_scans)

        def add_zone(c):
            if zone_scans > 0:
                self._moving_zones.append([np.array(c, float).copy(), zone_scans])
        for c, r, q in dets:
            best, bd = None, p.merge_dist
            for i, tr in enumerate(self.tracks):
                d = float(np.hypot(*(tr['c'] - c)))
                if d < max(bd, tr['r'] + r):                     # several fragments of one object may join one track
                    if best is None or d < bd:
                        best, bd = i, d
            if best is None:
                # near a track just dropped as moving (a person walking on): moving too
                moved = any(float(np.hypot(*(np.asarray(c) - z[0]))) < 0.5 for z in self._moving_zones)
                self.tracks.append(dict(id=self._next_id, c=np.array(c, float), r=float(r), c1=np.array(c, float), r1=float(r),
                                        hits=1, misses=0, pts=np.array(q, float), anchor=None, cs=[np.array(c, float)],
                                        moved=moved, t_hit=t, clear=0, last=(np.array(c, float), float(r), np.array(q, float))))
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
                tr['t_hit'] = t
                tr['last'] = (np.array(c, float), float(r), np.array(q, float))
                if p.move_tol > 0:
                    if tr.get('hits_anchor', 0) > 10 ** 8:
                        pass
                    elif tr.get('anchor') is None:
                        tr.setdefault('cs', []).append(np.array(c, float))
                        if tr['hits'] >= p.confirm:              # anchor = mean single-scan centre while confirming
                            tr['anchor'] = np.mean(tr['cs'], axis=0)
                    elif float(np.hypot(*(np.asarray(c) - tr['anchor']))) > p.move_tol:
                        tr['moved'] = True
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
        self.dropped = getattr(self, 'dropped', dict(moving=0, large=0, ball=0))
        if p.clear_scans > 0 or p.stale_time > 0:
            for tr in self.tracks:
                if p.clear_scans > 0:
                    tr['clear'] = tr.get('clear', 0) + 1 if self._sees_through(tr, ranges, ang_all, lidar_pose) else 0
            lp = np.asarray(lidar_pose[:2], float)
            keep = []
            for tr in self.tracks:
                cleared = p.clear_scans > 0 and tr.get('clear', 0) >= p.clear_scans
                stale = (p.stale_time > 0 and t - tr.get('t_hit', t) > p.stale_time
                         and float(np.hypot(*(tr['c'] - lp))) > p.stale_dist)
                if not (cleared or stale):
                    keep.append(tr)
                    continue
                self.dropped['cleared'] = self.dropped.get('cleared', 0) + 1
                if cleared and t - tr.get('t_hit', -1e9) < 0.5:
                    # detected a moment ago and now free space: it moved (a person walking on), so new tracks next to it
                    # are moving too (as for tracks dropped as 'large')
                    add_zone(tr['c1'])
            self.tracks = keep
        self.tracks = [tr for tr in self.tracks if not (tr['misses'] >= p.forget or (tr['hits'] < p.confirm and tr['misses'] >= 3))]
        self._merge()
        keep = []
        for tr in self.tracks:
            if (p.large_reseed and p.max_track_radius > 0 and tr['r'] > p.max_track_radius and not tr.get('moved')
                    and tr.get('last') is not None and tr['last'][1] <= p.max_track_radius):
                # restart from the latest detection: a static object keeps being reported (only the smear of old
                # viewpoints / pose drift is forgotten), a walking person is followed instead of left behind
                c, r, q = tr['last']
                tr['c'], tr['r'], tr['c1'], tr['r1'] = c.copy(), r, c.copy(), r
                tr['pts'] = q.copy()
                self._fit(tr)
                self.dropped['reseeded'] = self.dropped.get('reseeded', 0) + 1
            if tr.get('moved'):
                self.dropped['moving'] += 1
                add_zone(tr['c1'])
            elif p.max_track_radius > 0 and tr['r'] > p.max_track_radius:
                self.dropped['large'] += 1
                add_zone(tr['c1'])                                 # a person walking on: new tracks there too
            elif (p.ball_track_clear > 0 and ball_xy is not None and tr['r'] <= p.ball_track_rmax
                  and float(np.hypot(tr['c'][0] - ball_xy[0], tr['c'][1] - ball_xy[1])) < p.ball_track_clear):
                self.dropped['ball'] += 1
            else:
                keep.append(tr)
        self.tracks = keep
        return self.obstacles()

    def _sees_through(self, tr, ranges, angles, lidar_pose):
        """True if the beams aimed at the core of the track's circle pass beyond its far side (free space where the
        obstacle was remembered).  Out of range / field of view, or too few beams: False (no evidence)."""
        p = self.p
        rel = tr['c'] - np.asarray(lidar_pose[:2], float)
        d = float(np.hypot(*rel))
        if d > p.max_range - 0.3 or d < p.car_exclude + tr['r'] + 0.05:
            return False
        b = math.atan2(rel[1], rel[0]) - lidar_pose[2]
        b = (b + math.pi) % (2 * math.pi) - math.pi
        half = math.asin(min(1.0, p.clear_core * tr['r'] / d))
        if abs(b) + half > self.lidar.fov / 2:
            return False
        rr = np.asarray(ranges, float)
        m = np.abs(angles - b) <= max(half, 1e-6)
        valid = m & ~(np.isfinite(rr) & (rr <= self.lidar.range_min))          # invalid (too close) returns: no evidence
        n = int(np.count_nonzero(valid))
        if n < 2:
            return False
        r = rr[valid]
        far = ~np.isfinite(r) | (r > d + tr['r'] + p.clear_margin) | (r >= self.lidar.range_max - 0.05)
        return float(np.mean(far)) >= p.clear_frac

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
                        if (self.p.large_reseed and self.p.max_track_radius > 0
                                and (hi - lo) / 2 > self.p.max_track_radius):
                            continue                              # two overlapping circles, not one oversized one
                        if b.get('t_hit', -1e9) > a.get('t_hit', -1e9) and b.get('last') is not None:
                            a['last'], a['t_hit'] = b['last'], b['t_hit']
                        a['c'] = a['c'] + u * (lo + hi) / 2
                        a['r'] = (hi - lo) / 2
                        a['hits'] = max(a['hits'], b['hits'])
                        a['pts'] = np.vstack([a['pts'], b['pts']])[-self.p.max_points:]
                        a['c1'], a['r1'] = a['c'].copy(), a['r']
                        a['misses'] = min(a['misses'], b['misses'])
                        a['moved'] = a.get('moved', False) or b.get('moved', False)
                        a['anchor'], a['cs'] = None, []           # fragments of one object: their single-scan centres
                        a['hits_anchor'] = 10 ** 9                # differ, so the move check is off for merged tracks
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

    def __init__(self, obstacles, walls, seed=0, lidar=None, det=None, ball_in_scan=False, **_ignored):
        self.obs, self.walls = list(obstacles), walls
        self.ball_in_scan = ball_in_scan
        self.lidar = lidar or LidarParams()
        self.det = LidarObstacleDetector(walls, det, self.lidar)
        self.rng = np.random.default_rng(seed)
        self.angles = scan_angles(self.lidar)
        self.next_t = -1.0
        self.last = []

    def perceive(self, pose, t, ball_xy=None, pose_est=None, ball_true=None):
        """pose: true car pose (rear axle) for the ray casting; pose_est: the localisation estimate the detector uses to
        put the points in the map (default: the true pose).  The ball is not in the scan (LiDAR plane above a 6.6 cm
        ball); obstacles are assumed tall enough to cross the LiDAR plane."""
        if t + 1e-9 >= self.next_t:
            self.next_t = t + 1.0 / self.lidar.rate

            def lidar_pose(q):
                return (q[0] + self.lidar.x_offset * math.cos(q[2]), q[1] + self.lidar.x_offset * math.sin(q[2]), q[2])
            obs = self.obs
            if self.ball_in_scan and ball_true is not None:
                obs = obs + [Obstacle('circle', float(ball_true[0][0]), float(ball_true[0][1]), radius=float(ball_true[1]))]
            ranges = simulate_scan(lidar_pose(pose), self.walls, obs, t, self.lidar, self.rng)
            self.last = self.det.update(ranges, self.angles, lidar_pose(pose_est if pose_est is not None else pose), ball_xy, t=t)
        return self.last
