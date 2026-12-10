"""Fixes from the 2026-12-09 evening real-car bags (lidar_dbg_1209_2044..2104, EXPERIMENT_LOG E40), no ROS:
`python3 -m pytest test/test_real_car_fixes2.py`"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble.ball_control import BallPusher, Config, PathRef
from ball_dribble.lidar_obstacles import (CAR_DETECTOR, DetectorParams, LidarObstacleDetector, scan_angles,
                                          simulate_scan)
from ball_dribble.obstacles import Obstacle

PKG = pathlib.Path(__file__).resolve().parents[1]
PATH = str(PKG / 'paths' / 'ball_path.csv')
LEVINE = str(PKG / 'paths' / 'ball_path_levine2nd.csv')
NOTCH = dict(scoop_kind='notch', scoop_apex_x=0.50, held_x_ahead=0.09, held_half_width=0.03, held_keep_x_ahead=0.13,
             held_keep_half_width=0.045, held_box_only=True, pose_jump_follow=0.05, ball_rel_now=True)


def _drive_with_a_drifted_estimate(seat_from_camera, n=8):
    """Straight at 0.5 m/s with the ball seated; then the map-frame estimate is off (0.25 m back, 0.15 m to the side: what
    particle-filter heading noise did in the corners of the 12-09 evening runs) while the camera keeps seeing the ball
    seated.  Returns the modes of the next n ticks."""
    p = BallPusher(Config(path_file=PATH, seat_from_camera=seat_from_camera, **NOTCH))
    t, x = 0.0, 0.0
    for _ in range(10):
        p.observe(t - 0.08, (0.562, 0.0))                       # images ~80 ms old (detector latency on the Jetson)
        p.update(t, (x, 0.0, 0.0), 0.5)
        t += 0.05
        x += 0.025
    off = np.array([-0.25, -0.15])
    tr = p.tracker
    tr.p, tr.v = tr.p + off, np.zeros(2)
    tr.snaps = type(tr.snaps)(((ts, q + off, np.zeros(2), P) for ts, q, v, P in tr.snaps), maxlen=tr.snaps.maxlen)
    modes = []
    for _ in range(n):
        p.observe(t - 0.08, (0.562, 0.0))
        p.update(t, (x, 0.0, 0.0), 0.5)
        modes.append(p.mode)
        t += 0.05
        x += 0.025
    return modes


def test_camera_seat_keeps_push_when_the_map_frame_estimate_drifts():
    on = _drive_with_a_drifted_estimate(0.25)
    assert all(m == 'PUSH' for m in on), on
    off = _drive_with_a_drifted_estimate(0.0)
    assert off[0] != 'PUSH'                                     # the images are gated out: APPROACH at a seated ball


def test_a_newer_image_of_the_ball_leaving_the_notch_wins():
    p = BallPusher(Config(path_file=PATH, seat_from_camera=0.25, **NOTCH))
    t = 0.0
    for _ in range(5):
        p.observe(t, (0.562, 0.0))
        p.update(t, (0.0, 0.0, 0.0), 0.0)
        p.v_cmd = 0.0
        t += 0.05
    assert p.mode == 'PUSH'
    for _ in range(3):
        p.observe(t, (0.75, 0.10))                               # rolled out over a tip
        p.update(t, (0.0, 0.0, 0.0), 0.0)
        p.v_cmd = 0.0
        t += 0.05
    assert p.mode != 'PUSH'


def test_corner_speed_floor_no_longer_overrides_the_held_ball_yaw_limit():
    for v_min, ok in ((0.6, False), (0.3, True)):
        cfg = Config(path_file=LEVINE, max_speed=1.0, mpc_yaw_rate_max=0.30, v_min=v_min, **NOTCH)
        P = PathRef(cfg)
        w = np.asarray(P.v_ref) * np.abs(P.rear_curvature(P.kappa))
        assert (float(w.max()) <= 0.9 * 0.30 + 1e-6) == ok, (v_min, w.max())


class Corridor:                       # walls at y = +-1.5
    def dist(self, x, y):
        return np.maximum(1.5 - np.abs(np.asarray(y, float)), 0.0)


def _approach(prm, grow_at=8, n=30):
    """The car drives toward a static box; at scan `grow_at` its track is made oversized (what pose drift / new viewpoints
    did to a folding chair on the car).  Returns, per scan after that, whether the box is reported."""
    rng = np.random.default_rng(1)
    walls = Corridor()
    det = LidarObstacleDetector(walls, prm)
    box = Obstacle('box', 4.0, 0.3, hx=0.2, hy=0.2, yaw=0.3)
    ang = scan_angles(det.lidar)
    seen = []
    for k in range(n):
        pose = (0.1 * k, 0.0, 0.0)
        found = det.update(simulate_scan(pose, walls, [box], 0.0, det.lidar, rng), ang, pose)
        if k == grow_at:
            for tr in det.tracks:
                tr['r'] = tr['r1'] = 0.6                         # grown past max_track_radius 0.5
                tr['pts'] = np.vstack([tr['pts'], tr['pts'] + [0.7, 0.0]])
        if k > grow_at:
            seen.append(any(math.hypot(o.x - box.x, o.y - box.y) < o.radius + 0.1 for o in found))
    return seen


def test_static_obstacle_is_not_lost_after_its_track_grows_too_large():
    old = _approach(DetectorParams(**{**CAR_DETECTOR, 'moving_zone_scans': 40, 'large_reseed': False}))
    new = _approach(DetectorParams(**CAR_DETECTOR))
    assert sum(old) < len(old) / 2                               # dropped, then every re-detection was dropped as moving
    assert all(new[1:]), new                                    # restarted from its latest detection: still reported


def test_notch_lateral_hold_term_in_the_speed_profile():
    base = dict(path_file=LEVINE, max_speed=1.0, mpc_yaw_rate_max=0.30, v_min=0.3, **NOTCH)
    P0 = PathRef(Config(**base))
    P1 = PathRef(Config(profile_lat_tan=0.0, **base))
    assert np.array_equal(P0.v_ref, P1.v_ref)                    # 0 = the original profile, bit for bit
    P = PathRef(Config(profile_lat_tan=0.64, **base))
    v, kr = np.asarray(P.v_ref), np.abs(P.rear_curvature(P.kappa))
    assert np.all(v <= np.asarray(P0.v_ref) + 1e-9)               # only ever slower
    steady = v > 0.3 + 1e-6                                     # where the v_min floor does not apply
    need = v ** 2 * (kr ** 2 * P.x_b + 0.64 * kr)
    assert np.all(need[steady] <= P.budget() + 1e-6)             # the turn + lateral hold fit the ball-hold budget
    # braking into a corner leaves the lateral hold: decel + need <= budget along the path
    seg = np.asarray(P.seg)
    dec = (v ** 2 - np.roll(v, -1) ** 2) / (2 * seg)
    ok = steady & np.roll(steady, -1)
    assert np.all((dec + need)[ok] <= P.budget() * 1.02 + 1e-6)


def _push_speed_past_an_obstacle(**kw):
    """Along the path at 0.5 m/s with the ball seated in the notch, an obstacle 0.6 m beside the path 2.5 m ahead of the
    ball: the speed commands."""
    p = BallPusher(Config(path_file=PATH, obstacle_mode=True, **NOTCH, **kw))
    bp = p.base_path
    s_b = 21.5
    xy, yaw = np.asarray(bp.at(s_b + 2.5)[0], float), float(bp.at(s_b + 2.5)[1])
    p.set_obstacles([Obstacle('circle', *(xy + 0.6 * np.array([-math.sin(yaw), math.cos(yaw)])), radius=0.15)], 0.0)
    t, v, vs = 0.0, 0.5, []
    p.v_cmd = 0.5
    for _ in range(30):
        b, yaw = np.asarray(bp.at(s_b)[0], float), float(bp.at(s_b)[1])
        rear = b - 0.562 * np.array([math.cos(yaw), math.sin(yaw)])
        p.observe(t, (0.562, 0.0))
        v, _ = p.update(t, (rear[0], rear[1], yaw), v)
        vs.append(v)
        t += 0.05
        s_b += 0.05 * v
    return np.array(vs), p.mode


def test_obstacle_zone_speed_caps_push_speed_near_obstacles():
    off, m_off = _push_speed_past_an_obstacle()
    on, m_on = _push_speed_past_an_obstacle(obs_zone_speed=0.3, obs_zone_dist=3.0)
    assert m_off == m_on == 'PUSH'
    assert off[-5:].min() > 0.45                                # default: no cap
    assert on[-5:].max() < 0.31                                 # opt-in: down to 0.3 m/s (gently: the ball is held)


def test_shadow_fill_covers_the_side_of_an_obstacle_hidden_behind_the_ball():
    """The held ball (0.29 m ahead of the LiDAR) shadows ~13 deg straight ahead: an obstacle half behind it is fitted from
    its outer part only and its circle misses the hidden side (by 16 cm here); shadow_fill covers it (E41)."""
    class Corridor:
        def dist(self, x, y):
            return np.maximum(1.0 - np.abs(np.asarray(y, float)), 0.0)

    obs = Obstacle('circle', 2.2, -0.10, radius=0.15)
    stick = {}
    for fill in (0.0, 0.15):
        rng = np.random.default_rng(0)
        det = LidarObstacleDetector(Corridor(), DetectorParams(**{**CAR_DETECTOR, 'shadow_fill': fill}))
        for x in np.arange(0.0, 1.0, 0.05):
            ball = Obstacle('circle', x + 0.29, 0.0, radius=0.0335)
            pose = (x, 0.0, 0.0)
            out = det.update(simulate_scan(pose, det.walls, [obs, ball], 0.0, det.lidar, rng), scan_angles(det.lidar),
                             pose, (ball.x, ball.y))
        o = min(out, key=lambda q: math.hypot(q.x - obs.x, q.y - obs.y))
        th = np.linspace(0.0, 2.0 * math.pi, 72)
        stick[fill] = max(math.hypot(obs.x + 0.15 * math.cos(a) - o.x, obs.y + 0.15 * math.sin(a) - o.y) - o.radius
                          for a in th)
    assert stick[0.0] > 0.1                                     # default: the hidden side sticks out of the circle
    assert stick[0.15] < 0.01                                   # shadow_fill: covered
