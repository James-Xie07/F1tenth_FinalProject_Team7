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
