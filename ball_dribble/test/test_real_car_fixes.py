"""Fixes from the 2026-12-09 real-car bags (EXPERIMENT_LOG E39), no ROS: `python3 -m pytest test/test_real_car_fixes.py`"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble.ball_control import BallPusher, Config
from ball_dribble.obstacles import Obstacle
from ball_dribble.physics import car_to_world, make_scoop, rider_x, scoop_apex, world_to_car

PATH = str(pathlib.Path(__file__).resolve().parents[1] / 'paths' / 'ball_path.csv')
NOTCH = dict(scoop_kind='notch', scoop_apex_x=0.50, held_x_ahead=0.09, held_half_width=0.03, held_keep_x_ahead=0.13,
             held_keep_half_width=0.045, held_box_only=True)


class OpenWalls:
    def dist(self, x, y):
        return np.full(np.shape(x), 5.0)

    def grad(self, x, y):
        return np.zeros(np.shape(x)), np.zeros(np.shape(x))


def test_notch_geometry_matches_the_measured_pusher():
    sc = make_scoop('notch', apex_x=0.50)
    assert abs(scoop_apex(sc) - 0.50) < 1e-9
    assert 0.556 < rider_x(sc, 0.0335) < 0.566                    # measured seated ball centre: 0.560
    tips = sc[np.argsort(-sc[:, 0])[:2]]
    assert np.allclose(np.sort(tips[:, 1]), [-0.066, 0.066]) and np.allclose(tips[:, 0], 0.603)
    for kind in ('channel', 'v', 'flat'):                         # the other shapes are unchanged
        s2 = make_scoop(kind, apex_x=0.52)
        assert abs(scoop_apex(s2) - float(s2[:, 0].min())) < 1e-9


def _pusher(**kw):
    cfg = Config(path_file=PATH, obstacle_mode=True, safety_margin_free=0.05, safety_governor=True, **kw)
    return BallPusher(cfg, walls=OpenWalls())


def test_safety_filter_lets_the_car_drive_away_from_an_obstacle_it_already_overlaps():
    # a remembered LiDAR track overlapping the car's rear-right corner (real car, lidar_dbg_1209_1750: 8 s stopped)
    p = _pusher()
    p.set_obstacles([Obstacle(kind='circle', x=-0.05, y=-0.30, radius=0.20)])
    here = p._footprint_clearance([(0.0, 0.0, 0.0)], 0.0, walls=True)
    assert here < 0.0
    v, steer, fired = p._safety_filter((0.0, 0.0, 0.0), 0.0, 0.4, 0.0, 0.0, mode='APPROACH')
    assert v > 0.3                                               # moving forward does not get any closer: allowed


def test_safety_filter_still_stops_before_going_deeper_into_an_obstacle_ahead():
    p = _pusher()
    p.set_obstacles([Obstacle(kind='circle', x=1.0, y=0.0, radius=0.40)])
    v, steer, fired = p._safety_filter((0.0, 0.0, 0.0), 0.0, 0.4, 0.0, 0.0, mode='APPROACH')
    assert fired and v < 0.05


def _mode_with_ball(p, positions, pose=(0.0, 0.0, 0.0)):
    t, modes = 0.0, []
    for z in positions:
        for _ in range(3):                                       # a few ticks per position: the filter settles
            p.observe(t, z)
            p.update(t, pose, 0.0)
            p.v_cmd = 0.0                                        # keep the car standing (the test is about the ball)
            t += 0.05
        modes.append(p.mode)
    return modes


def test_held_box_counts_only_a_ball_in_the_notch():
    old = BallPusher(Config(path_file=PATH))                     # original box: 0.25 m ahead, +-0.20 m
    assert _mode_with_ball(old, [(0.60, 0.10)]) == ['PUSH']        # a ball beside the pusher was "held"
    new = BallPusher(Config(path_file=PATH, **NOTCH))
    assert _mode_with_ball(new, [(0.60, 0.10)]) != ['PUSH']
    new = BallPusher(Config(path_file=PATH, **NOTCH))
    # seated -> PUSH; a little off (inside the keep box) -> still PUSH (hysteresis); beyond the tips -> not held
    assert _mode_with_ball(new, [(0.562, 0.0), (0.60, 0.035), (0.70, 0.0)]) == ['PUSH', 'PUSH', 'APPROACH']


def test_localisation_jump_keeps_the_ball_where_the_camera_saw_it():
    for follow, expect_seated in ((0.05, True), (0.0, False)):
        p = BallPusher(Config(path_file=PATH, pose_jump_follow=follow, **NOTCH))
        t, x = 0.0, 0.0
        for _ in range(10):                                      # driving straight at 0.5 m/s with the ball seated
            p.observe(t, (0.562, 0.0))
            p.update(t, (x, 0.0, 0.0), 0.5)
            t += 0.05
            x += 0.025
        p.update(t, (x, 0.30, 0.0), 0.5)                         # the particle filter jumps 0.30 m sideways
        bc = world_to_car((x, 0.30, 0.0), p.tracker.p)[0]
        assert (abs(bc[1]) < 0.03) == expect_seated, (follow, bc)


def test_reachable_push_direction_replaces_an_unreachable_45_degree_line():
    # run 2 at 21 s: ball 0.5 m ahead / 0.36 m right of the scoop, 0.33 m off the path; the wanted push direction was 45 deg
    # toward the path, i.e. back across the car's own side: unreachable from there, the car drove past the ball
    p = BallPusher(Config(path_file=PATH, approach_max_angle=0.35, approach_reachable=True))
    F, B = np.array([0.0, 0.0]), np.array([0.5, -0.36])
    u0 = np.array([math.cos(0.79), math.sin(0.79)])
    u = p._reachable_push(F, 0.0, B, u0, 0.0)
    psi = math.atan2(u[1], u[0])
    assert abs(psi) <= 0.35 + 1e-9 or abs(psi - math.atan2(-0.36, 0.5)) < 1e-6
    assert float((F - B) @ u) < 0.0                              # the scoop is behind the ball on the chosen line
