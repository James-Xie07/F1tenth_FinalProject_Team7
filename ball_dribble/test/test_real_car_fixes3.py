"""Fixes from the final real-car bags (bags/Final Run, 2026-12-10, EXPERIMENT_LOG E44), no ROS:
`python3 -m pytest test/test_real_car_fixes3.py`"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble.ball_control import BallPusher, Config
from ball_dribble.obstacles import Obstacle

PKG = pathlib.Path(__file__).resolve().parents[1]
LEVINE = str(PKG / 'paths' / 'ball_path_levine2nd.csv')
NOTCH = dict(scoop_kind='notch', scoop_apex_x=0.50, held_x_ahead=0.09, held_half_width=0.03, held_keep_x_ahead=0.13,
             held_keep_half_width=0.045, held_box_only=True, pose_jump_follow=0.05, ball_rel_now=True,
             mpc_yaw_rate_max=0.30, v_min=0.3, profile_lat_tan=0.64)


def _pose_on_path(bp, s):
    xy, yaw = np.asarray(bp.at(s)[0], float), float(bp.at(s)[1])
    return xy, yaw


def _approach_commands(**kw):
    """Levine, 2.5 m before corner B (held-ball profile ~0.6 m/s there, max_speed 1.5): the ball rolls at 0.55 m/s
    0.45 m ahead of the notch (it slipped out at speed), the car follows at 0.6 m/s.  Returns (modes, speed commands)."""
    p = BallPusher(Config(path_file=LEVINE, max_speed=1.5, **NOTCH, **kw))
    bp = p.base_path
    s_car, s_ball = 5.0, 5.0 + 0.562 + 0.45                     # rear axle; ball centre
    t, v_car, v_ball = 0.0, 0.6, 0.55
    p.v_cmd = 0.6
    modes, cmds = [], []
    for _ in range(20):
        rear, yaw = _pose_on_path(bp, s_car)
        b = _pose_on_path(bp, s_ball)[0]
        d = b - rear
        z = (d[0] * math.cos(yaw) + d[1] * math.sin(yaw), -d[0] * math.sin(yaw) + d[1] * math.cos(yaw))
        p.observe(t, z)
        v, _ = p.update(t, (rear[0], rear[1], yaw), v_car)
        modes.append(p.mode)
        cmds.append(v)
        t += 0.05
        s_car += 0.05 * v_car
        s_ball += 0.05 * v_ball
    return modes, np.array(cmds)


def test_approach_hold_speed_reseats_no_faster_than_the_held_profile():
    m_off, off = _approach_commands()
    m_on, on = _approach_commands(approach_hold_speed=True)
    assert m_off[-1] == m_on[-1] == 'APPROACH'
    assert off[8:].max() > 0.75                                 # default: ball speed + closing speed, ~1 m/s before the corner
    bp = BallPusher(Config(path_file=LEVINE, max_speed=1.5, **NOTCH)).base_path
    v_hold = max(float(bp.at(s)[3]) for s in np.arange(5.4, 6.4, 0.05))     # held-ball profile where the notch is
    assert v_hold < 0.7
    assert on[8:].max() <= v_hold + 0.02                         # opt-in: at most what PUSH may go there


def _push_speed_toward_an_obstacle(d_ahead, **kw):
    """Levine straight (s 14-20), max_speed 1.0, ball seated, car at 0.9 m/s; an obstacle 0.6 m beside the path d_ahead
    ahead of the ball.  Returns (mode, speed commands)."""
    p = BallPusher(Config(path_file=LEVINE, obstacle_mode=True, max_speed=1.0, obs_zone_speed=0.3, obs_zone_dist=3.0,
                          **NOTCH, **kw))
    bp = p.base_path
    s_b = 14.0
    xy, yaw = _pose_on_path(bp, s_b + d_ahead)
    p.set_obstacles([Obstacle('circle', *(xy + 0.6 * np.array([-math.sin(yaw), math.cos(yaw)])), radius=0.15)], 0.0)
    t, v, vs = 0.0, 0.9, []
    p.v_cmd = 0.9
    for _ in range(20):
        b, yaw = _pose_on_path(bp, s_b)
        rear = b - 0.562 * np.array([math.cos(yaw), math.sin(yaw)])
        p.observe(t, (0.562, 0.0))
        v, _ = p.update(t, (rear[0], rear[1], yaw), v)
        vs.append(v)
        t += 0.05
        s_b += 0.05 * v
    return p.mode, np.array(vs)


def test_obstacle_zone_brake_starts_slowing_before_the_zone():
    m_off, off = _push_speed_toward_an_obstacle(5.0)
    m_on, on = _push_speed_toward_an_obstacle(5.0, obs_zone_brake=True)
    assert m_off == m_on == 'PUSH'
    assert off[4:].min() > 0.95                                 # zone not reached yet: no cap without the ramp (max 1.0)
    assert on[-1] < off[-1] - 0.05                              # ramp: braking already, as the held ball can follow
    assert np.all(np.diff(on) >= -0.1125 * 0.05 * 1.05 - 1e-9)  # never harder than the ball-hold budget
    _, far_off = _push_speed_toward_an_obstacle(12.0)
    _, far_on = _push_speed_toward_an_obstacle(12.0, obs_zone_brake=True)
    assert np.allclose(far_on, far_off)                          # far away: no effect
