"""Opt-in options of round 5i (simulation only, EXPERIMENT_LOG E45), no ROS: `python3 -m pytest test/test_e45_options.py`
  * push_reference(rear0=...) / Config.mpc_ref_trailer: the rear axle trails the ball path from the car's own pose
  * MPCConfig.brake_soft / Config.mpc_brake_soft: the held-ball braking floor may be exceeded at a cost"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble.ball_control import Config, PathRef
from ball_dribble.push_mpc import MPCConfig, TrackingMPC, push_reference

PKG = pathlib.Path(__file__).resolve().parents[1]
LEVINE = str(PKG / 'paths' / 'ball_path_levine2nd.csv')


def _stadium(r=2.0, straight=10.0, ds=0.02):
    """Closed path: two straights joined by half circles of radius r (counter-clockwise), as PathRef data."""
    pts = []
    for x in np.arange(0.0, straight, ds):
        pts.append((x, 0.0, 0.0, 0.0))
    for a in np.arange(0.0, math.pi, ds / r):
        pts.append((straight + r * math.sin(a), r - r * math.cos(a), a, 1.0 / r))
    for x in np.arange(straight, 0.0, -ds):
        pts.append((x, 2 * r, math.pi, 0.0))
    for a in np.arange(0.0, math.pi, ds / r):
        pts.append((-r * math.sin(a), r + r * math.cos(a), math.pi + a, 1.0 / r))
    return PathRef(Config(path_file=LEVINE), data=np.array(pts))


def test_trailer_reference_starts_at_the_car_and_converges():
    path = _stadium()
    mc = MPCConfig(horizon=20)
    s = 2.0                                                          # on the first straight
    ref = push_reference(path, mc, s, 0.0, 0.5)                      # the original: steady-turn offset per point
    yaw0 = ref[3, 0]
    off = 0.10 * np.array([-math.sin(yaw0), math.cos(yaw0)])
    tr = push_reference(path, mc, s, 0.0, 0.5, rear0=ref[:2, 0] + off)
    assert np.allclose(tr[:2, 0], ref[:2, 0] + off)                 # k = 0 is the car itself
    d = np.hypot(*(tr[:2] - ref[:2]))
    assert d[-1] < 0.2 * d[0]                                        # converges like a trailer: exp(-1 m / x_b) after 1 m
    assert np.all(np.diff(d) < 1e-9)                                 # monotonically, no overshoot
    assert tr[3, 1] < ref[3, 1] - 0.05                               # heads back toward the path (right) at once
    assert np.allclose(tr[2], ref[2])                                # same speed profile


def test_trailer_reference_matches_the_steady_turn_offset():
    path = _stadium()
    mc = MPCConfig(horizon=10)
    for s0 in (3.0, 10.0 + math.pi * 2.0 * 0.6):                     # a straight; well inside the half circle
        ref = push_reference(path, mc, s0, 0.0, 0.5)
        tr = push_reference(path, mc, s0, 0.0, 0.5, rear0=ref[:2, 0])
        assert np.max(np.hypot(*(tr[:2] - ref[:2]))) < 0.01
        assert np.max(np.abs(tr[3] - ref[3])) < 0.02


def test_config_trailer_default_off():
    assert Config().mpc_ref_trailer is False and Config().mpc_brake_soft == 0.0
    assert MPCConfig().brake_soft == 0.0


def test_soft_brake_floor_lets_the_mpc_brake_in_a_turn():
    """A steady turn with the V-notch hold term (lat_tan) leaves little braking (0.06 m/s^2); the reference asks to stop.
    Hard floor: the MPC brakes no harder than that; soft floor: it brakes harder."""
    def first_accel(brake_soft):
        cfg = MPCConfig(ball_hold=True, x_b=0.56, hold_decel=0.1125, lat_tan=0.64, yaw_rate_max=0.30,
                        max_speed=1.5, max_brake=1.0, brake_soft=brake_soft, solver='CLARABEL')
        m = TrackingMPC(cfg)
        v, w = 0.6, 0.12                                             # w^2 x_b + tan a v w uses half the budget
        R = v / w
        n = cfg.horizon
        ref = np.zeros((4, n + 1))
        th = np.arange(n + 1) * cfg.dt * w
        ref[0], ref[1], ref[3] = R * np.sin(th), R * (1 - np.cos(th)), th
        ref[2] = 0.0                                                 # stop
        steer = math.atan(cfg.wheelbase * w / v)
        for _ in range(3):                                           # re-linearised around the previous plan
            m.solve(np.array([0.0, 0.0, v, 0.0]), ref, steer, 0.0)
        return float(m.last_plan[0, 0]), float(np.min(m.amin.value))
    a_hard, floor = first_accel(0.0)
    a_soft, _ = first_accel(1.0)
    assert a_hard >= floor - 1e-4                                    # the hard floor holds
    assert a_soft < a_hard - 0.05                                    # the soft one brakes harder


def test_trailer_ease_starts_from_the_cars_own_ball_point():
    """The car's ball point 6 cm left of the path on a straight, heading along it: without ease the reference turns toward
    the path at once (atan(0.06 / x_b) ~ 6 deg); with ease the first heading is the car's own and the offset decays."""
    path = _stadium()
    mc = MPCConfig(horizon=20)
    s = 2.0
    ref = push_reference(path, mc, s, 0.0, 0.5)
    rear = ref[:2, 0] + np.array([0.0, 0.06])                          # the first straight runs along +x
    hard = push_reference(path, mc, s, 0.0, 0.5, rear0=rear)
    eased = push_reference(path, mc, s, 0.0, 0.5, rear0=rear, ease=0.5)
    assert hard[3, 1] < -0.08                                          # turns right at once
    assert abs(eased[3, 0]) < 0.01 and eased[3, 1] > hard[3, 1] + 0.04  # starts along the car, turns gently
    assert eased[1, -1] - ref[1, -1] < 0.06 * math.exp(-1.0 / 0.5) + 0.02   # the offset has mostly decayed after 1 m
    assert Config().mpc_ref_ease == 0.0
