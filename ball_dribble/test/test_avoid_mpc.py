"""Obstacle-aware planner, MPC extensions and controller integration (no ROS)."""
import math
import pathlib
import sys
import unittest
from importlib.util import find_spec

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ball_dribble.ball_control import BallPusher, Config
from ball_dribble.obstacles import Obstacle, footprint_discs
from ball_dribble.physics import make_scoop, rider_x

needs_solver = pytest.mark.skipif(not (find_spec('cvxpy') and find_spec('osqp')), reason='requires CVXPY and OSQP')
R = 20.0          # ring corridor: a 1.5 m wide corridor around a circle of radius R (locally almost straight)


class RingWalls:
    def dist(self, x, y):
        return np.maximum(0.75 - np.abs(np.hypot(x, y) - R), 0.0)

    def grad(self, x, y, h=0.02):
        return ((self.dist(x + h, y) - self.dist(x - h, y)) / (2 * h), (self.dist(x, y + h) - self.dist(x, y - h)) / (2 * h))


@pytest.fixture(scope='module')
def ring(tmp_path_factory):
    th = np.arange(0, 2 * math.pi, 0.05 / R)
    data = np.column_stack([R * np.cos(th), R * np.sin(th), th + math.pi / 2, np.full(len(th), 1 / R), np.full(len(th), 0.75)])
    fn = tmp_path_factory.mktemp('ring') / 'ring.csv'
    np.savetxt(fn, data, delimiter=',', header='x,y,yaw,curvature,wall_distance', comments='')
    return str(fn)


def ring_point(s, e=0.0):
    th = s / R
    return np.array([(R - e) * math.cos(th), (R - e) * math.sin(th)])     # left of the CCW path = towards the centre


def make_pusher(ring, **kw):
    base = dict(path_file=ring, push_controller='mpc', max_speed=0.5, obstacle_mode=True, mpc_dt=0.1, mpc_horizon_s=2.0)
    base.update(kw)
    return BallPusher(Config(**base), walls=RingWalls())


@needs_solver
def test_planner_passes_obstacle_with_car_clearance(ring):
    p = make_pusher(ring)
    pl = p._ensure_planner()
    obs = Obstacle('circle', *ring_point(3.0, 0.05), radius=0.15)
    plan = pl.plan(0.0, 0.0, 0.0, [obs], 0.0, v=0.5)
    assert plan['ok'] and plan['blocked_s'] is None
    i = int(np.argmin(np.abs(plan['s'] - 3.0)))
    assert abs(plan['e'][i] - 0.05) >= 0.15 + 0.17 + p.cfg.avoid_margin - 0.02     # car half width + margin past the obstacle
    assert plan['kappa_max'] <= p.cfg.avoid_kappa + 0.05
    assert abs(plan['e'][pl.i_anchor]) < 0.03                                   # starts at the ball
    path = p.path.__class__(p.cfg, data=pl.build_path(plan))
    s_o, e_o = path.project(obs.center())[:2]
    assert abs(e_o) > 0.3                                                       # the new path really goes around


@needs_solver
def test_planner_reports_a_blocked_corridor(ring):
    p = make_pusher(ring)
    pl = p._ensure_planner()
    c = ring_point(4.0)
    wall = Obstacle('box', *c, hx=0.15, hy=0.9, yaw=4.0 / R + math.pi / 2)    # spans the whole corridor
    plan = pl.plan(0.0, 0.0, 0.0, [wall], 0.0, v=0.5)
    assert plan['blocked_s'] is not None and 2.5 < plan['blocked_s'] < 4.0


@needs_solver
def test_default_mpc_is_the_original_problem():
    from ball_dribble.push_mpc import MPCConfig, TrackingMPC
    cfg = MPCConfig(dt=0.05, horizon=20)
    mpc = TrackingMPC(cfg)
    n_var = sum(v.size for v in mpc.problem.variables())
    assert n_var == 4 * 21 + 2 * 20 and mpc.slack is None and mpc.amin is None
    assert mpc.problem.is_dpp()


@needs_solver
def test_mpc_steers_around_an_obstacle_and_respects_ball_hold():
    from ball_dribble.push_mpc import MPCConfig, TrackingMPC
    from ball_dribble.physics import LEGACY_SCOOP_APEX_X
    xs, rs = footprint_discs(make_scoop('channel', apex_x=LEGACY_SCOOP_APEX_X))    # geometry the test was laid out for
    cfg = MPCConfig(dt=0.1, horizon=20, n_obs=2, disc_x=tuple(xs), disc_r=tuple(rs), ball_hold=True, first_step=0.05)
    ref = np.zeros((4, 21))
    ref[0] = 0.3 * 0.1 * np.arange(21)
    ref[2] = 0.3
    obs = [Obstacle('circle', 1.3, 0.02, radius=0.12)]
    mpc = TrackingMPC(cfg)
    assert mpc.problem.is_dpp()
    clear_free, clear_obs = None, None
    for _ in range(6):                                  # a few ticks: the linearisation settles around the new plan
        mpc.solve([0.0, 0.0, 0.3, 0.0], ref, 0.0, 0.0, obstacles=obs, t=0.0)
    X = mpc.predicted
    cx = X[0][:, None] + np.cos(X[3])[:, None] * xs[None]
    cy = X[1][:, None] + np.sin(X[3])[:, None] * xs[None]
    clear = float(np.min(obs[0].sdf(cx, cy) - rs[None]))
    assert clear > 0.0                                  # the predicted footprint clears the obstacle
    # with the reference straight through the obstacle it may steer around or hold back (the planner moves the
    # reference around obstacles; the MPC constraint is the safety layer) — either way it deviates from the reference
    assert np.max(np.abs(X[1])) > 0.1 or X[0, -1] < ref[0, -1] - 0.2
    # ball hold: a stop request may not brake harder than hold_decel
    ref_stop = ref.copy()
    ref_stop[2] = 0.0
    ref_stop[0] = 0.0
    mpc.reset()
    mpc.solve([0.0, 0.0, 0.5, 0.0], ref_stop, 0.0, 0.0, obstacles=[], t=0.0)
    assert mpc.last_plan[0].min() >= -cfg.hold_decel - 1e-3
    free = TrackingMPC(MPCConfig(dt=0.1, horizon=20))
    free.solve([0.0, 0.0, 0.5, 0.0], ref_stop, 0.0, 0.0)
    assert free.last_plan[0].min() < -cfg.hold_decel - 0.05          # without the constraint it would brake harder


@needs_solver
def test_controller_replans_and_stops_at_target(ring):
    p = make_pusher(ring)
    x_b = p.rider
    obs = Obstacle('circle', *ring_point(2.5, 0.0), radius=0.12)
    ball = ring_point(0.0)
    pose = (*(ring_point(0.0) - x_b * np.array([0.0, 1.0])), math.pi / 2)    # at s = 0 the path heads +y
    p.tracker._restart(0.0, ball, 0.015)
    p.tracker.has, p.tracker.last_seen = True, 0.0
    p.set_obstacles([obs], 0.0)
    p.update(0.0, pose, 0.3)
    assert p.mode == 'PUSH' and p.info['replanned'] and p.plan is not None
    # a target 0.2 m ahead of the ball: the speed command must fall towards zero
    q = make_pusher(ring)
    q.set_target(ring_point(0.2), 0.35)
    q.tracker._restart(0.0, ball, 0.015)
    q.tracker.has, q.tracker.last_seen = True, 0.0
    q.v_cmd = 0.4
    v, _ = q.update(0.0, pose, 0.4)
    assert v < 0.4


@needs_solver
def test_improved_episode_avoids_obstacle_near_ball():
    from ball_dribble import benchmark, episode, scenarios
    sc = scenarios.generate(0, 0, family='near_ball')
    sc.t_max = 14.0
    m, _ = episode.run(sc, benchmark.controller_config('improved', sc))
    assert m['veh_obs_collisions'] == 0 and m['veh_wall_collisions'] == 0
    # contact 0.81 with the measured actuators (speed_tau 0.19, cmd_delay 0.06; 1.00 with 0.25 / 0.10): the faster car
    # pushes the ball ahead briefly at the start; it stays in PUSH throughout (no loss)
    assert m['contact_pct'] > 0.75 and m['progress'] > 0.3
    assert m['mpc_failures'] == 0
