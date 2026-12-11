"""E46 (Bonus, simulation only): the hybrid kick controller's new pieces.  Defaults must keep the previous behaviour."""
import math
from dataclasses import replace

import numpy as np

from ball_dribble.ball_control import Config, LaunchPath, PathRef
from ball_dribble.kick import _decide_at_catch, _runup, kick_decision, predict_roll, predict_roll_batch
from ball_dribble.physics import BallParams
from ball_dribble.push_mpc import MPCConfig, TrackingMPC
from ball_dribble.scenarios import MAPS, load_walls


def _levine():
    cfg = Config(path_file=MAPS['levine2nd']['path'])
    return cfg, PathRef(cfg), load_walls('levine2nd')


def test_batch_roll_equals_scalar_roll():
    _, path, walls = _levine()
    prm = BallParams()
    P, V, E = [], [], []
    for s in (5.0, 25.0):
        xy, yaw = path.at(s)[:2]
        for dh, ew in ((-0.2, 0.55), (0.0, 0.6), (0.3, 0.55)):
            P.append(xy)
            V.append((2.5 * math.cos(yaw + dh), 2.5 * math.sin(yaw + dh)))
            E.append(ew)
    batch = predict_roll_batch(P, V, walls, (), prm, e_wall=E, dt=0.01, t_max=8.0)
    for p, v, e, b in zip(P, V, E, batch):
        ref = predict_roll(p, v, walls, (), replace(prm, e_wall=e), dt=0.01, t_max=8.0)
        assert len(ref['traj']) == len(b['traj'])
        assert np.allclose(ref['traj'], b['traj'], atol=1e-9)
        assert ref['wall_hits'] == b['wall_hits'] and abs(ref['t_rest'] - b['t_rest']) < 1e-9


def test_new_config_fields_default_off():
    c = Config()
    assert not c.kick_launch and not c.kick_follow_pred and not c.kick_no_bounce
    assert c.kick_lat_tol == 0.0 and c.kick_catch_wall == 0.0 and c.kick_fail_cost == 0.0
    assert c.kick_v_options == 1 and c.kick_screen == 0 and c.kick_offsets_far == 0.0 and c.kick_release_window == 0.0


def test_runup_release_speed_cap_and_feasibility():
    cfg, path, _ = _levine()
    path = PathRef(replace(cfg, max_speed=3.0, chase_speed=3.0, chase_lat_accel=3.0))
    s0, s_r = 12.0, 26.0                                         # on the long straight
    t_free, v_free, ok = _runup(path, s0, s_r, 1.0, 2.0, 3.0)
    t_cap, v_cap, ok_cap = _runup(path, s0, s_r, 1.0, 2.0, 3.0, v_release_cap=1.2, release_mu=0.1)
    assert ok and ok_cap and v_cap <= 1.2 + 1e-9 < v_free
    _, _, ok_far = _runup(path, s0, s0 + 1.0, 2.5, 2.0, 3.0, v_release_cap=0.5, release_mu=0.1)
    assert not ok_far                                            # 1 m is too short to slow the held ball from 2.5 to 0.5


def test_launch_path_is_straight_and_brakes_after_the_release():
    _, path, _ = _levine()
    xy_r, yaw_r = path.at(20.0)[:2]
    lp = LaunchPath(path, 20.0, xy_r, yaw_r, brake=4.0)
    assert np.allclose(lp.at(15.0)[0], path.at(15.0)[0])         # before the release: the path itself
    xy, yaw, kap, v = lp.at(22.0)
    assert np.allclose(xy, np.asarray(xy_r) + 2.0 * np.array([math.cos(yaw_r), math.sin(yaw_r)]))
    assert yaw == yaw_r and kap == 0.0
    v_r = path.at(20.0)[3]
    assert abs(v - math.sqrt(max(v_r ** 2 - 2 * 4.0 * 2.0, 0.0))) < 1e-9
    assert lp.length == path.length and lp.x_b == path.x_b     # everything else is the wrapped path's


def test_mpc_free_after_release_step():
    mpc = TrackingMPC(MPCConfig(ball_hold=True, max_brake=3.0, hold_decel=0.2, horizon=10, solver='CLARABEL'))
    ctrl = np.vstack((np.zeros(10), np.zeros(10)))
    mpc.free_from = 4
    mpc._linearize(np.array([0.0, 0.0, 2.0, 0.0]), ctrl, (), 0.0, None)
    a = np.asarray(mpc.amin.value)
    assert np.allclose(a[:4], -0.2) and np.allclose(a[4:], -3.0)
    assert np.allclose(np.asarray(mpc.Wd.value)[4:], 0.0)        # no held-ball yaw-rate limit after the release
    mpc.free_from = None
    mpc._linearize(np.array([0.0, 0.0, 2.0, 0.0]), ctrl, (), 0.0, None)
    assert np.allclose(np.asarray(mpc.amin.value), -0.2)


def test_expected_cost_decision_counts_failures():
    cfg, path, walls = _levine()
    xy, yaw = path.at(14.0)[:2]
    common = dict(walls=walls, prm=BallParams(), e_walls=(0.56,), accel=2.0, margin=0.0, heading_tol=0.05,
                  catch_wall=0.2, catch_angle=0.4, catch_e=0.6)
    d_hard = kick_decision(path, xy, (2.0 * math.cos(yaw), 2.0 * math.sin(yaw)), 13.5, 2.0, **common)
    d_exp = kick_decision(path, xy, (2.0 * math.cos(yaw), 2.0 * math.sin(yaw)), 13.5, 2.0, fail_cost=15.0,
                          min_success=0.3, **common)
    assert 'success' in d_exp
    if math.isfinite(d_hard['J_kick']):                          # all caught: expected = mean <= worst case
        assert d_exp['J_kick'] <= d_hard['J_kick'] + 1e-9
    # a sample that is never caught costs dribbling + fail_cost in the mean
    out = dict(kick=False, J_dribble=math.nan, J_kick=math.nan, reason='', preds=[])
    r_ok = predict_roll(xy, (1.0 * math.cos(yaw), 1.0 * math.sin(yaw)), walls, (), BallParams(), dt=0.01, t_max=10.0)
    nrm = np.array([-math.sin(yaw), math.cos(yaw)])
    q = np.asarray(xy, float)
    while float(walls.dist(*q)) > 0.08:                          # a resting point against the wall beside the path
        q = q + 0.02 * nrm
    r_bad = dict(r_ok, traj=np.array([q, q]), t_rest=0.0, rest=q, obstacle_hits=0)
    s_b = float(path.project(np.asarray(xy, float))[0])
    args = (path, None, s_b, 13.5, 1.0, walls, BallParams(), None, None, 2.0, 0.5, 0.6, 0.0, 0.5, 0.0, 0.4, 0.0)
    hard = _decide_at_catch(dict(out), *args[:1], [r_ok, r_bad], *args[2:], catch_wall=0.2)
    assert not hard['kick'] and ('caught' in hard['reason'] or 'catchable' in hard['reason'])
    res = _decide_at_catch(dict(out), *args[:1], [r_ok, r_bad], *args[2:], catch_wall=0.2, fail_cost=15.0, min_success=0.5)
    assert res['success'] == 0.5
    assert math.isfinite(res['J_kick']) and res['J_kick'] > res['J_dribble'] / 2 + 15.0 / 2 - 1e-6
