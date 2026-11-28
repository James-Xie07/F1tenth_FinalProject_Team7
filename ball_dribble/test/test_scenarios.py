"""Scenario generator: reproducibility, exclusion zones, feasibility labels (no ROS)."""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble.obstacles import Obstacle, ObstacleSet, car_outline, exact_clearance
from ball_dribble.physics import make_scoop
from ball_dribble.scenarios import FAMILIES, Scenario, base_path, generate, load_walls


def test_same_seed_same_scenario_and_seeds_differ():
    assert generate(4, 7).to_dict() == generate(4, 7).to_dict()
    assert generate(4, 7).to_dict() != generate(4, 8).to_dict()
    assert generate(0, 3, family='dynamic').to_dict() == generate(0, 3, family='dynamic').to_dict()


def test_levels_scale_difficulty_and_are_feasible():
    for lv in (1, 2, 3, 4, 5):
        for seed in range(3):
            sc = generate(lv, seed)
            assert sc.feasible, sc.name
            assert sc.feasibility['bottleneck'] >= 0.18
    n = [np.mean([len(generate(lv, s).obstacles) for s in range(3)]) for lv in (1, 2, 4)]
    assert n[0] < n[1] <= n[2] + 1
    assert any(o['vx'] or o['vy'] for s in range(3) for o in generate(5, s).obstacles)   # level 5 has moving obstacles
    assert all(not (o['vx'] or o['vy']) for s in range(3) for o in generate(2, s).obstacles)


def test_spawn_exclusion_zones_respected():
    walls = load_walls('levine2nd')
    out = car_outline(make_scoop('channel'))
    for fam in [None] + [f for f in FAMILIES if f not in ('near_vehicle', 'blocked')]:
        for seed in range(2):
            sc = generate(3 if fam is None else 0, seed, family=fam)
            obs = ObstacleSet(sc.obstacles)
            if not len(obs):
                continue
            assert exact_clearance(tuple(sc.car_pose), out, obs, 0.0) >= 0.06, sc.name
            assert float(obs.sdf(*sc.ball_xy, 0.0)) >= 0.033 + 0.15, sc.name
            assert float(obs.sdf(*sc.target_xy, 0.0)) >= sc.target_radius + 0.1, sc.name
            for o in obs:
                c = o.center(0.0)
                assert float(walls.dist(c[0], c[1])) > 0.0, sc.name             # centre in free space


def test_blocked_family_flagged_infeasible():
    for seed in range(3):
        sc = generate(0, seed, family='blocked')
        assert not sc.feasible and sc.feasibility['bottleneck'] < 0.17


def test_target_on_path_ahead_and_roundtrip(tmp_path):
    sc = generate(2, 5)
    bp = base_path(sc.map)
    s_t, e_t = bp.to_frenet(sc.target_xy)
    assert abs(e_t[0]) < 1e-6
    d = (sc.target_s - sc.start_s) % bp.length
    assert 10.0 < d < 17.0
    fn = tmp_path / 'scn.json'
    sc.save(fn)
    assert Scenario.load(fn).to_dict() == sc.to_dict()
