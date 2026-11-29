import math

import numpy as np

from ball_dribble.kick import predict_robust, predict_roll, roll_distance
from ball_dribble.obstacles import Obstacle
from ball_dribble.physics import BallParams


def test_free_roll_matches_closed_form():
    prm = BallParams()
    r = predict_roll((0.0, 0.0), (1.0, 0.0), prm=prm, dt=0.002)
    d = float(np.hypot(*r['rest']))
    assert abs(d - roll_distance(1.0, prm.roll_decel)) < 0.02
    assert abs(r['t_rest'] - 1.0 / prm.roll_decel) < 0.1


def test_obstacle_hit_and_target():
    o = Obstacle('circle', 1.0, 0.0, radius=0.1)
    r = predict_roll((0.0, 0.0), (1.0, 0.0), obstacles=[o])
    assert r['obstacle_hits'] >= 1 and r['rest'][0] < 0.9
    r = predict_roll((0.0, 0.0), (1.0, 0.0), target=((1.2, 0.0), 0.35), prm=BallParams(roll_decel=0.35))   # rests at 1.43 m
    assert r['t_target'] is not None and r['rest_in_target']


def test_robust_set():
    nom, per = predict_robust((0.0, 0.0), 1.0, 0.0)
    assert len(per) == 8
    d = [float(np.hypot(*q['rest'])) for q in per]
    assert min(d) < float(np.hypot(*nom['rest'])) < max(d)
