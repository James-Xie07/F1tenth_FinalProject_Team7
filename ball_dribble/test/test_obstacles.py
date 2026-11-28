"""Obstacle geometry, motion, contact and collision checks (no ROS)."""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ball_dribble.obstacles import (Obstacle, ObstacleSet, World, _inside_polygon, ball_obstacle_contact, body_polygon,
                                    car_outline, exact_clearance, footprint_discs)
from ball_dribble.physics import BallParams, car_to_world, make_scoop


class OpenWalls:
    def dist(self, x, y):
        return np.full(np.shape(x), 5.0)

    def grad(self, x, y):
        return np.zeros(np.shape(x)), np.zeros(np.shape(x))


def test_sdf_circle_and_box():
    c = Obstacle('circle', 1.0, 2.0, radius=0.2)
    assert abs(float(c.sdf(1.5, 2.0)) - 0.3) < 1e-12
    assert float(c.sdf(1.0, 2.0)) == -0.2
    b = Obstacle('box', 0.0, 0.0, hx=0.3, hy=0.1, yaw=math.pi / 2)        # long side along y
    assert abs(float(b.sdf(0.0, 0.5)) - 0.2) < 1e-12
    assert abs(float(b.sdf(0.3, 0.0)) - 0.2) < 1e-12
    assert abs(float(b.sdf(0.0, 0.0)) + 0.1) < 1e-12
    assert abs(float(b.sdf(0.1 + 0.03, 0.3 + 0.04)) - 0.05) < 1e-12     # corner distance 3-4-5


def test_vectorised_sdf_matches_scalar():
    rng = np.random.default_rng(3)
    for o in (Obstacle('box', 0.3, -0.2, hx=0.2, hy=0.1, yaw=0.7, vx=0.3, vy=-0.1, t_span=2.0, t0=0.5),
              Obstacle('circle', 0.1, 0.2, radius=0.15, vx=-0.2)):
        x, y, t = rng.uniform(-1, 1, 50), rng.uniform(-1, 1, 50), rng.uniform(0, 6, 50)
        d, gx, gy = o.sdf_grad_vec(x, y, t)
        for i in range(50):
            assert abs(float(o.sdf(x[i], y[i], t[i])) - d[i]) < 1e-12
            g = o.sdf_grad(x[i], y[i], t[i])
            assert abs(g[0] - gx[i]) < 1e-12 and abs(g[1] - gy[i]) < 1e-12


def test_patrol_motion_reverses():
    o = Obstacle('circle', 0.0, 0.0, radius=0.1, vx=0.5, t_span=2.0, t0=1.0)
    np.testing.assert_allclose(o.center(0.5), [0.0, 0.0])                # waits until t0
    np.testing.assert_allclose(o.center(3.0), [1.0, 0.0])                # 2 s at 0.5 m/s
    np.testing.assert_allclose(o.center(4.0), [0.5, 0.0])                # coming back
    np.testing.assert_allclose(o.velocity(4.0), [-0.5, 0.0])
    np.testing.assert_allclose(o.center(5.0), [0.0, 0.0])
    np.testing.assert_allclose(o.centers([3.0, 4.0]), [[1.0, 0.0], [0.5, 0.0]])


def test_exact_clearance_matches_dense_sampling():
    out = car_outline(make_scoop('channel'))
    pts = np.vstack([np.linspace(a, b, max(2, int(np.hypot(*(b - a)) / 0.001))) for a, b in out])
    rng = np.random.default_rng(0)
    for _ in range(400):
        pose = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi))
        if rng.random() < 0.5:
            o = Obstacle('circle', rng.uniform(-1, 1.5), rng.uniform(-1, 1), radius=rng.uniform(0.05, 0.25))
        else:
            o = Obstacle('box', rng.uniform(-1, 1.5), rng.uniform(-1, 1), hx=rng.uniform(0.05, 0.25), hy=rng.uniform(0.05, 0.25),
                         yaw=rng.uniform(-3, 3))
        e = exact_clearance(pose, out, ObstacleSet([o]), 0.0)
        w = car_to_world(pose, pts)
        dense = float(o.sdf(w[:, 0], w[:, 1]).min())
        body = car_to_world(pose, body_polygon())
        inside = any(_inside_polygon(q[0], q[1], body) for q in o.corners()[:-1]) or _inside_polygon(o.x, o.y, body)
        assert (e < 0) == (dense < 0 or inside)
        if e > 0:
            assert abs(e - dense) < 1e-4


def test_footprint_discs_cover_outline():
    for scoop in (make_scoop('channel'), make_scoop('vnarrow', apex_x=0.51), make_scoop('v')):
        xs, rs = footprint_discs(scoop)
        pts = np.vstack([np.linspace(a, b, 60) for a, b in car_outline(scoop)])
        gap = np.min(np.hypot(pts[:, None, 0] - xs[None], pts[:, None, 1]) - rs[None], axis=1)
        assert gap.max() <= 1e-9
        assert rs.max() < 0.2                                            # tight enough for 0.55 m gates


def test_ball_bounces_off_static_and_is_pushed_by_moving_obstacle():
    prm = BallParams()
    o = Obstacle('circle', 0.0, 0.0, radius=0.1)
    p, v = np.array([0.12, 0.0]), np.array([-1.0, 0.0])                 # overlapping, moving in
    p, v, touch, impact = ball_obstacle_contact(p, v, prm, [o], 0.0)
    assert touch and impact > 0.9
    assert abs(np.hypot(*p) - (0.1 + prm.radius)) < 1e-9                 # pushed out to the surface
    assert v[0] > 0                                                      # reflected
    m = Obstacle('circle', 0.0, 0.0, radius=0.1, vx=0.5)                 # moving into a resting ball
    p, v = np.array([0.13, 0.0]), np.zeros(2)
    p, v, touch, _ = ball_obstacle_contact(p, v, prm, [m], 0.0)
    assert touch and v[0] > 0.4


def test_world_combines_walls_and_obstacles():
    w = World(OpenWalls(), [Obstacle('circle', 1.0, 0.0, radius=0.2)])
    assert abs(float(w.dist(np.array(1.5), np.array(0.0))) - 0.3) < 1e-12
    assert float(w.dist(np.array(10.0), np.array(0.0))) == 5.0
    assert float(w.dist(np.array(1.0), np.array(0.0))) == 0.0            # inside an obstacle reads as a wall
