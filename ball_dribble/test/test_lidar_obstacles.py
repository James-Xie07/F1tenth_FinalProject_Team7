import math

import numpy as np

from ball_dribble.lidar_obstacles import LidarObstacleDetector, LidarParams, scan_angles, simulate_scan
from ball_dribble.obstacles import Obstacle


class Corridor:                       # walls at y = +-1 (a straight 2 m corridor along x)
    def dist(self, x, y):
        return np.maximum(1.0 - np.abs(np.asarray(y, float)), 0.0)


def drive(det, obstacles, xs, rng):
    lid = det.lidar
    ang = scan_angles(lid)
    out = []
    for x in xs:
        pose = (x, 0.0, 0.0)
        r = simulate_scan(pose, det.walls, obstacles, 0.0, lid, rng)
        out = det.update(r, ang, pose)
    return out


def test_detects_obstacles_and_no_false_positives():
    rng = np.random.default_rng(0)
    walls = Corridor()
    det = LidarObstacleDetector(walls)
    assert drive(det, [], np.arange(0, 3, 0.1), rng) == []                       # empty corridor: nothing
    obs = [Obstacle('circle', 4.0, 0.3, radius=0.1), Obstacle('box', 6.0, -0.4, hx=0.15, hy=0.08, yaw=0.5)]
    det = LidarObstacleDetector(walls)
    found = drive(det, obs, np.arange(0, 3.5, 0.1), rng)
    assert len(found) == 2
    for o in obs:
        q = min(found, key=lambda q: math.hypot(q.x - o.x, q.y - o.y))
        c = o.corners(0.0) if o.kind == 'box' else np.array([[o.x + o.radius, o.y], [o.x - o.radius, o.y]])
        # the detected circle covers the obstacle (within a few cm)
        assert np.max(np.hypot(c[:, 0] - q.x, c[:, 1] - q.y) - q.radius) < 0.05


def test_moved_obstacle_is_forgotten_and_ids_are_stable():
    rng = np.random.default_rng(1)
    walls = Corridor()
    det = LidarObstacleDetector(walls)
    o = Obstacle('circle', 3.0, 0.0, radius=0.1)
    drive(det, [o], [0.0] * 5, rng)
    ids = [i for i, _ in det.obstacles_with_ids()]
    drive(det, [o], [0.1] * 5, rng)
    assert [i for i, _ in det.obstacles_with_ids()] == ids                      # same track id while it stays
    found = drive(det, [], [0.1] * 20, rng)                                     # obstacle removed, in plain view
    assert found == []
