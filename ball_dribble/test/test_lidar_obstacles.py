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


# ---- real-car robustness (CAR_DETECTOR, 2026-12-02: the real LiDAR sees the ball; people walk by; pose error) ----
from ball_dribble.lidar_obstacles import CAR_DETECTOR, DetectorParams  # noqa: E402


def _car_det(walls, **kw):
    return LidarObstacleDetector(walls, DetectorParams(**{**CAR_DETECTOR, **kw}))


def test_ball_in_the_scan_is_not_an_obstacle():
    """The ball 1-2 m ahead (the car pushes it along): the default detector makes it an obstacle when the ball estimate
    is a bit off; with the car settings it never is, even without any ball estimate (min_width)."""
    rng = np.random.default_rng(2)
    walls = Corridor()
    for det, expect_obstacle in ((LidarObstacleDetector(walls), True), (_car_det(walls), False)):
        found = []
        for k, x in enumerate(np.arange(0.0, 2.0, 0.05)):
            ball = Obstacle('circle', x + 1.2, 0.05, radius=0.0335)
            pose = (x, 0.0, 0.0)
            r = simulate_scan(pose, walls, [ball], 0.0, det.lidar, rng)
            est = (ball.x + 0.2, ball.y)                                         # ball estimate 0.2 m off
            found = det.update(r, scan_angles(det.lidar), pose, est)
        assert (len(found) > 0) == expect_obstacle


def test_walking_person_is_not_a_static_obstacle():
    """A person walking across is not left behind as a smeared static obstacle.  With the moving zones (the old car
    settings) the person is dropped altogether; with the car settings since E40 (no zones, oversized tracks restart from
    their latest detection) they are an obstacle where they are NOW, never a wide smear across the corridor."""
    rng = np.random.default_rng(3)
    walls = Corridor()
    for kw in (dict(moving_zone_scans=40, large_reseed=False), {}):
        det = _car_det(walls, **kw)
        found = []
        for k in range(60):                                                      # 0.15 m leg walking across at 1 m/s
            leg = Obstacle('circle', 3.0, -0.8 + k * 0.025, radius=0.07)
            found = det.update(simulate_scan((0.0, 0.0, 0.0), walls, [leg], 0.0, det.lidar, rng), scan_angles(det.lidar),
                               (0.0, 0.0, 0.0))
        if kw:
            assert found == []
        else:
            assert all(o.radius <= det.p.max_track_radius for o in found)
            # every reported circle covers the leg's latest position: nothing is left behind on its path
            assert all(math.hypot(o.x - leg.x, o.y - leg.y) < o.radius + leg.radius for o in found), found
    # a static obstacle is still found with the car settings
    det = _car_det(walls)
    o = Obstacle('circle', 3.0, 0.3, radius=0.1)
    assert len(drive(det, [o], np.arange(0, 1.0, 0.1), rng)) == 1


def test_pose_error_does_not_make_wall_obstacles_at_range():
    """Pose yaw 0.02 rad off: far wall points land > wall_reject from the walls (phantom obstacles with the old
    settings); the range-dependent rejection keeps them walls."""
    rng = np.random.default_rng(4)
    walls = Corridor()
    n_old = n_car = 0
    for det, name in ((LidarObstacleDetector(walls), 'old'), (_car_det(walls), 'car')):
        for x in np.arange(0, 2.0, 0.1):
            true = (x, 0.0, 0.0)
            r = simulate_scan(true, walls, [], 0.0, det.lidar, rng)
            found = det.update(r, scan_angles(det.lidar), (x, 0.0, 0.02))
        if name == 'old':
            n_old = len(det.tracks)
        else:
            n_car = len(found)
    assert n_car == 0


def test_obstacle_behind_the_held_ball_is_found():
    """The held ball 0.28 m ahead of the LiDAR shadows ~14 deg straight ahead; an obstacle behind it shows only as
    narrow slivers at the shadow's edges.  min_width must not reject those (E29: collisions at 1.5 m/s)."""
    rng = np.random.default_rng(5)
    walls = Corridor()
    det = _car_det(walls)
    o = Obstacle('circle', 3.0, 0.3, radius=0.12)      # only a 6-11 cm sliver outside the ball's shadow at 2.6-3 m
    found = []
    for x in np.arange(0.0, 0.4, 0.05):
        ball = Obstacle('circle', x + 0.28, 0.0, radius=0.0335)              # held ball (inside car_exclude)
        r = simulate_scan((x, 0.0, 0.0), walls, [o, ball], 0.0, det.lidar, rng)
        found = det.update(r, scan_angles(det.lidar), (x, 0.0, 0.0), (ball.x, ball.y))
    assert len(found) == 1 and math.hypot(found[0].x - o.x, found[0].y - o.y) < 0.2
    assert det.stats['narrow'] == 0


def test_confirmed_obstacle_is_kept_when_only_a_sliver_is_visible():
    rng = np.random.default_rng(6)
    walls = Corridor()
    det = _car_det(walls)
    o = Obstacle('circle', 3.0, 0.5, radius=0.12)
    drive(det, [o], np.arange(0.0, 0.5, 0.05), rng)                            # confirmed while fully visible
    assert len(det.obstacles()) == 1
    for x in np.arange(0.5, 1.5, 0.05):                                        # a wall-like blocker hides most of it
        blocker = Obstacle('box', 2.2, 0.38, hx=0.05, hy=0.12)
        r = simulate_scan((x, 0.0, 0.0), walls, [o, blocker], 0.0, det.lidar, rng)
        det.update(r, scan_angles(det.lidar), (x, 0.0, 0.0))
    assert any(math.hypot(q.x - o.x, q.y - o.y) < 0.2 for q in det.obstacles())


# ---- obstacle memory (2026-12-04, owner: "if a newer scan shows no obstacle where one was remembered, remove it") ----
def test_seen_through_obstacle_is_cleared_quickly():
    """A remembered obstacle whose place the scan now sees through (it moved, a person walked on) is dropped within
    clear_scans scans, although a detection nearby (a second object 0.4 m away) keeps resetting the plain `forget` count."""
    rng = np.random.default_rng(3)
    walls = Corridor()
    a, b = Obstacle('circle', 3.0, 0.3, radius=0.15), Obstacle('circle', 3.0, -0.25, radius=0.08)
    for clear, expect in ((0, 2), (3, 1)):
        det = _car_det(walls, clear_scans=clear, stale_time=0.0)
        drive(det, [a, b], [0.0] * 6, rng)
        assert len(det.obstacles()) == 2
        found = drive(det, [b], [0.0] * 5, rng)                                  # a is gone: 5 scans of free space
        assert len(found) == expect, (clear, found)
        if clear:
            assert abs(found[0].y - b.y) < 0.1                                   # the one that is still there stays


def test_hidden_obstacle_is_not_cleared():
    """An obstacle hidden behind a nearer object is not 'seen through': it stays remembered."""
    rng = np.random.default_rng(4)
    walls = Corridor()
    far, near = Obstacle('circle', 4.0, 0.0, radius=0.15), Obstacle('circle', 1.5, 0.0, radius=0.25)
    det = _car_det(walls)
    drive(det, [far], [0.0] * 6, rng)
    assert len(det.obstacles()) == 1
    found = drive(det, [far, near], [0.0] * 40, rng)                            # near one now hides the far one
    assert any(abs(o.x - 4.0) < 0.3 for o in found)


def test_stale_obstacle_behind_the_car_is_dropped():
    rng = np.random.default_rng(5)
    walls = Corridor()
    o = Obstacle('circle', 1.5, 0.4, radius=0.12)
    det = _car_det(walls, stale_time=1.0)                                       # 40 scans/s: 1 s = 40 scans
    drive(det, [o], [0.0] * 6, rng)
    assert len(det.obstacles()) == 1
    lid, ang = det.lidar, scan_angles(det.lidar)
    pose = (5.0, 0.0, 0.0)                                                      # 3.5 m past it: behind, out of view
    for _ in range(30):
        det.update(simulate_scan(pose, walls, [o], 0.0, lid, rng), ang, pose)
    assert len(det.obstacles()) == 1                                            # < 1 s: kept
    for _ in range(20):
        det.update(simulate_scan(pose, walls, [o], 0.0, lid, rng), ang, pose)
    assert det.obstacles() == []
