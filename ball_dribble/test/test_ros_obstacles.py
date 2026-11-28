"""Obstacle features of ball_push_node and ball_sim_node, with the stub ROS of mock_ros_test (no ROS needed)."""
import json
import math
import pathlib
import sys
import types
from importlib.util import find_spec
from unittest.mock import patch

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
import mock_ros_test as m                                                        # noqa: E402  (installs the stub ROS)
from mock_ros_test import ns, Clock, odom                                         # noqa: E402

# messages the original stub does not have
sys.modules['visualization_msgs.msg'].MarkerArray = lambda: types.SimpleNamespace(markers=[])
sys.modules['std_msgs.msg'].Bool = lambda data=False: ns(data=data)
sys.modules['geometry_msgs.msg'].Point = lambda x=0.0, y=0.0, z=0.0: ns(x=x, y=y, z=z)
m.Marker.LINE_STRIP, m.Marker.CYLINDER, m.Marker.CUBE = 4, 3, 1

import ball_dribble.ball_sim_node as bsn                                         # noqa: E402
from ball_dribble.obstacles import Obstacle                                     # noqa: E402
from ball_dribble.ros_obstacles import ObstacleTracker, fill_marker, load_obstacles, marker_to_obstacle   # noqa: E402
from ball_dribble.scenarios import generate                                      # noqa: E402

needs_solver = pytest.mark.skipif(not (find_spec('cvxpy') and find_spec('osqp')), reason='requires CVXPY and OSQP')


def test_marker_roundtrip_and_velocity_estimate(tmp_path):
    for o in (Obstacle('circle', 1.0, 2.0, radius=0.12), Obstacle('box', -1.0, 0.5, hx=0.2, hy=0.1, yaw=0.6)):
        mk = fill_marker(m.Marker(), o, 0.0, 3, 'map', None)
        q = marker_to_obstacle(mk)
        assert q.kind == o.kind and abs(q.x - o.x) < 1e-9 and abs(q.y - o.y) < 1e-9
        assert abs(q.bound_radius - o.bound_radius) < 1e-9 and (o.kind == 'circle' or abs(q.yaw - o.yaw) < 1e-9)
    tr = ObstacleTracker(alpha=1.0)
    mover = Obstacle('circle', 0.0, 0.0, radius=0.1, vx=0.3)
    for t in (0.0, 0.2, 0.4):
        tr.update([fill_marker(m.Marker(), mover, t, 0, 'map', None)], t)
    est = tr.obstacles(0.4)[0]
    assert abs(est.vx - 0.3) < 1e-6 and abs(est.center(0.9)[0] - 0.27) < 1e-6      # 0.12 at t=0.4, then 0.3 m/s
    sc = generate(2, 0)
    fn = tmp_path / 'scn.json'
    sc.save(fn)
    assert len(load_obstacles(str(fn))) == len(sc.obstacles)
    fn2 = tmp_path / 'obs.json'
    fn2.write_text(json.dumps([o.to_dict() for o in (mover,)]))
    assert load_obstacles(str(fn2))[0].vx == 0.3


@needs_solver
def test_push_node_obstacle_mode_uses_file_and_topic_and_publishes_plan(tmp_path):
    sc = generate(2, 0)
    fn = tmp_path / 'scn.json'
    sc.save(fn)
    overrides = {'push_controller': 'mpc', 'waypoint_file': str(ROOT / 'paths' / 'ball_path_levine2nd.csv'),
                 'odom_is_laser_pose': False, 'obstacle_mode': True, 'mpc_dt': 0.1, 'mpc_horizon_s': 2.0,
                 'mpc_solver': 'CLARABEL', 'obstacle_file': str(fn), 'obstacle_topic': '/obstacles',
                 'target_x': sc.target_xy[0], 'target_y': sc.target_xy[1]}

    def declare(node, name, value):
        node._params[name] = overrides.get(name, value)

    with patch.object(m.Node, 'declare_parameter', declare):
        node = m.bpn.BallPushNode()
    assert '/obstacles' in node.subs and '~/plan' in node.pubs
    assert len(node.static_obstacles) == len(sc.obstacles)
    assert node.pusher.target is not None
    from ball_dribble.scenarios import load_walls
    node.pusher.walls = load_walls('levine2nd')
    t = 1.0
    Clock.t = t
    node.odom_callback(odom(t, *sc.car_pose, 0.0))
    extra = Obstacle('circle', sc.ball_xy[0] + 3.0, sc.ball_xy[1], radius=0.1)
    node.subs['/obstacles'](ns(markers=[fill_marker(m.Marker(), extra, 0.0, 0, 'map', None)]))
    node.pusher.tracker._restart(t, np.asarray(sc.ball_xy), 0.015)
    node.pusher.tracker.has, node.pusher.tracker.last_seen = True, t
    node.control_callback()
    assert len(node.pusher.obstacles) == len(sc.obstacles) + 1
    assert node.pubs['/drive'].out and node.pubs['~/plan'].out
    assert len(node.pubs['~/plan'].out[-1].points) > 50


def test_sim_node_obstacles_bounce_ball_and_publish(tmp_path):
    wall = Obstacle('box', 1.2, 0.0, hx=0.05, hy=0.5)                           # a thin wall 1.2 m ahead of the rear axle
    fn = tmp_path / 'obs.json'
    fn.write_text(json.dumps({'obstacles': [wall.to_dict()]}))
    params = {'obstacle_file': str(fn), 'ball_x': 0.8, 'ball_y': 0.0}

    def declare(node, name, value):
        node._params[name] = params.get(name, value)

    with patch.object(m.Node, 'declare_parameter', declare):
        node = bsn.BallSimNode()

    class Open:
        def dist(self, x, y):
            return np.full(np.shape(x), 5.0)

        def grad(self, x, y):
            return np.zeros(np.shape(x)), np.zeros(np.shape(x))

        def sdist(self, x, y):
            return np.full(np.shape(x), 5.0)
    node.walls = Open()
    node.odom_callback(odom(0.0, 0.0, 0.0, 0.0, 0.0))
    assert abs(node.ball[0] - 0.8) < 1e-9                                       # placed by ball_x / ball_y
    node.vel = np.array([1.0, 0.0])                                             # roll it into the wall
    for k in range(1, 200):
        Clock.t = 0.005 * k
        node.odom_callback(odom(0.005 * k, 0.0, 0.0, 0.0, 0.0))
    assert node.vel[0] < 0 and node.ball[0] < 1.2 - 0.05                       # bounced back, never inside
    node.camera_callback()
    arr = node.pubs['~/obstacles'].out[-1]
    assert len(arr.markers) == 1 and arr.markers[0].type == 1
    assert node.pubs['~/car_collision'].out[-1].data is False
