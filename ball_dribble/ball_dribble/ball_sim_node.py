#!/usr/bin/env python3
"""ROS 2 node: a simulated ball (and D435-like camera) for f1tenth_gym_ros, which has no ball of its own.

  subscribes  /ego_racecar/odom        car pose from the gym (see odom_offset_x below)
              /map                     walls the ball bounces off
              /clicked_point           rviz "Publish Point": put the ball there (at rest)
  publishes   /ball/position           geometry_msgs/PointStamped, ball centre in the car frame (frame "rear_axle"),
                                       what ball_detector_node would publish (blind zone, field of view, noise, delay, walls block sight)
              ~/truth                  PointStamped, true ball position in the map frame
              ~/marker                 Marker, the ball in rviz (green = touching the scoop)

The ball is a rolling disc with constant deceleration; the car carries the same channel scoop as the controller
assumes (ball_dribble/physics.py). The gym itself does not know about the ball or the scoop: only the ball sees them.

Parameters: ball_roll_decel (truth, make it different from the controller's value to test robustness), scoop_kind,
max_odom_gap (the ball is stepped on every odom message by the gap since the previous one, but at most this long [s]),
odom_offset_x (how far ahead of the rear axle the gym odom point is; gym_ros reports roughly the centre of mass, ~0.17 m),
start_ahead (spawn the ball this far ahead of the rear axle on the first odom), camera_* values.

Obstacles (optional): obstacle_file = a scenario JSON (scenarios.py) or a list of obstacles.  The ball bounces off them,
they block the camera's line of sight, they move on the sim clock (time since the first odom, as in the scenario), and
they are published as visualization_msgs/MarkerArray ~/obstacles (what ball_push_node's obstacle_topic can listen to).
~/car_collision (std_msgs/Bool) is true while the car outline overlaps an obstacle.  ball_x / ball_y (map frame) put the
ball there at the start instead of in the scoop.
"""
import math
from collections import deque

import numpy as np
import rclpy
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:                                       # stubbed rclpy (mock_ros_test) or an older ROS 2
    class ExternalShutdownException(Exception):
        pass
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker

from ball_dribble.mapwalls import MapWalls
from ball_dribble.obstacles import ObstacleSet, World, ball_obstacle_contact, car_outline, exact_clearance
from ball_dribble.physics import (BallParams, Camera, CameraParams, ball_step, car_to_world, car_velocity_field,
                                  make_scoop, rider_x, wrap, BODY_FRONT, BODY_REAR, HALF_WIDTH)
from ball_dribble.ros_obstacles import fill_marker, load_obstacles


class BallSimNode(Node):
    def __init__(self):
        super().__init__('ball_sim_node')
        params = dict(odom_topic='/ego_racecar/odom', map_topic='/map', ball_topic='/ball/position', global_frame='map',
                      odom_offset_x=0.17, scoop_kind='channel', ball_roll_decel=0.187, ball_e_wall=0.563, ball_wall_tangential=0.598, ball_radius=0.033,
                      start_ahead=0.0, physics_rate=200.0, camera_rate=30.0, camera_x=0.295, camera_min_range=0.20, camera_z=0.175, camera_pitch_deg=19.0, camera_hfov_deg=55.2, camera_vfov_deg=42.8,
                      camera_latency=0.07, camera_p_detect=0.97, max_odom_gap=0.025, seed=0,
                      obstacle_file='', ball_x=float('nan'), ball_y=float('nan'))
        for k, v in params.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in params}
        self.prm = BallParams(radius=float(self.p['ball_radius']), roll_decel=float(self.p['ball_roll_decel']),
                              e_wall=float(self.p['ball_e_wall']), wall_tangential=float(self.p['ball_wall_tangential']))
        self.scoop = make_scoop(str(self.p['scoop_kind']))
        self.camera = Camera(CameraParams(x=float(self.p['camera_x']), min_range=float(self.p['camera_min_range']),
                                          z=float(self.p['camera_z']), pitch=math.radians(float(self.p['camera_pitch_deg'])),
                                          fov=math.radians(0.5 * float(self.p['camera_hfov_deg'])),
                                          vfov=math.radians(0.5 * float(self.p['camera_vfov_deg'])),
                                          latency=float(self.p['camera_latency']), p_detect=float(self.p['camera_p_detect']),
                                          rate=float(self.p['camera_rate'])), seed=int(self.p['seed']))
        self.walls = None
        self.odom_stamp = None    # header stamp of the last odom [s]
        self.odom = None          # (t_rx, x, y, yaw, v, yaw_rate) with (x, y) already at the rear axle
        self.ball = None          # world position
        self.vel = np.zeros(2)
        self.touch = False
        self.pending = deque()    # (release_time, capture_time, (x, y))
        self.last_step = None
        self.obstacles = ObstacleSet(load_obstacles(str(self.p['obstacle_file'])) if self.p['obstacle_file'] else [])
        self.outline = car_outline(self.scoop)
        self.t_first = None                                     # odom stamp of the first message: obstacle clock zero
        self.pub = self.create_publisher(PointStamped, self.p['ball_topic'], 1)
        self.truth_pub = self.create_publisher(PointStamped, '~/truth', 1)
        self.marker_pub = self.create_publisher(Marker, '~/marker', 1)
        self.obstacle_pub = self.collision_pub = None
        if len(self.obstacles):
            from std_msgs.msg import Bool
            from visualization_msgs.msg import MarkerArray
            self._MarkerArray, self._Bool = MarkerArray, Bool
            self.obstacle_pub = self.create_publisher(MarkerArray, '~/obstacles', 1)
            self.collision_pub = self.create_publisher(Bool, '~/car_collision', 1)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, self.p['odom_topic'], self.odom_callback, qos)
        map_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, self.p['map_topic'], self.map_callback, map_qos)
        self.create_subscription(PointStamped, '/clicked_point', self.clicked_callback, 10)
        self.create_timer(1.0 / float(self.p['camera_rate']), self.camera_callback)
        self.get_logger().info(f'ball_sim_node ready ({len(self.obstacles)} obstacles): waiting for the map and the first odom')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def map_callback(self, msg):
        self.walls = MapWalls(msg)
        self.get_logger().info('map received: ball walls are on')

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        off = float(self.p['odom_offset_x'])
        x = msg.pose.pose.position.x - off * math.cos(yaw)
        y = msg.pose.pose.position.y - off * math.sin(yaw)
        self.odom = (self.now(), x, y, yaw, float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        prev, self.odom_stamp = self.odom_stamp, stamp
        if self.t_first is None:
            self.t_first = stamp
        if self.ball is not None and prev is not None:
            # The ball lives on the gym's clock: it is stepped here, with the pose this message carries, never with a pose
            # extrapolated from an old message.  When the gym (or this machine) stalls the car does not move on (one step over a
            # stall of half a second), so the ball must not roll on either: a gap counts for at most max_odom_gap.  (A ball stepped
            # on a wall clock rolled ahead of the stalled scoop and slid out of it.)
            self.advance(min(max(stamp - prev, 1e-4), float(self.p['max_odom_gap'])))
        if self.ball is None:                                   # first odom: put the ball in front of the scoop
            xb = rider_x(self.scoop, self.prm.radius) + float(self.p['start_ahead'])
            self.ball = np.array([x + xb * math.cos(yaw), y + xb * math.sin(yaw)])
            if math.isfinite(float(self.p['ball_x'])) and math.isfinite(float(self.p['ball_y'])):
                self.ball = np.array([float(self.p['ball_x']), float(self.p['ball_y'])])
            self.vel = np.zeros(2)

    def clicked_callback(self, msg):
        self.ball = np.array([msg.point.x, msg.point.y], float)
        self.vel = np.zeros(2)
        self.pending.clear()
        self.get_logger().info(f'ball placed at ({msg.point.x:.2f}, {msg.point.y:.2f})')

    def car_pose_now(self):
        """The pose of the last odom message (the ball and the camera use the same pose, so they stay consistent)."""
        t0, x, y, yaw, v, w = self.odom
        return (x, y, yaw), v, w

    def obstacle_time(self):
        return 0.0 if (self.t_first is None or self.odom_stamp is None) else self.odom_stamp - self.t_first

    def advance(self, dt):
        pose, v, w = self.car_pose_now()
        self.ball, self.vel, touching = ball_step(self.ball, self.vel, dt, self.prm, car_to_world(pose, self.scoop),
                                                  car_velocity_field(pose, v, w), self.walls)
        if len(self.obstacles):
            self.ball, self.vel, _, _ = ball_obstacle_contact(self.ball, self.vel, self.prm, self.obstacles, self.obstacle_time())
        self.touch = bool(touching)

    def camera_callback(self):
        if self.odom is None or self.ball is None:
            return
        t = self.now()
        pose, _, _ = self.car_pose_now()
        sight = self.walls
        if len(self.obstacles):
            sight = World(self.walls, self.obstacles, self.obstacle_time())   # obstacles block the line of sight too
            self.publish_obstacles(pose)
        z = self.camera.sense(pose, self.ball, self.prm.radius, sight)
        if z is not None:
            self.pending.append((t + self.camera.prm.latency, t, z))
        while self.pending and self.pending[0][0] <= t:
            _, tc, z = self.pending.popleft()
            msg = PointStamped()
            msg.header.stamp = rclpy.time.Time(nanoseconds=int(tc * 1e9)).to_msg()
            msg.header.frame_id = 'rear_axle'
            msg.point.x, msg.point.y, msg.point.z = float(z[0]), float(z[1]), float(self.prm.radius)
            self.pub.publish(msg)
        tr = PointStamped()
        tr.header.stamp = self.get_clock().now().to_msg()
        tr.header.frame_id = self.p['global_frame']
        tr.point.x, tr.point.y, tr.point.z = float(self.ball[0]), float(self.ball[1]), float(self.prm.radius)
        self.truth_pub.publish(tr)
        m = Marker()
        m.header.frame_id, m.header.stamp = self.p['global_frame'], tr.header.stamp
        m.ns, m.id, m.type, m.action = 'ball_truth', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = tr.point.x, tr.point.y, tr.point.z
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.2
        m.color.a = 1.0
        m.color.r, m.color.g, m.color.b = (0.0, 1.0, 0.0) if self.touch else (1.0, 0.5, 0.0)
        self.marker_pub.publish(m)
        self.publish_scene(pose, tr.header.stamp)

    def publish_scene(self, pose, stamp):
        """~/scene (MarkerArray, map frame) for Foxglove: car body, scoop, and the true ball (real size + a translucent
        0.25 m halo so it can be found when zoomed out)."""
        try:
            from geometry_msgs.msg import Point
        except ImportError:                                  # stubbed ROS (tests)
            return
        if not hasattr(self, 'scene_pub'):
            from visualization_msgs.msg import MarkerArray
            self._SceneArray = MarkerArray
            self.scene_pub = self.create_publisher(MarkerArray, '~/scene', 1)
        x, y, yaw = pose
        frame = self.p['global_frame']

        def mk(ns, typ, r, g, b, a=1.0):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = ns, 0, typ, Marker.ADD
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
            return m
        body = mk('car_body', Marker.CUBE, 0.2, 0.4, 0.9, 0.8)
        cx = 0.5 * (BODY_FRONT + BODY_REAR)
        body.pose.position.x, body.pose.position.y, body.pose.position.z = x + cx * math.cos(yaw), y + cx * math.sin(yaw), 0.06
        body.pose.orientation.z, body.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        body.scale.x, body.scale.y, body.scale.z = BODY_FRONT - BODY_REAR, 2 * HALF_WIDTH, 0.10
        scoop = mk('car_scoop', Marker.LINE_STRIP, 0.95, 0.95, 0.95)
        scoop.scale.x = 0.02
        sw = car_to_world(pose, self.scoop)
        scoop.points = [Point(x=float(q[0]), y=float(q[1]), z=0.04) for q in sw]
        ball = mk('ball', Marker.SPHERE, *((0.0, 1.0, 0.0) if self.touch else (1.0, 0.5, 0.0)))
        ball.pose.position.x, ball.pose.position.y, ball.pose.position.z = float(self.ball[0]), float(self.ball[1]), self.prm.radius
        ball.scale.x = ball.scale.y = ball.scale.z = 2 * self.prm.radius
        halo = mk('ball_halo', Marker.SPHERE, *((0.0, 1.0, 0.0) if self.touch else (1.0, 0.5, 0.0)), 0.3)
        halo.pose = ball.pose
        halo.scale.x = halo.scale.y = halo.scale.z = 0.25
        arr = self._SceneArray()
        arr.markers = [body, scoop, ball, halo]
        self.scene_pub.publish(arr)


    def publish_obstacles(self, pose):
        t_obs = self.obstacle_time()
        arr = self._MarkerArray()
        stamp = self.get_clock().now().to_msg()
        arr.markers = [fill_marker(Marker(), o, t_obs, i, self.p['global_frame'], stamp) for i, o in enumerate(self.obstacles)]
        self.obstacle_pub.publish(arr)
        hit = exact_clearance(pose, self.outline, self.obstacles, t_obs) < 0.0
        self.collision_pub.publish(self._Bool(data=bool(hit)))
        if hit:
            self.get_logger().warning('car outline overlaps an obstacle', throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = BallSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C / launch shutdown: not an error
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
