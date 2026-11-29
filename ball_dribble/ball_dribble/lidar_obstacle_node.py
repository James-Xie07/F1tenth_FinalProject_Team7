#!/usr/bin/env python3
"""ROS 2 node: detect obstacles with the LiDAR (anything the scan sees that is not a mapped wall) and publish them for
ball_push_node (its `obstacle_topic`).  The detection itself is lidar_obstacles.LidarObstacleDetector (ROS-free, tested
in the offline simulator with a simulated scan: `benchmark --perception lidar`).

  subscribes  /scan                       sensor_msgs/LaserScan
              /pf/pose/odom               nav_msgs/Odometry, particle-filter pose (of the LiDAR, odom_is_laser_pose: true)
              /map                        nav_msgs/OccupancyGrid (transient local): the walls that are NOT obstacles
              /ball_push_node/ball        visualization_msgs/Marker: the ball estimate (its scan points are ignored)
  publishes   /lidar_obstacles            visualization_msgs/MarkerArray (map frame; DELETEALL + one CYLINDER per obstacle)

Obstacles must be tall enough to cross the LiDAR's scan plane.  Static obstacles are remembered once confirmed and
dropped when they should be visible but are not seen for `forget` scans (an obstacle that was moved).

    ros2 run ball_dribble lidar_obstacle_node
    (or: ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true)
"""
import math
import sys
from dataclasses import fields

import rclpy
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:                                       # stubbed rclpy (mock_ros_test) or an older ROS 2
    class ExternalShutdownException(Exception):
        pass
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np

from ball_dribble.lidar_obstacles import DetectorParams, LidarObstacleDetector, LidarParams
from ball_dribble.mapwalls import MapWalls
from ball_dribble.ros_obstacles import fill_marker


class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_node')
        det_defaults = {f.name: f.default for f in fields(DetectorParams)}
        ros_defaults = dict(scan_topic='/scan', odom_topic='/pf/pose/odom', map_topic='/map', ball_topic='/ball_push_node/ball',
                            output_topic='/lidar_obstacles', global_frame='map', odom_is_laser_pose=True, lidar_offset_x=0.275,
                            lidar_offset_y=0.0, lidar_yaw=0.0, pose_timeout=0.3,
                            max_scan_rate=0.0)   # process at most this many scans per second (0 = all; the gym sends 250 Hz)
        for k, v in {**det_defaults, **ros_defaults}.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in {**det_defaults, **ros_defaults}}
        self.det_prm = DetectorParams(**{k: type(det_defaults[k])(self.p[k]) for k in det_defaults})
        self.detector = None
        self.pose = None              # (t, x, y, yaw) of the LiDAR in the map
        self.ball = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, self.p['output_topic'], 1)
        self.create_subscription(OccupancyGrid, self.p['map_topic'], self.map_callback, map_qos)
        self.create_subscription(Odometry, self.p['odom_topic'], self.odom_callback, qos)
        self.create_subscription(Marker, self.p['ball_topic'], self.ball_callback, qos)
        self.create_subscription(LaserScan, self.p['scan_topic'], self.scan_callback, qos)
        self.get_logger().info('lidar_obstacle_node: waiting for /map, pose and scans')

    @staticmethod
    def stamp_to_s(st):
        return st.sec + st.nanosec * 1e-9

    def map_callback(self, msg):
        self.detector = LidarObstacleDetector(MapWalls(msg), self.det_prm, LidarParams())
        self.get_logger().info('map received: %dx%d' % (msg.info.width, msg.info.height))

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if not self.p['odom_is_laser_pose']:                    # pose of the rear axle -> LiDAR pose
            x += math.cos(yaw) * self.p['lidar_offset_x'] - math.sin(yaw) * self.p['lidar_offset_y']
            y += math.sin(yaw) * self.p['lidar_offset_x'] + math.cos(yaw) * self.p['lidar_offset_y']
            yaw += self.p['lidar_yaw']
        self.pose = (self.stamp_to_s(msg.header.stamp), x, y, yaw)

    def ball_callback(self, msg):
        self.ball = (msg.pose.position.x, msg.pose.position.y) if msg.action == Marker.ADD else None

    def scan_callback(self, msg):
        if self.detector is None or self.pose is None:
            return
        t_scan = self.stamp_to_s(msg.header.stamp)
        rate = float(self.p['max_scan_rate'])
        if rate > 0:
            if t_scan < getattr(self, '_t_next', -1e18):
                return
            self._t_next = t_scan + 1.0 / rate - 1e-3
        if abs(t_scan - self.pose[0]) > self.p['pose_timeout'] and t_scan > 0 and self.pose[0] > 0:
            self.get_logger().warning('scan and pose are %.2f s apart: skipped' % (t_scan - self.pose[0]),
                                      throttle_duration_sec=2.0)
            return
        ranges = np.asarray(msg.ranges, float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        self.detector.lidar.range_min, self.detector.lidar.range_max = msg.range_min, msg.range_max
        self.detector.lidar.fov = float(angles[-1] - angles[0]) if len(angles) > 1 else self.detector.lidar.fov
        obs = self.detector.update(ranges, angles, self.pose[1:], self.ball)
        out = MarkerArray()
        clear = Marker()
        clear.header.frame_id, clear.header.stamp = self.p['global_frame'], msg.header.stamp
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        for oid, o in self.detector.obstacles_with_ids():
            m = Marker()
            fill_marker(m, o, 0.0, oid, self.p['global_frame'], msg.header.stamp)
            out.markers.append(m)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C / launch shutdown: not an error
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
