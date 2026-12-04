#!/usr/bin/env python3
"""ROS 2 node: detect obstacles with the LiDAR (anything the scan sees that is not a mapped wall) and publish them for
ball_push_node (its `obstacle_topic`).  The detection itself is lidar_obstacles.LidarObstacleDetector (ROS-free, tested
in the offline simulator with a simulated scan: `benchmark --perception lidar`).

  subscribes  /scan                       sensor_msgs/LaserScan
              /pf/pose/odom               nav_msgs/Odometry, particle-filter pose (of the LiDAR, odom_is_laser_pose: true)
              /map                        nav_msgs/OccupancyGrid (transient local): the walls that are NOT obstacles
              /ball_push_node/ball        visualization_msgs/Marker: the ball estimate (its scan points are ignored)
  publishes   /lidar_obstacles            visualization_msgs/MarkerArray (map frame; DELETEALL + one CYLINDER per obstacle)
              ~/points                    visualization_msgs/Marker POINTS: the scan points that are NOT mapped wall
                                          (what the detector clusters; only while somebody subscribes)

Every `stats_period` s it logs: obstacles, scan points / non-wall points, wall residual (median distance of the scan
points near a wall to the map wall: a few cm = good localisation; >~0.08 m = the scan does not lie on the map ->
phantom obstacles), pose age at the scan, clusters rejected (narrow = ball-sized, large), tracks dropped (moving,
large, ball).  The pose is interpolated to the scan time from the last poses (`pose_interp`).

Obstacles must be tall enough to cross the LiDAR's scan plane.  Static obstacles are remembered once confirmed (so an
obstacle hidden behind the held ball or another obstacle is not forgotten) and dropped when (a) the scan sees through
where they were for `clear_scans` scans in a row (free space: the obstacle moved, a person walked on, a phantom), (b)
they should be visible but are not detected for `forget` scans, or (c) they were not detected for `stale_time` s and are
more than `stale_dist` away (out of view behind the car).

    ros2 run ball_dribble lidar_obstacle_node
    (or: ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true)
"""
import math
import sys
import time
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
                            max_scan_rate=0.0,   # process at most this many scans per second (0 = all; the gym sends 250 Hz)
                            pose_interp=True, scan_time_offset=0.0, stats_period=2.0)
        for k, v in {**det_defaults, **ros_defaults}.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in {**det_defaults, **ros_defaults}}
        self.det_prm = DetectorParams(**{k: type(det_defaults[k])(self.p[k]) for k in det_defaults})
        self.detector = None
        self.pose = None              # (t, x, y, yaw) of the LiDAR in the map
        self.pose_hist = []           # recent poses for the interpolation to the scan time
        self._st = dict(n=0, nonwall=0, resid=[], age=[], narrow=0, large=0, ball_pts=0, t_log=None)
        self.ball = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, self.p['output_topic'], 1)
        self.pts_pub = self.create_publisher(Marker, '~/points', 1)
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
        self.pose_hist.append(self.pose)
        if len(self.pose_hist) > 50:
            del self.pose_hist[:-50]

    def pose_at(self, t):
        """LiDAR pose at time t: interpolated between the two poses around t, extrapolated (<= 0.1 s) from the last two.
        The latest pose alone can be ~1 pose period off the scan: at 1 rad/s of yaw rate and 30 ms that is 0.03 rad,
        i.e. 15 cm at 5 m: wall points that land beyond wall_reject become phantom obstacles in every turn."""
        h = self.pose_hist
        if not self.p['pose_interp'] or len(h) < 2 or t <= 0:
            return self.pose[1:]
        i = len(h) - 1
        while i > 0 and h[i - 1][0] > t:
            i -= 1
        a, b = (h[i - 1], h[i]) if i > 0 else (h[0], h[1])
        if b[0] - a[0] < 1e-4:
            return b[1:]
        u = (t - a[0]) / (b[0] - a[0])
        u = min(max(u, -0.1 / (b[0] - a[0])), 1.0 + 0.1 / (b[0] - a[0]))
        dyaw = (b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi
        return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * dyaw)

    def ball_callback(self, msg):
        self.ball = (msg.pose.position.x, msg.pose.position.y) if msg.action == Marker.ADD else None

    def scan_callback(self, msg):
        if self.detector is None or self.pose is None:
            return
        t_scan = self.stamp_to_s(msg.header.stamp) + float(self.p['scan_time_offset'])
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
        pose = self.pose_at(t_scan)
        obs = self.detector.update(ranges, angles, pose, self.ball, t=t_scan)
        self._stats(t_scan, msg.header.stamp)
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

    def _stats(self, t_scan, stamp):
        st, ds = self._st, getattr(self.detector, 'stats', {})
        st['n'] += 1
        st['nonwall'] += ds.get('nonwall', 0)
        st['narrow'] += ds.get('narrow', 0)
        st['large'] += ds.get('large', 0)
        st['ball_pts'] += ds.get('ball_pts', 0)
        if math.isfinite(ds.get('wall_resid', math.nan)):
            st['resid'].append(ds['wall_resid'])
        st['age'].append(t_scan - self.pose[0])
        if self.pts_pub.get_subscription_count() > 0:
            from geometry_msgs.msg import Point
            m = Marker()
            m.header.frame_id, m.header.stamp = self.p['global_frame'], stamp
            m.ns, m.id, m.type, m.action = 'nonwall', 0, Marker.POINTS, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 1.0, 1.0
            m.points = [Point(x=float(q[0]), y=float(q[1]), z=0.05) for q in getattr(self.detector, 'last_points', [])]
            self.pts_pub.publish(m)
        now = time.monotonic()
        if st['t_log'] is None:
            st['t_log'] = now
        if now - st['t_log'] >= float(self.p['stats_period']) and st['n']:
            dr = getattr(self.detector, 'dropped', {})
            res = np.array(st['resid']) if st['resid'] else np.array([math.nan])
            self.get_logger().info(
                'scans %d | obstacles %d (tracks %d) | non-wall pts/scan %.1f, ball pts/scan %.1f | wall residual median '
                '%.3f p90 %.3f m | pose age at scan median %+.3f s | clusters rejected: narrow %d large %d | tracks dropped: '
                'moving %d large %d ball %d cleared (seen through / stale) %d' % (st['n'], len(self.detector.obstacles()), len(self.detector.tracks),
                                                 st['nonwall'] / st['n'], st['ball_pts'] / st['n'], np.nanmedian(res),
                                                 np.nanpercentile(res, 90), float(np.median(st['age'])), st['narrow'],
                                                 st['large'], dr.get('moving', 0), dr.get('large', 0), dr.get('ball', 0),
                                                 dr.get('cleared', 0)))
            self._st = dict(n=0, nonwall=0, resid=[], age=[], narrow=0, large=0, ball_pts=0, t_log=now)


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
