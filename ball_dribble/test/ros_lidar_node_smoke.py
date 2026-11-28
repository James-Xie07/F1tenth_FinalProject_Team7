#!/usr/bin/env python3
"""Smoke test of lidar_obstacle_node with real ROS 2 (needs /opt/ros/jazzy sourced; run with the ROS Python):
    source /opt/ros/jazzy/setup.bash && PYTHONPATH=$PWD:$PYTHONPATH /usr/bin/python3 test/ros_lidar_node_smoke.py
Publishes a corridor map, a pose and simulated scans with one obstacle; the node must publish exactly that obstacle."""
import math, threading, time, sys
import numpy as np, rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray
from ball_dribble.lidar_obstacle_node import LidarObstacleNode
from ball_dribble.lidar_obstacles import simulate_scan, LidarParams, scan_angles
from ball_dribble.obstacles import Obstacle
rclpy.init()
node = LidarObstacleNode()
tb = Node('tb')
mq = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
mp = tb.create_publisher(OccupancyGrid, '/map', mq)
op = tb.create_publisher(Odometry, '/pf/pose/odom', 1)
sp = tb.create_publisher(LaserScan, '/scan', 1)
got = []
tb.create_subscription(MarkerArray, '/lidar_obstacles', lambda m: got.append(m), 1)
ex = MultiThreadedExecutor(); ex.add_node(node); ex.add_node(tb)
threading.Thread(target=ex.spin, daemon=True).start()
# 10 m x 2 m corridor map, 5 cm cells: walls at y = +-1
g = OccupancyGrid(); g.info.resolution = 0.05; g.info.width, g.info.height = 240, 60
g.info.origin.position.x, g.info.origin.position.y = -1.0, -1.5; g.info.origin.orientation.w = 1.0
data = np.zeros((60, 240), np.int8); yy = -1.5 + (np.arange(60) + 0.5) * 0.05
data[np.abs(yy) > 1.0, :] = 100; g.data = data.ravel().tolist(); g.header.frame_id = 'map'
mp.publish(g); time.sleep(1.0)
class W:
    def dist(self, x, y): return np.maximum(1.0 - np.abs(np.asarray(y, float)), 0.0)
lid = LidarParams(); ang = scan_angles(lid); obs = [Obstacle('circle', 3.0, 0.3, radius=0.1)]
for k in range(10):
    now = tb.get_clock().now().to_msg()
    o = Odometry(); o.header.frame_id = 'map'; o.header.stamp = now; o.pose.pose.orientation.w = 1.0; op.publish(o)
    s = LaserScan(); s.header.stamp = now; s.header.frame_id = 'laser'; s.angle_min = float(ang[0]); s.angle_increment = float(ang[1] - ang[0])
    s.range_min, s.range_max = 0.06, 10.0; s.ranges = simulate_scan((0, 0, 0), W(), obs, 0, lid).astype(np.float32).tolist(); sp.publish(s)
    time.sleep(0.1)
time.sleep(0.5)
last = got[-1] if got else None
adds = [m for m in last.markers if m.action == 0] if last else []
print('messages', len(got), 'obstacles in last', [(round(m.pose.position.x, 2), round(m.pose.position.y, 2), round(m.scale.x / 2, 2)) for m in adds])
ok = len(adds) == 1 and abs(adds[0].pose.position.x - 3.0) < 0.15
print('LIDAR NODE SMOKE TEST', 'PASSED' if ok else 'FAILED')
ex.shutdown(); rclpy.try_shutdown(); sys.exit(0 if ok else 1)
