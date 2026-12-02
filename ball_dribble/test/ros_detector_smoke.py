#!/usr/bin/env python3
"""Smoke test of ball_detector_node with real ROS 2 (needs /opt/ros/jazzy sourced; run with the ROS Python):
    source /opt/ros/jazzy/setup.bash && PYTHONPATH=$PWD:$PYTHONPATH /usr/bin/python3 test/ros_detector_smoke.py
Publishes camera_info, one of the owner's real frames (test/data/ball_screens/screen3.jpg, ball at pixel (157, 91),
r 24 px) and a depth image with the ball surface at 0.82 m; the node must publish /ball/position about 1.1-1.2 m
ahead and 0.2-0.3 m to the left (the detector's own overlay in that frame said x=1.14 y=+0.23)."""
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from ball_dribble.ball_detector_node import BallDetector, bgr_to_imgmsg

rclpy.init()
det = BallDetector()
tb = Node('tb')
ip = tb.create_publisher(CameraInfo, '/camera/camera/color/camera_info', 1)
cp = tb.create_publisher(Image, '/camera/camera/color/image_raw', 1)
dp = tb.create_publisher(Image, '/camera/camera/aligned_depth_to_color/image_raw', 1)
got = []
tb.create_subscription(PointStamped, '/ball/position', lambda m: got.append(m), 5)
ex = MultiThreadedExecutor()
ex.add_node(det)
ex.add_node(tb)
threading.Thread(target=ex.spin, daemon=True).start()

bgr = cv2.imread(str(Path(__file__).parent / 'data' / 'ball_screens' / 'screen3.jpg'))
depth = np.full(bgr.shape[:2], 3000, np.uint16)
cv2.circle(depth, (157, 91), 24, 820, -1)
info = CameraInfo()
info.k = [612.198, 0.0, 303.5, 0.0, 612.150, 246.2, 0.0, 0.0, 1.0]
for _ in range(40):
    now = tb.get_clock().now().to_msg()
    ip.publish(info)
    c = bgr_to_imgmsg(bgr, Image().header)
    c.header.stamp = now
    d = Image()
    d.header.stamp = now
    d.height, d.width, d.encoding, d.step = depth.shape[0], depth.shape[1], '16UC1', depth.shape[1] * 2
    d.data = depth.tobytes()
    cp.publish(c)
    dp.publish(d)
    time.sleep(0.05)
    if len(got) >= 3:
        break
ok = bool(got) and 1.0 < got[-1].point.x < 1.3 and 0.15 < got[-1].point.y < 0.35
print('messages %d, last %s' % (len(got), (round(got[-1].point.x, 3), round(got[-1].point.y, 3), round(got[-1].point.z, 3))
                                if got else None))
print('DETECTOR NODE SMOKE TEST', 'PASSED' if ok else 'FAILED')
ex.shutdown()
rclpy.try_shutdown()
