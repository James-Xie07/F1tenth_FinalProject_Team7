#!/usr/bin/env python3
"""Smoke test of ball_detector_node with real ROS 2 (needs /opt/ros/jazzy sourced; run with the ROS Python):
    source /opt/ros/jazzy/setup.bash && PYTHONPATH=$PWD:$PYTHONPATH /usr/bin/python3 test/ros_detector_smoke.py
Publishes camera_info, one of the owner's real frames (test/data/ball_screens/screen3.jpg, ball at pixel (157, 91),
r 24 px) and a depth image with the ball surface at 0.82 m; the node must publish /ball/position about 1.1-1.2 m
ahead and 0.2-0.3 m to the left (the detector's own overlay in that frame said x=1.14 y=+0.23).
Then a real bag frame with its real depth (test/data/cam_frames/cam_dbg_3_00810, the ball 0.66 m ahead; the camera
was at pitch 15.5 / roll 4.3 / 0.189 m there while the node is configured for 19 / 0 / 0.175): the floor fit must
calibrate the pose within ~1 deg, and the ball must then be published at ball height (z ~ 0.034 m)."""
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

fr = Path(__file__).parent / 'data' / 'cam_frames'
bgr = cv2.imread(str(fr / 'cam_dbg_3_00810.webp'))
depth = cv2.imread(str(fr / 'cam_dbg_3_00810_depth.png'), cv2.IMREAD_UNCHANGED)
info.k = [612.1984252929688, 0.0, 303.4848327636719, 0.0, 612.1502685546875, 246.16323852539062, 0.0, 0.0, 1.0]
got.clear()
for i in range(80):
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
    time.sleep(0.04)
    if det.pose()[3] and len(got) >= 25:
        break
import math  # noqa: E402
pitch, roll, cz, cal = det.pose()
print('floor fit: pitch %.2f roll %.2f height %.3f calibrated %s (truth ~15.6 / 4.4 / 0.189)'
      % (math.degrees(pitch), math.degrees(roll), cz, cal))
last = got[-1].point if got else None
print('real frame: messages %d, last %s' % (len(got), last and (round(last.x, 3), round(last.y, 3), round(last.z, 3))))
ok = ok and cal and abs(math.degrees(pitch) - 15.6) < 1.0 and abs(math.degrees(roll) - 4.4) < 1.0 and abs(cz - 0.189) < 0.01
ok = ok and last is not None and 0.75 < last.x < 1.15 and abs(last.z - 0.0335) < 0.03
print('DETECTOR NODE SMOKE TEST', 'PASSED' if ok else 'FAILED')
ex.shutdown()
rclpy.try_shutdown()
