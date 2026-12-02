#!/usr/bin/env python3
"""ROS 2 (Jazzy) node: find the tennis ball with a RealSense D435i and publish its centre in the CAR frame.

Detection (ball_vision.py): the team's HSV threshold, then `detector`:
  'core' (default): the inscribed circle of every blob (the round core: the ball's floor reflection and floor speckle
         do not move or enlarge it), a size check against the depth (fx * R / z) or, without depth, the ground plane;
  'blob': the team's original rule (largest compact blob; ball_detection_speed_v2.py).
Median depth of the central part of the ball with a 0.10 m consistency check, ball centre = surface depth + radius.
Every `stats_period` s the node logs the detection rate and the median ball HEIGHT it measures: it must be ~0.034 m
(the ball radius).  If it is not, cam_pitch_deg (or cam_z) is off; the log prints the pitch that fits.

  subscribes  /camera/camera/color/image_raw                    (launch realsense2_camera with align_depth.enable:=true)
              /camera/camera/aligned_depth_to_color/image_raw
              /camera/camera/color/camera_info
  publishes   /ball/position  geometry_msgs/PointStamped  frame "rear_axle": x forward, y left, z up [m]; stamp = IMAGE time
              ~/debug_image   sensor_msgs/Image           only when somebody subscribes

Set the camera mount: cam_x, cam_y, cam_z = camera position from the REAR AXLE [m] (x forward, y left, z up), cam_pitch_deg = tilt
downward. Measure them with a tape: a few centimetres of error here are errors in the ball position.
The D435i cannot measure closer than ~0.18-0.28 m: the ball in the scoop must be farther than that from the lens.
"""
import math
import sys
import time

import cv2
import numpy as np
import rclpy
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:                                       # stubbed rclpy (mock_ros_test) or an older ROS 2
    class ExternalShutdownException(Exception):
        pass
from geometry_msgs.msg import PointStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


# detection logic: ball_vision.py (ROS-free, tested on the owner's real frames in test/test_ball_vision.py)
from ball_dribble.ball_vision import camera_to_car, detect, find_ball, make_mask, pitch_from_ball, surface_depth  # noqa: F401


class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector_node')
        params = dict(color_topic='/camera/camera/color/image_raw',
                      depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                      info_topic='/camera/camera/color/camera_info', output_topic='/ball/position', frame='rear_axle',
                      cam_x=0.295, cam_y=0.035, cam_z=0.175, cam_pitch_deg=19.0,
                      h_min=20, h_max=48, s_min=58, v_min=23,
                      min_area=150.0, min_radius=7.0, min_fill=0.35, min_aspect=0.60, max_aspect=1.60,
                      ball_radius=0.0335, min_depth=0.18, max_depth=4.0, depth_scale=0.001,
                      detector='core', open_k=3, close_k=5, core_min_radius=3.0, core_min_fill=0.75,
                      size_ratio_lo=0.6, size_ratio_hi=1.5, plane_ratio_lo=0.33, plane_ratio_hi=3.0,
                      stats_period=5.0)
        for k, v in params.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in params}
        self.K = None
        self.pitch = math.radians(float(self.p['cam_pitch_deg']))
        self.mount = (float(self.p['cam_x']), float(self.p['cam_y']), float(self.p['cam_z']))
        self.pub = self.create_publisher(PointStamped, self.p['output_topic'], 1)
        self.dbg = self.create_publisher(Image, '~/debug_image', 1)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, self.p['info_topic'], self.info_callback, qos)
        color = Subscriber(self, Image, self.p['color_topic'], qos_profile=qos)
        depth = Subscriber(self, Image, self.p['depth_topic'], qos_profile=qos)
        self.sync = ApproximateTimeSynchronizer([color, depth], queue_size=5, slop=0.03)
        self.sync.registerCallback(self.images_callback)
        self.stats = dict(frames=0, found=0, no_depth=0, height=[], pitch=[], t=time.monotonic())
        self.get_logger().info('ball_detector_node ready (detector %s)' % self.p['detector'])

    def _log_stats(self):
        st = self.stats
        now = time.monotonic()
        if now - st['t'] < float(self.p['stats_period']) or st['frames'] == 0:
            return
        msg = 'ball found in %d/%d frames (%.0f %%), candidate without valid depth %d' % (
            st['found'], st['frames'], 100.0 * st['found'] / st['frames'], st['no_depth'])
        if len(st['height']) >= 5:
            h, pe = float(np.median(st['height'])), float(np.median(st['pitch'])) if st['pitch'] else math.nan
            msg += ' | ball height median %.3f m (true %.3f) -> pitch that fits %.1f deg (configured %.1f)' % (
                h, float(self.p['ball_radius']), pe, float(self.p['cam_pitch_deg']))
            if abs(h - float(self.p['ball_radius'])) > 0.02:
                msg += '  CHECK cam_pitch_deg / cam_z'
        self.get_logger().info(msg)
        self.stats = dict(frames=0, found=0, no_depth=0, height=[], pitch=[], t=now)

    def info_callback(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])          # fx, fy, cx, cy

    def images_callback(self, color_msg, depth_msg):
        if self.K is None:
            return
        p = self.p
        bgr = imgmsg_to_bgr(color_msg)
        depth_m = imgmsg_to_depth(depth_msg, float(p['depth_scale']))
        prm = dict(p, pitch_rad=self.pitch, cam_z=self.mount[2])
        if p['detector'] == 'blob':
            prm['open_k'] = 5
        det = detect(bgr, depth_m, self.K, prm)
        out = bgr.copy() if self.dbg.get_subscription_count() > 0 else None
        st = self.stats
        st['frames'] += 1
        if det is not None:
            cx, cy, r = det['cx'], det['cy'], det['r']
            z_surface = det['z_surface']
            if out is not None:                                            # candidate (red until it has a depth)
                cv2.circle(out, (cx, cy), int(round(r)), (0, 0, 255), 1)
            if z_surface is not None:
                z = z_surface + float(p['ball_radius'])                    # surface -> centre
                fx, fy, ccx, ccy = self.K
                opt = [(cx - ccx) * z / fx, (cy - ccy) * z / fy, z]
                pt = camera_to_car(opt, self.pitch, self.mount)
                msg = PointStamped()
                msg.header.stamp = color_msg.header.stamp                  # IMAGE time: the controller corrects for the delay
                msg.header.frame_id = p['frame']
                msg.point.x, msg.point.y, msg.point.z = float(pt[0]), float(pt[1]), float(pt[2])
                self.pub.publish(msg)
                st['found'] += 1
                if 0.4 < z < 2.5:                                          # the pitch check (ball on the floor)
                    st['height'].append(float(pt[2]))
                    pe = pitch_from_ball(opt, self.mount[2], float(p['ball_radius']))
                    if pe is not None:
                        st['pitch'].append(math.degrees(pe))
                if out is not None:
                    cv2.circle(out, (cx, cy), int(round(r)), (0, 255, 0), 2)
                    cv2.putText(out, f'x={pt[0]:.2f} y={pt[1]:+.2f}', (cx + 6, cy - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            else:
                st['no_depth'] += 1
        self._log_stats()
        if out is not None:
            try:
                self.dbg.publish(bgr_to_imgmsg(out, color_msg.header))
            except Exception as e:                                         # the debug image must never stop detection
                self.get_logger().warn('debug image not published: %s' % e, throttle_duration_sec=5.0)


# Image <-> numpy without cv_bridge: the ROS cv_bridge module is compiled against NumPy 1.x and fails with NumPy 2.x
# installed (on the car: `KeyError: 16` in cv2_to_imgmsg as soon as Foxglove subscribed to the debug image; with other
# versions a crash in imgmsg_to_cv2).
def _rows(msg, ch, dtype):
    a = np.frombuffer(msg.data, dtype=dtype)
    if msg.is_bigendian != (np.dtype(dtype).byteorder == '>' or (np.dtype(dtype).byteorder == '=' and sys.byteorder == 'big')):
        a = a.byteswap()
    step = msg.step // np.dtype(dtype).itemsize
    return a.reshape(msg.height, step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch) if ch > 1 else \
        a.reshape(msg.height, step)[:, :msg.width]


def imgmsg_to_bgr(msg):
    enc = msg.encoding.lower()
    if enc in ('bgr8', 'rgb8'):
        img = _rows(msg, 3, np.uint8)
        return np.ascontiguousarray(img[:, :, ::-1] if enc == 'rgb8' else img)
    if enc in ('bgra8', 'rgba8'):
        img = _rows(msg, 4, np.uint8)
        return np.ascontiguousarray(img[:, :, 2::-1] if enc == 'rgba8' else img[:, :, :3])
    raise ValueError('colour encoding %s not supported (use rgb8 / bgr8)' % msg.encoding)


def imgmsg_to_depth(msg, depth_scale):
    """Depth image [m]: 16UC1 / mono16 in sensor units (x depth_scale), 32FC1 already in metres."""
    enc = msg.encoding.lower()
    if enc in ('16uc1', 'mono16'):
        return _rows(msg, 1, np.uint16).astype(np.float32) * depth_scale
    if enc == '32fc1':
        return _rows(msg, 1, np.float32).astype(np.float32)
    raise ValueError('depth encoding %s not supported (use 16UC1)' % msg.encoding)


def bgr_to_imgmsg(img, header):
    """sensor_msgs/Image (bgr8) from a uint8 HxWx3 BGR array."""
    img = np.ascontiguousarray(img, dtype=np.uint8)
    m = Image()
    m.header = header
    m.height, m.width = int(img.shape[0]), int(img.shape[1])
    m.encoding = 'bgr8'
    m.is_bigendian = 0
    m.step = m.width * 3
    m.data = img.tobytes()
    return m


def main(args=None):
    rclpy.init(args=args)
    node = BallDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C / launch shutdown: not an error
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
