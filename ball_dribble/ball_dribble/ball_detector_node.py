#!/usr/bin/env python3
"""ROS 2 (Jazzy) node: find the tennis ball with a RealSense D435i and publish its centre in the CAR frame.

Detection (ball_vision.py), parameter `detector`:
  'robust' (default since 2026-12-09, tuned on the owner's cam_bags): colour y = b* - a* (CIE Lab: yellow-GREEN, which
         the floor speckle, the olive baseboard, doors and the red stripe are not) with hysteresis; a circle fitted to
         the ball's outline where it borders known background (a ball partly hidden by the scoop or the image border
         gets its full circle); isolation test (a disc inside a band = baseboard / door edge is rejected); radius vs
         the depth; 3-D height above the floor ~ ball radius (a blob on a wall or a mirror image in the floor is
         rejected).  On the three bags: 0 false detections, the ball found in every frame where it is closer than
         ~4 m and not hidden; ~6 ms per frame.
  'core' (2026-12-02 .. 12-08) / 'blob' (the team's original rule): HSV threshold + inscribed circle / largest blob.
Median depth of the central part of the ball with a 0.10 m consistency check, ball centre = surface depth + radius.

Camera pose: the detector needs the camera's pitch, roll and height RELATIVE TO THE FLOOR (the height check above, and
the ball position).  The mount has moved between and DURING sessions (23.5 deg on 12-03, ~20 deg at 22:00 on 12-08,
15.5 deg with 4.3 deg of roll at 00:00-02:50 on 12-09), so with auto_floor (default) the node fits the floor plane in
the depth image every `floor_period` frames and uses the median of the last `floor_window` fits; a fit further than
floor_max_dev_deg / floor_max_dev_z from the configured cam_pitch_deg / cam_roll_deg / cam_z is ignored (a wall
filling the view).  The configured values are used until the first fits arrive, with a wider height tolerance.
Every `stats_period` s the node logs the detection rate, the measured floor pose and the ball height it measures.

Image QoS (`image_qos`): 'best_effort' (default) or 'reliable'.  On the car (Jetson, 2026-12-09) a best-effort
subscriber lost about half of the 0.9 MB colour frames (`ros2 topic hz`, which is best effort too: ~15 Hz colour /
~28 Hz depth) while `ros2 bag record` (reliable) got ~30 Hz of both: one lost UDP fragment drops a whole best-effort
image.  config/ball.yaml therefore sets 'reliable' (the realsense node publishes reliable by default).  A reliable
subscriber receives nothing from a best-effort publisher: the node warns when no images arrive.  The stats line
reports the colour / depth / paired rates the node actually receives.

  subscribes  /camera/camera/color/image_raw                    (launch realsense2_camera with align_depth.enable:=true)
              /camera/camera/aligned_depth_to_color/image_raw
              /camera/camera/color/camera_info
  publishes   /ball/position  geometry_msgs/PointStamped  frame "rear_axle": x forward, y left, z up [m]; stamp = IMAGE time
              ~/debug_image   sensor_msgs/Image           only when somebody subscribes

Set the camera mount: cam_x, cam_y, cam_z = camera position from the REAR AXLE [m] (x forward, y left, z up), cam_pitch_deg = tilt
downward, cam_roll_deg = roll (positive: the camera's left side up).  With auto_floor the floor fit replaces pitch,
roll and height; cam_x / cam_y are always used as configured.
The D435i cannot measure closer than ~0.18-0.28 m: the ball in the scoop must be farther than that from the lens.
"""
import math
import sys
import time
from collections import deque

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
from ball_dribble.ball_vision import (camera_to_car, detect, find_ball, fit_floor, make_mask,  # noqa: F401
                                      pitch_from_ball, surface_depth)



class BallDetector(Node):
    def __init__(self):
        super().__init__('ball_detector_node')
        params = dict(color_topic='/camera/camera/color/image_raw',
                      depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                      info_topic='/camera/camera/color/camera_info', output_topic='/ball/position', frame='rear_axle',
                      cam_x=0.295, cam_y=0.035, cam_z=0.175, cam_pitch_deg=19.0, cam_roll_deg=0.0,
                      h_min=20, h_max=48, s_min=58, v_min=23,
                      min_area=150.0, min_radius=7.0, min_fill=0.35, min_aspect=0.60, max_aspect=1.60,
                      ball_radius=0.0335, min_depth=0.18, max_depth=4.0, depth_scale=0.001,
                      detector='robust', open_k=3, close_k=5, core_min_radius=3.0, core_min_fill=0.75,
                      size_ratio_lo=0.6, size_ratio_hi=1.5, plane_ratio_lo=0.33, plane_ratio_hi=3.0,
                      # 'robust' (ball_vision.detect_robust; values tuned on cam_bags/cam_dbg*)
                      rb_core_min_radius=2.5, rb_size_lo=0.7, rb_size_hi=1.45, rb_plane_lo=0.4, rb_plane_hi=2.5,
                      col_weak=13, col_strong=20, l_min=50, l_seed=70, seed_frac=0.15, occ_l_min=160,
                      occ_chroma_max=16, height_tol=0.05, height_tol_per_m=0.03, min_visible=0.5, min_fill_r=0.6,
                      max_ring=0.3, min_cover=0.3, fit_min_radius=5.0,
                      auto_floor=True, floor_period=5, floor_window=15, floor_max_dev_deg=10.0,
                      floor_max_dev_z=0.05, floor_min_inliers=0.8, uncalibrated_height_tol_per_m=0.09,
                      stats_period=5.0, image_qos='best_effort', image_queue=2)
        for k, v in params.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in params}
        self.K = None
        self.cfg_pose = (math.radians(float(self.p['cam_pitch_deg'])), math.radians(float(self.p['cam_roll_deg'])),
                         float(self.p['cam_z']))
        self.floor = deque(maxlen=max(1, int(self.p['floor_window'])))
        self.frame_no = 0
        self.prev = None                                  # (u, v, r, time) of the last published detection
        self.pub = self.create_publisher(PointStamped, self.p['output_topic'], 1)
        self.dbg = self.create_publisher(Image, '~/debug_image', 1)
        qos_name = str(self.p['image_qos']).lower().replace('-', '_')
        if qos_name not in ('best_effort', 'reliable'):
            raise ValueError("image_qos must be 'best_effort' or 'reliable', not %r" % self.p['image_qos'])
        rel = ReliabilityPolicy.RELIABLE if qos_name == 'reliable' else ReliabilityPolicy.BEST_EFFORT
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=rel)
        self.create_subscription(CameraInfo, self.p['info_topic'], self.info_callback, qos)
        # Images: keep at most `image_queue` per topic.  The Jetson needs ~30-37 ms per frame at ~30 Hz input, so with
        # a reliable subscription a longer queue would hand the detector ever older frames (stale ball positions);
        # with 2 it drops the oldest instead (colour and depth of one instant arrive together, so pairs still form).
        img_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=max(1, int(self.p['image_queue'])), reliability=rel)
        color = Subscriber(self, Image, self.p['color_topic'], qos_profile=img_qos)
        depth = Subscriber(self, Image, self.p['depth_topic'], qos_profile=img_qos)
        self.n_raw = {'color': 0, 'depth': 0}                 # messages received before pairing (stats line)
        color.registerCallback(lambda _m: self._count('color'))
        depth.registerCallback(lambda _m: self._count('depth'))
        self.sync = ApproximateTimeSynchronizer([color, depth], queue_size=5, slop=0.03)
        self.sync.registerCallback(self.images_callback)
        self._reset_stats(time.monotonic())
        self.t_start = time.monotonic()
        self.got_pair = False
        self.create_timer(float(self.p['stats_period']), self._check_input)
        self.get_logger().info('ball_detector_node ready (detector %s, auto_floor %s, image_qos %s)' % (
            self.p['detector'], self.p['auto_floor'], qos_name))

    def _count(self, which):
        self.n_raw[which] += 1

    def _check_input(self):
        """Warn while no colour + depth pair has been processed (camera off, wrong topic, or a QoS mismatch)."""
        if self.got_pair:
            return
        waited = time.monotonic() - self.t_start
        self.get_logger().warn(
            'no image pairs after %.0f s (received colour %d, depth %d, camera_info %s, image_qos %s). Camera running '
            'with align_depth.enable:=true?  A reliable subscriber gets nothing from a best-effort publisher: try '
            'image_qos:=best_effort.' % (waited, self.n_raw['color'], self.n_raw['depth'],
                                         'yes' if self.K is not None else 'NO', self.p['image_qos']))

    def _reset_stats(self, now):
        self.stats = dict(frames=0, found=0, no_depth=0, height=[], pitch=[], ms=[], floor_rej=0, t=now)
        self.n_raw = {'color': 0, 'depth': 0}

    def pose(self):
        """(pitch_rad, roll_rad, cam_z, calibrated): the floor fit's median, else the configured mount."""
        if self.p['auto_floor'] and len(self.floor) >= 3:
            a = np.median(np.array(self.floor), axis=0)
            return float(a[0]), float(a[1]), float(a[2]), True
        return self.cfg_pose + (False,)

    def _update_floor(self, depth_m, bgr):
        f = fit_floor(depth_m, self.K, bgr)
        if f is None or f['inliers'] < float(self.p['floor_min_inliers']):
            self.stats['floor_rej'] += 1
            return
        p, r, z = math.radians(f['pitch_deg']), math.radians(f['roll_deg']), f['height']
        dev = math.radians(float(self.p['floor_max_dev_deg']))
        if abs(p - self.cfg_pose[0]) > dev or abs(r - self.cfg_pose[1]) > dev or \
                abs(z - self.cfg_pose[2]) > float(self.p['floor_max_dev_z']):
            self.stats['floor_rej'] += 1                    # a wall in view, or the mount is far off: see the log
            self.last_rejected_floor = (f['pitch_deg'], f['roll_deg'], f['height'])
            return
        self.floor.append((p, r, z))

    def _log_stats(self):
        st = self.stats
        now = time.monotonic()
        if now - st['t'] < float(self.p['stats_period']) or st['frames'] == 0:
            return
        dt = max(now - st['t'], 1e-6)
        msg = 'input colour %.1f / depth %.1f / pairs %.1f Hz | ' % (
            self.n_raw['color'] / dt, self.n_raw['depth'] / dt, st['frames'] / dt)
        msg += 'ball found in %d/%d frames (%.0f %%), candidate without valid depth %d, %.1f ms/frame' % (
            st['found'], st['frames'], 100.0 * st['found'] / st['frames'], st['no_depth'],
            float(np.median(st['ms'])) if st['ms'] else 0.0)
        pitch, roll, cz, cal = self.pose()
        if self.p['auto_floor']:
            msg += ' | floor fit: pitch %.1f roll %.1f height %.3f (configured %.1f / %.1f / %.3f)%s' % (
                math.degrees(pitch), math.degrees(roll), cz, float(self.p['cam_pitch_deg']),
                float(self.p['cam_roll_deg']), float(self.p['cam_z']), '' if cal else ' NOT CALIBRATED YET')
            if st['floor_rej'] and hasattr(self, 'last_rejected_floor'):
                msg += ', %d fits rejected (last: pitch %.1f roll %.1f height %.3f)' % ((st['floor_rej'],) + self.last_rejected_floor)
            if cal and (abs(math.degrees(pitch) - float(self.p['cam_pitch_deg'])) > 2.0
                        or abs(math.degrees(roll) - float(self.p['cam_roll_deg'])) > 2.0):
                msg += '  MOUNT MOVED? set cam_pitch_deg / cam_roll_deg to the floor fit'
        if len(st['height']) >= 5:
            h = float(np.median(st['height']))
            msg += ' | ball height median %.3f m (true %.3f)' % (h, float(self.p['ball_radius']))
            if st['pitch']:
                msg += ' -> pitch that fits %.1f deg' % float(np.median(st['pitch']))
        self.get_logger().info(msg)
        self._reset_stats(now)

    def info_callback(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])          # fx, fy, cx, cy

    def images_callback(self, color_msg, depth_msg):
        if self.K is None:
            return
        t0 = time.perf_counter()
        p = self.p
        bgr = imgmsg_to_bgr(color_msg)
        depth_m = imgmsg_to_depth(depth_msg, float(p['depth_scale']))
        self.frame_no += 1
        if p['auto_floor'] and self.frame_no % max(1, int(p['floor_period'])) == 0:
            self._update_floor(depth_m, bgr)
        pitch, roll, cam_z, calibrated = self.pose()
        mount = (float(p['cam_x']), float(p['cam_y']), cam_z)
        prm = dict(p, pitch_rad=pitch, roll_rad=roll, cam_z=cam_z)
        if not calibrated:
            prm['height_tol_per_m'] = max(float(p['height_tol_per_m']), float(p['uncalibrated_height_tol_per_m']))
        now = time.monotonic()
        if self.prev is not None and now - self.prev[3] < 0.3:
            prm['prev'] = self.prev[:3]
        if p['detector'] == 'blob':
            prm['open_k'] = 5
        det = detect(bgr, depth_m, self.K, prm)
        out = bgr.copy() if self.dbg.get_subscription_count() > 0 else None
        st = self.stats
        st['frames'] += 1
        self.got_pair = True
        if det is not None:
            cx, cy, r = det['cx'], det['cy'], det['r']
            z_surface = det['z_surface']
            if out is not None:                                            # candidate (red until it has a depth)
                cv2.circle(out, (cx, cy), int(round(r)), (0, 0, 255), 1)
            if z_surface is not None:
                u, v = det.get('u', cx), det.get('v', cy)
                z = z_surface + float(p['ball_radius'])                    # surface -> centre
                fx, fy, ccx, ccy = self.K
                opt = [(u - ccx) * z / fx, (v - ccy) * z / fy, z]
                pt = camera_to_car(opt, pitch, mount, roll)
                msg = PointStamped()
                msg.header.stamp = color_msg.header.stamp                  # IMAGE time: the controller corrects for the delay
                msg.header.frame_id = p['frame']
                msg.point.x, msg.point.y, msg.point.z = float(pt[0]), float(pt[1]), float(pt[2])
                self.pub.publish(msg)
                self.prev = (u, v, r, now)
                st['found'] += 1
                if 0.4 < z < 2.5:                                          # the pitch check (ball on the floor)
                    st['height'].append(float(pt[2]))
                    pe = pitch_from_ball(opt, cam_z, float(p['ball_radius']))
                    if pe is not None and abs(roll) < 1e-9:
                        st['pitch'].append(math.degrees(pe))
                if out is not None:
                    cv2.circle(out, (cx, cy), int(round(r)), (0, 255, 0), 2)
                    cv2.putText(out, f'x={pt[0]:.2f} y={pt[1]:+.2f}', (cx + 6, cy - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            else:
                st['no_depth'] += 1
        st['ms'].append(1000.0 * (time.perf_counter() - t0))
        self._log_stats()
        if out is not None:
            cv2.putText(out, 'floor pitch %.1f roll %.1f h %.3f%s' % (math.degrees(pitch), math.degrees(roll), cam_z,
                        '' if calibrated else ' (config)'), (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1)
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
