#!/usr/bin/env python3
"""ROS 2 (Jazzy) node: push a ball around the track with the scoop on the front of the car.

All control logic lives in ball_control.py (ROS-free, tested in the simulator in sim.py). This file only connects it to ROS:

  subscribes  /pf/pose/odom              particle-filter pose of the LiDAR (converted to the rear axle, as in the Frenet node)
              /odom                      VESC wheel odometry (speed)
              /ball/position             geometry_msgs/PointStamped, ball centre in the CAR frame (x forward, y left, metres,
                                         origin = rear axle).  Produced by ball_detector_node.py; the header stamp must be
                                         the camera image time (the tracker corrects for the camera delay with it).
              /map                       occupancy grid -> wall distance field (used to plan the approach to a ball that rolled away)
              <obstacle_topic>           visualization_msgs/MarkerArray, obstacles in the map frame (only if the parameter is
                                         set; CYLINDER = circle, CUBE = box; see ros_obstacles.py).  Used with obstacle_mode.
  publishes   /drive                     ackermann_msgs/AckermannDriveStamped
              ~/mode                     std_msgs/String   PUSH / APPROACH / CHASE / SEARCH (/ BLOCKED with obstacle_mode)
              ~/ball                     visualization_msgs/Marker   estimated ball (green = held, yellow = rolling, red = lost)
              ~/plan                     visualization_msgs/Marker   the active (obstacle-avoiding) ball path, with obstacle_mode

Obstacle-aware dribbling is off by default (obstacle_mode: false = the original controller).  With obstacle_mode: true the
obstacles come from obstacle_file (static, known in advance: a scenario JSON or a YAML/JSON list) and/or obstacle_topic;
target_x / target_y (map frame) make the car stop the ball on a target.

Every field of Config in ball_control.py is also a ROS parameter of the same name:
  python3 ball_push_node.py --ros-args -p waypoint_file:=/path/ball_path.csv -p ball_roll_decel:=0.35 -p max_speed:=2.0
"""
import math
import sys
import time
from dataclasses import fields
from pathlib import Path
from threading import RLock

import numpy as np
import rclpy
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:                                       # stubbed rclpy (mock_ros_test) or an older ROS 2
    class ExternalShutdownException(Exception):
        pass
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from ball_dribble.ball_control import BallPusher, Config   # noqa: E402
from ball_dribble.ros_obstacles import ObstacleTracker, load_obstacles   # noqa: E402
from ball_dribble.mapwalls import MapWalls                 # noqa: E402
from ball_dribble.physics import wrap                      # noqa: E402


def find_data_file(name):
    """Absolute path as given; else relative to the current directory; else the installed package's paths/ folder."""
    f = Path(name)
    if f.is_absolute() or f.exists():
        return f
    try:
        from ament_index_python.packages import get_package_share_directory
        g = Path(get_package_share_directory('ball_dribble')) / 'paths' / name
        if g.exists():
            return g
    except Exception:
        pass
    return Path(__file__).resolve().parents[1] / 'paths' / name      # running from a source checkout


class BallPushNode(Node):
    def __init__(self):
        super().__init__('ball_push_node')
        defaults = {f.name: f.default for f in fields(Config)}
        ros_defaults = dict(waypoint_file='ball_path.csv', odom_is_laser_pose=True, global_frame='map',
                            odom_topic='/pf/pose/odom', speed_topic='/odom', drive_topic='/drive',
                            ball_topic='/ball/position', map_topic='/map', ball_frame='rear_axle',
                            lidar_offset_x=0.275, lidar_offset_y=0.0, lidar_yaw=0.0,
                            control_period=0.05, odom_timeout=0.5, vesc_timeout=0.3, enable=True,
                            obstacle_file='', obstacle_topic='', obstacle_timeout=1.0, executor='events',
                            allow_reverse=True, steer_trim=0.0, obstacle_ball_clear=0.10, obstacle_ball_rmax=0.11)
        for name, value in {**defaults, **ros_defaults}.items():
            self.declare_parameter(name, value)
        p = {name: self.get_parameter(name).value for name in {**defaults, **ros_defaults}}
        filename = find_data_file(p['waypoint_file'])
        kw = {name: type(defaults[name])(p[name]) for name in defaults}
        kw['path_file'] = str(filename)
        self.cfg = Config(**kw)
        self.pusher = BallPusher(self.cfg, control_period=float(p['control_period']))
        self.p = p
        self._parts = {}                                    # tick breakdown (ms lists): mpc, replan
        self._time_part(self.pusher, '_replan', 'replan')
        if self.pusher.push_mpc is not None:
            self._time_part(self.pusher.push_mpc, 'solve', 'mpc')
        self.enabled = bool(p['enable'])
        self.lock = RLock()
        self.pose = None            # (x, y, yaw) of the rear axle
        self.pose_stamp = None
        self.pose_wall = None
        self.yaw_rate = 0.0
        self.speed = 0.0
        self.vesc_speed, self.vesc_wall = None, None
        self.prev_yaw = None

        self.drive_pub = self.create_publisher(AckermannDriveStamped, p['drive_topic'], 1)
        self.mode_pub = self.create_publisher(String, '~/mode', 1)
        self.marker_pub = self.create_publisher(Marker, '~/ball', 1)
        # ---- obstacles (obstacle_mode only) ----
        self.static_obstacles = load_obstacles(str(find_data_file(p['obstacle_file']))) if p['obstacle_file'] else []
        self.obstacle_tracker = ObstacleTracker(timeout=float(p['obstacle_timeout']))
        self.plan_pub, self.plan_sent = None, None
        if self.cfg.obstacle_mode:
            self.plan_pub = self.create_publisher(Marker, '~/plan', 1)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sensor_group = MutuallyExclusiveCallbackGroup()
        self.control_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Odometry, p['odom_topic'], self.odom_callback, qos, callback_group=self.sensor_group)
        if p['speed_topic']:
            self.create_subscription(Odometry, p['speed_topic'], self.vesc_callback, qos, callback_group=self.sensor_group)
        self.create_subscription(PointStamped, p['ball_topic'], self.ball_callback, qos, callback_group=self.sensor_group)
        map_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, p['map_topic'], self.map_callback, map_qos, callback_group=self.sensor_group)
        if p['obstacle_topic']:
            from visualization_msgs.msg import MarkerArray
            # own callback group: in the shared sensor group the obstacle subscription (created last) was starved by
            # odom / ball callbacks while the control loop held the lock, and the tracker timed the obstacles out
            self.obstacle_group = MutuallyExclusiveCallbackGroup()
            self.create_subscription(MarkerArray, p['obstacle_topic'], self.obstacle_callback, qos,
                                     callback_group=self.obstacle_group)
        self.create_timer(float(p['control_period']), self.control_callback, callback_group=self.control_group)
        self.get_logger().info(
            f'ball_push_node ready: path {self.pusher.path.length:.2f} m from {filename}, scoop={self.cfg.scoop_kind}, '
            f'ball_roll_decel={self.cfg.ball_roll_decel:.2f} m/s^2 (MEASURE IT), max_speed={self.cfg.max_speed:.1f} m/s, '
            f'push={self.cfg.push_controller}, enable={self.enabled}, obstacle_mode={self.cfg.obstacle_mode} '
            f'({len(self.static_obstacles)} obstacles from file)')

    # ------------------------------------------------------------------ time helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def stamp_to_s(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    # ------------------------------------------------------------------ sensors
    def map_callback(self, msg):
        try:
            with self.lock:
                self.pusher.walls = MapWalls(msg)
                self.pusher.planner = None                          # obstacle planner: rebuild with the walls
            self.get_logger().info('map received: approach planning with wall clearance is on')
        except Exception as exc:                                    # keep driving without the planner
            self.get_logger().warning(f'could not build the wall field: {exc}')

    def _not_ball(self, obstacles):
        """Obstacles from the topic without the ones that are the ball itself: a BALL-SIZED circle (radius <=
        obstacle_ball_rmax, what a detector makes of the 6.7 cm ball) centred within obstacle_ball_clear of the ball
        estimate.  Larger obstacles are always kept, also when the ball touches them.  obstacle_ball_clear < 0: off."""
        clear = float(self.p['obstacle_ball_clear'])
        b = self.pusher.tracker.p if (clear >= 0 and self.pusher.tracker.has) else None
        if b is None:
            return obstacles
        out = []
        for o in obstacles:
            r = float(o.bound_radius)
            if r <= float(self.p['obstacle_ball_rmax']) and math.hypot(o.x - b[0], o.y - b[1]) < clear:
                self._n_ball_obs = getattr(self, '_n_ball_obs', 0) + 1
                self.get_logger().info('ignored an obstacle on the ball estimate (%d so far)' % self._n_ball_obs,
                                       throttle_duration_sec=2.0)
                continue
            out.append(o)
        return out

    def obstacle_callback(self, msg):
        with self.lock:
            self.obstacle_tracker.update(msg.markers, self.now())
        self.get_logger().info('obstacle message: %d markers' % len(msg.markers), once=True)

    def odom_callback(self, msg):
        frame = str(msg.header.frame_id).lstrip('/')
        if frame and frame != self.p['global_frame']:
            with self.lock:
                self.pose = None
            self.get_logger().error('odometry frame differs from global_frame', throttle_duration_sec=2.0)
            return
        q = msg.pose.pose.orientation
        n = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        if not math.isfinite(n) or n < 1e-8:
            return
        qx, qy, qz, qw = q.x / n, q.y / n, q.z / n, q.w / n
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self.p['odom_is_laser_pose']:                           # the PF gives the LiDAR pose; the model uses the rear axle
            yaw -= float(self.p['lidar_yaw'])
            x -= math.cos(yaw) * float(self.p['lidar_offset_x']) - math.sin(yaw) * float(self.p['lidar_offset_y'])
            y -= math.sin(yaw) * float(self.p['lidar_offset_x']) + math.cos(yaw) * float(self.p['lidar_offset_y'])
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        stamp = self.stamp_to_s(msg.header.stamp)
        with self.lock:
            if self.pose_stamp is not None and stamp > self.pose_stamp + 1e-4 and self.prev_yaw is not None:
                rate = wrap(yaw - self.prev_yaw) / (stamp - self.pose_stamp)
                if abs(rate) < 8.0:
                    self.yaw_rate = 0.5 * self.yaw_rate + 0.5 * rate
            self.prev_yaw = yaw
            self.pose = (x, y, yaw)
            self.pose_stamp = stamp
            self.pose_wall = time.monotonic()
            self.speed = msg.twist.twist.linear.x

    def vesc_callback(self, msg):
        with self.lock:
            self.vesc_speed = float(msg.twist.twist.linear.x)
            self.vesc_wall = time.monotonic()

    def ball_callback(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.p['ball_frame']:
            self.get_logger().warning(f'ball point is in frame "{msg.header.frame_id}", expected "{self.p["ball_frame"]}"',
                                      throttle_duration_sec=5.0)
            return
        x, y = msg.point.x, msg.point.y
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        t = min(self.stamp_to_s(msg.header.stamp), self.now())     # never in the future
        with self.lock:
            self.pusher.observe(t, (x, y))

    # ------------------------------------------------------------------ output
    def publish_drive(self, speed, steer):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ego_racecar/base_link'
        limit = np.float32(self.cfg.max_steer)
        if float(limit) > self.cfg.max_steer:
            limit = np.nextafter(limit, np.float32(0.0))
        # negative speed only for the controller's REVERSE manoeuvre (unstick / recover_reverse, obstacle_mode); before
        # 2026-12-02 the clip at 0 turned it into a standstill with the wheels slewing (the real-car "stall")
        lo = -float(self.cfg.unstick_speed) if (self.p['allow_reverse'] and self.pusher.mode == 'REVERSE') else 0.0
        msg.drive.speed = float(np.clip(speed, lo, self.cfg.max_speed))
        # steer_trim: added to the command (servo centre offset measured by scripts/identify_actuators.py; better fixed
        # in the VESC servo offset)
        msg.drive.steering_angle = float(np.float32(np.clip(steer + float(self.p['steer_trim']), -float(limit), float(limit))))
        self.drive_pub.publish(msg)

    def stop(self):
        self.publish_drive(0.0, 0.0)

    def control_callback(self):
        t_start = time.monotonic()
        try:
            self._control_tick()
        finally:
            self._tick_stats(t_start, time.monotonic())

    def _time_part(self, obj, name, key):
        orig = getattr(obj, name)
        acc = self._parts.setdefault(key, [])

        def w(*a, **k):
            t0 = time.perf_counter()
            try:
                return orig(*a, **k)
            finally:
                acc.append(time.perf_counter() - t0)
        setattr(obj, name, w)

    def _tick_stats(self, t0, t1):
        """Timing of the control loop: tick duration and period between ticks, logged every 5 s."""
        st = getattr(self, '_ticks', None)
        if st is None:
            st = self._ticks = dict(dur=[], per=[], last=None, t_log=t1)
        st['dur'].append(t1 - t0)
        if st['last'] is not None:
            st['per'].append(t0 - st['last'])
        st['last'] = t0
        if t1 - st['t_log'] >= 5.0 and st['per']:
            d, q = np.array(st['dur']) * 1e3, np.array(st['per']) * 1e3
            parts = ''.join('; %s mean %.1f / max %.1f' % (k, 1e3 * np.mean(v), 1e3 * np.max(v))
                            for k, v in self._parts.items() if v)
            self.get_logger().info('tick: %.1f Hz, period mean %.1f / max %.1f ms; duration mean %.1f / p95 %.1f / max %.1f ms%s'
                                   % (1e3 / q.mean(), q.mean(), q.max(), d.mean(), np.percentile(d, 95), d.max(), parts))
            for v in self._parts.values():
                v.clear()
            st['dur'], st['per'], st['t_log'] = [], [], t1

    def _control_tick(self):
        if not self.enabled:
            self.stop()
            return
        with self.lock:
            pose, stamp, wall = self.pose, self.pose_stamp, self.pose_wall
            speed = self.speed
            if self.vesc_speed is not None and self.vesc_wall is not None and time.monotonic() - self.vesc_wall <= float(self.p['vesc_timeout']):
                speed = self.vesc_speed
            yaw_rate = self.yaw_rate
        if pose is None or wall is None or time.monotonic() - wall > float(self.p['odom_timeout']):
            self.stop()
            self.get_logger().warning('no fresh pose: stopped', throttle_duration_sec=2.0)
            return
        try:
            with self.lock:
                if self.cfg.obstacle_mode:
                    now = self.now()
                    self.pusher.set_obstacles(self.static_obstacles + self._not_ball(self.obstacle_tracker.obstacles(now)), now)
                    self.get_logger().info('obstacles known: %d (tracked %d), plan: %s, mode %s'
                                           % (len(self.pusher.obstacles), len(self.obstacle_tracker.tracks),
                                              'yes' if self.pusher.plan is not None else 'no', self.pusher.mode),
                                           throttle_duration_sec=2.0)
                v_cmd, steer = self.pusher.update(self.now(), pose, speed, yaw_rate, t_pose=min(stamp, self.now()))
                n_jumps = getattr(self.pusher, 'pose_jumps', 0)
                if n_jumps != getattr(self, '_pose_jumps_logged', 0):
                    self._pose_jumps_logged = n_jumps
                    _, jd, jy = self.pusher.last_pose_jump
                    self.get_logger().warning('localisation jump %.2f m / %.1f deg (#%d): ball estimate kept relative to the '
                                              'car (pose_jump_follow)' % (jd, math.degrees(jy), n_jumps))
        except Exception as exc:                                    # never leave the last command running
            self.stop()
            self.get_logger().error(f'controller error, stopped: {exc!r}', throttle_duration_sec=1.0)
            return
        self.publish_drive(v_cmd, steer)
        self._check_motor(v_cmd)
        info = self.pusher.info
        self.mode_pub.publish(String(data=info['mode']))
        self.publish_marker(info)
        if self.plan_pub is not None and self.pusher.path is not self.plan_sent:
            self.publish_plan()

    def _check_motor(self, v_cmd):
        """Warn when /drive asks for >= 0.3 m/s but the VESC speed (/odom) stays at 0 for > 0.7 s: something between
        /drive and the motor is holding the car (a higher-priority mux input, the joystick link, an AEB/safety node, a
        VESC fault), not the controller.  Bag lidar_dbg_1203_1648: 16.5 s of such stops at 0.5 m/s with free space."""
        with self.lock:
            vs, vw = self.vesc_speed, self.vesc_wall
        now = time.monotonic()
        if vs is None or vw is None or now - vw > float(self.p['vesc_timeout']) or v_cmd < 0.3 or abs(vs) > 0.02:
            if getattr(self, '_motor_t0', None) is not None and now - self._motor_t0 > 0.7:
                self.get_logger().warning('motor moving again after %.1f s held at 0 m/s' % (now - self._motor_t0))
            self._motor_t0 = None
            return
        if getattr(self, '_motor_t0', None) is None:
            self._motor_t0 = now
        elif now - self._motor_t0 > 0.7:
            self.get_logger().warning(
                '/drive asks %.2f m/s but the VESC speed has been 0 for %.1f s: the command is not reaching the motor '
                '(mux priority input / joystick link / safety node / VESC fault?), not a controller stall'
                % (v_cmd, now - self._motor_t0), throttle_duration_sec=1.0)

    def publish_plan(self):
        """The active ball path around the car (2 m behind to 8 m ahead), as a LINE_STRIP."""
        from geometry_msgs.msg import Point
        path = self.pusher.path
        self.plan_sent = path
        m = Marker()
        m.header.frame_id = self.p['global_frame']
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'plan', 0, Marker.LINE_STRIP, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.03
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 0.2, 1.0
        b = self.pusher.info.get('ball')
        s0 = path.project(b)[0] if b is not None else 0.0
        m.points = [Point(x=float(q[0]), y=float(q[1]), z=0.02) for q in (path.at(s0 + d)[0] for d in np.arange(-2.0, 8.0, 0.1))]
        self.plan_pub.publish(m)

    def publish_marker(self, info):
        m = Marker()
        m.header.frame_id = self.p['global_frame']
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'ball', 0, Marker.SPHERE, Marker.ADD
        b = info['ball']
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(b[0]), float(b[1]), float(self.cfg.ball_radius)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.2
        held, lost = info['contact'], info['mode'] == 'SEARCH'
        m.color.a = 1.0
        m.color.r, m.color.g, m.color.b = (1.0, 0.0, 0.0) if lost else ((0.0, 1.0, 0.0) if held else (1.0, 0.9, 0.0))
        self.marker_pub.publish(m)


def make_executor(kind, logger=None):
    """'events' (default): rclpy's C++ EventsExecutor -- little Python overhead per message, which matters when a
    topic arrives fast (the gym publishes odom at 250 Hz; with the Python MultiThreadedExecutor the executor's own
    bookkeeping took the GIL from the control tick and /drive dropped to ~10 Hz).  'multi': MultiThreadedExecutor(4),
    the previous behaviour.  'single': SingleThreadedExecutor."""
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
    if kind == 'events':
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except Exception as exc:                                  # older rclpy: fall back
            if logger is not None:
                logger.warning(f'EventsExecutor unavailable ({exc!r}), using MultiThreadedExecutor')
            kind = 'multi'
    if kind == 'single':
        return SingleThreadedExecutor()
    return MultiThreadedExecutor(num_threads=4)


def main(args=None):
    rclpy.init(args=args)
    node = BallPushNode()
    executor = make_executor(str(node.p.get('executor', 'events')), node.get_logger())
    node.get_logger().info(f'executor: {type(executor).__name__}')
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C / launch shutdown: not an error
        pass
    except Exception as exc:                                    # e.g. "destruction was requested" during shutdown
        if rclpy.ok():
            raise
        node.get_logger().info(f'shutdown: {exc!r}')
    finally:
        try:
            node.stop()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
