#!/usr/bin/env python3
"""Score one live run of launch/sim_obstacles.launch.py (ROS simulator) with the benchmark's success definition.

    python3 scripts/ros_episode_monitor.py scenario.json --timeout 90 --out result.json

Listens to /ego_racecar/odom (rear axle), /ball_sim_node/truth (true ball), /ball_sim_node/car_collision and
/ball_push_node/mode.  Success = the ball centre gets within target_radius of the target with no car-obstacle contact
(ball_sim_node's exact outline check) and no wall penetration (signed wall distance of the car outline, levine_2nd map).
Writes a JSON summary and a CSV trace next to it.
"""
import argparse
import json
import math
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import numpy as np                                                    # noqa: E402
import rclpy                                                          # noqa: E402
from geometry_msgs.msg import PointStamped                            # noqa: E402
from nav_msgs.msg import Odometry                                     # noqa: E402
from rclpy.node import Node                                           # noqa: E402
from std_msgs.msg import Bool, String                                 # noqa: E402

from ball_dribble.physics import footprint_points, make_scoop, rider_x, wall_clearance   # noqa: E402
from ball_dribble.scenarios import load_walls                         # noqa: E402


class Monitor(Node):
    def __init__(self, scn):
        super().__init__('ball_episode_monitor')
        self.scn = scn
        self.target = np.array(scn['target_xy'])
        self.walls = load_walls(scn['map'])
        self.foot = footprint_points(make_scoop('channel'))
        self.x_b = rider_x(make_scoop('channel'), 0.033)
        self.t0 = None
        self.pose = None
        self.ball = None
        self.mode = '?'
        self.rows = []
        self.collision_events, self.in_coll = 0, False
        self.wall_events, self.in_wall, self.min_wall = 0, False, math.inf
        self.reached_t = None
        self.modes = {}
        self.create_subscription(Odometry, '/ego_racecar/odom', self.odom, 10)
        self.create_subscription(PointStamped, '/ball_sim_node/truth', self.truth, 10)
        self.create_subscription(Bool, '/ball_sim_node/car_collision', self.coll, 10)
        self.create_subscription(String, '/ball_push_node/mode', self.mode_cb, 10)
        from ackermann_msgs.msg import AckermannDriveStamped
        self.drive_t = []                                   # wall-clock arrival times of /drive (rate check)
        self.create_subscription(AckermannDriveStamped, '/drive', self.drive_cb, 10)
        self.first_mode_t = {}                              # mode -> first time (s since t0) it was published

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        if self.t0 is None:
            self.t0 = self.now()
        c = wall_clearance(self.walls, self.pose, self.foot)
        self.min_wall = min(self.min_wall, c)
        if c < 0 and not self.in_wall:
            self.wall_events += 1
        self.in_wall = c < 0
        if self.ball is not None:
            t = self.now() - self.t0
            rider = np.array(self.pose[:2]) + self.x_b * np.array([math.cos(yaw), math.sin(yaw)])
            self.rows.append((t, *self.pose, float(msg.twist.twist.linear.x), *self.ball, float(np.hypot(*(self.ball - rider))), self.mode))
            if self.reached_t is None and np.hypot(*(self.ball - self.target)) <= self.scn['target_radius']:
                self.reached_t = t

    def truth(self, msg):
        self.ball = np.array([msg.point.x, msg.point.y])

    def coll(self, msg):
        if msg.data and not self.in_coll:
            self.collision_events += 1
        self.in_coll = bool(msg.data)

    def drive_cb(self, msg):
        self.drive_t.append(time.monotonic())

    def mode_cb(self, msg):
        self.mode = msg.data
        if self.t0 is not None and msg.data not in self.first_mode_t:
            self.first_mode_t[msg.data] = self.now() - self.t0
        self.modes[msg.data] = self.modes.get(msg.data, 0) + 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario')
    ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    scn = json.load(open(a.scenario))
    rclpy.init()
    node = Monitor(scn)
    wall0 = time.monotonic()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.t0 is not None and (node.reached_t is not None or node.now() - node.t0 > a.timeout):
            break
        if node.t0 is None and time.monotonic() - wall0 > 60.0:
            break
    rows = node.rows
    contact = float(np.mean([r[7] < 0.03 for r in rows])) if rows else 0.0
    res = dict(scenario=scn['name'], reached=node.reached_t is not None, time_to_target=node.reached_t,
               car_obstacle_collisions=node.collision_events, car_wall_collisions=node.wall_events,
               min_wall_clearance=node.min_wall, ball_in_scoop_share=contact, modes=node.modes,
               duration=(rows[-1][0] if rows else 0.0), samples=len(rows), first_mode_t=node.first_mode_t)
    dt = np.diff(node.drive_t) if len(node.drive_t) > 2 else np.zeros(0)
    if len(dt):
        res.update(drive_hz=float(1.0 / np.mean(dt)), drive_dt_p95=float(np.percentile(dt, 95)),
                   drive_dt_max=float(np.max(dt)), drive_gaps_over_0p1=int((dt > 0.1).sum()))
    res['success'] = bool(res['reached'] and res['car_obstacle_collisions'] == 0 and res['car_wall_collisions'] == 0)
    with open(a.out, 'w') as f:
        json.dump(res, f, indent=1, default=float)
    with open(a.out.replace('.json', '.csv'), 'w') as f:
        f.write('t,x,y,yaw,v,ball_x,ball_y,ball_scoop_dist,mode\n')
        for r in rows:
            f.write(','.join(str(v) for v in r) + '\n')
    print(json.dumps(res, default=float))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
