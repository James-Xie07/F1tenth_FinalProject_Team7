#!/usr/bin/env python3
"""Real car, parked: is the ball detected at a marked spot, and how accurately?  (REAL_CAR_GUIDE §5d)

Run the camera and ball_detector_node (REAL_CAR_GUIDE §4, step 1), put the ball at a measured spot (distances from the
REAR AXLE, x forward, y left), then:

    python3 scripts/check_ball_visibility.py 1.5 0.0          # ball 1.5 m ahead on the centre line
    python3 scripts/check_ball_visibility.py 1.0 0.3 --time 5

Listens to /ball/position for --time seconds and prints the detection rate (the camera runs at ~30 Hz) and the median
reported position minus the expected one.  Interactive mode (no arguments): asks for x y, measures, repeats, and prints a
table at the end (Ctrl-D to finish).
"""
import argparse
import sys
import time

import numpy as np


def measure(node, rclpy, seconds):
    node.pts.clear()
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return np.array(node.pts) if node.pts else np.zeros((0, 2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('x', type=float, nargs='?')
    ap.add_argument('y', type=float, nargs='?', default=0.0)
    ap.add_argument('--time', type=float, default=3.0)
    ap.add_argument('--topic', default='/ball/position')
    ap.add_argument('--rate', type=float, default=30.0, help='camera frame rate, for the detection rate')
    a = ap.parse_args()
    import rclpy
    from geometry_msgs.msg import PointStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = Node('check_ball_visibility')
    node.pts = []
    node.create_subscription(PointStamped, a.topic, lambda m: node.pts.append((m.point.x, m.point.y)), qos_profile_sensor_data)
    spots = [(a.x, a.y)] if a.x is not None else None
    rows = []
    while True:
        if spots is not None:
            if not spots:
                break
            x, y = spots.pop(0)
        else:
            try:
                s = input('ball at x y [m from the rear axle] (Ctrl-D to finish): ').split()
            except EOFError:
                break
            if len(s) < 1:
                continue
            x, y = float(s[0]), float(s[1]) if len(s) > 1 else 0.0
        P = measure(node, rclpy, a.time)
        rate = len(P) / (a.time * a.rate)
        if len(P):
            mx, my = np.median(P[:, 0]), np.median(P[:, 1])
            print('  (%.2f, %+.2f): detected %3.0f %% of frames, median (%.3f, %+.3f), error dx %+.3f dy %+.3f m, spread %.3f m'
                  % (x, y, 100 * min(rate, 1.0), mx, my, mx - x, my - y, float(np.std(np.hypot(P[:, 0] - mx, P[:, 1] - my)))))
        else:
            print('  (%.2f, %+.2f): NOT detected' % (x, y))
            mx = my = float('nan')
        rows.append((x, y, rate, mx - x, my - y))
    if len(rows) > 1:
        print('\n   x      y   detected   dx      dy')
        for x, y, rate, dx, dy in rows:
            print('%5.2f  %+5.2f   %5.0f %%  %+.3f  %+.3f' % (x, y, 100 * min(rate, 1.0), dx, dy))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
