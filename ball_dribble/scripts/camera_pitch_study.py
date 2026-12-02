#!/usr/bin/env python3
"""Where can the camera see the ball, as a function of the mount pitch?  (EXPERIMENT_LOG E22)

Uses physics.Camera (RealSense colour FOV at 640x480: 55.2 x 42.8 deg, depth aligned to colour; lens cam_x 0.295 m ahead of the rear
axle, cam_z 0.175 m high; the whole ball must be inside the image) and prints, per pitch: whether the ball resting in the
scoop is visible, and the nearest / farthest distance ahead of the rear axle at which a ball on the centre line, and
0.3 m to the side, is visible.

    python3 scripts/camera_pitch_study.py [--z 0.175] [--x 0.295] [--vfov 42.8] [--hfov 55.2] [--apex 0.52]
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ball_dribble.physics import Camera, CameraParams  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--z', type=float, default=0.175)
ap.add_argument('--x', type=float, default=0.295)
ap.add_argument('--vfov', type=float, default=42.8, help='full vertical FOV [deg] (check: 2 atan(h / 2 fy) from camera_info)')
ap.add_argument('--hfov', type=float, default=55.2, help='full horizontal FOV [deg]: 2 atan(w / 2 fx)')
ap.add_argument('--apex', type=float, default=0.52)
ap.add_argument('--pitches', type=float, nargs='*', default=[10, 12, 14, 15, 16, 18, 20, 22, 25, 30])
a = ap.parse_args()
r = 0.033
held = a.apex + r
xs = np.arange(0.3, 4.6, 0.01)
print('pitch | ball in scoop (x=%.3f) | centre line: visible from .. to [m ahead of rear axle] | 0.3 m to the side | '
      'scoop margin [deg]' % held)
for p in a.pitches:
    cam = Camera(CameraParams(x=a.x, z=a.z, pitch=math.radians(p), vfov=math.radians(a.vfov / 2),
                              fov=math.radians(a.hfov / 2), p_detect=1.0, range_sigma0=0, range_sigma2=0, bearing_sigma=0))
    vis = lambda x, y: cam.sense((0.0, 0.0, 0.0), np.array([x, y]), r, None) is not None
    c = [x for x in xs if vis(x, 0.0)]
    s = [x for x in xs if vis(x, 0.3)]
    dz, dh = a.z - r, held - a.x
    margin = p + a.vfov / 2 - math.degrees(math.asin(r / math.hypot(dz, dh))) - math.degrees(math.atan2(dz, dh))
    print('%5.1f | %-5s | %.2f .. %s | %s | %+.1f' % (
        p, vis(held, 0.0), min(c) if c else float('nan'), ('%.2f' % max(c)) + (' (depth limit)' if c and max(c) > 4.2 else '') if c else '-',
        ('%.2f .. %.2f' % (min(s), max(s))) if s else '-', margin))
