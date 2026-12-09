#!/usr/bin/env python3
"""Compare ball-detector settings offline on recorded camera frames (a rosbag or a folder of images).

Record on the car (REAL_CAR_GUIDE §5e): ~30-60 s, ball at 0.5-3.5 m, rolling, in the scoop, in bright and dark parts
of the track, and some frames without the ball:
    ros2 bag record -o cam_dbg /camera/camera/color/image_raw /camera/camera/aligned_depth_to_color/image_raw \
        /camera/camera/color/camera_info

Run (ROS Python for bags):
    source /opt/ros/jazzy/setup.bash
    PYTHONPATH=$PWD:$PYTHONPATH /usr/bin/python3 scripts/ball_detect_tune.py cam_dbg \
        [--set col_weak=12 --set max_ring=0.25 ...] [--pitch 15.5 --roll 4.3 --cam-z 0.189] [--floor] [--every 3]
        [--save-dir frames_out]
    python3 scripts/ball_detect_tune.py some_folder_with_pngs/          # images only (no depth: ground-plane check)

For each setting ('core' = the 12-02 detector, 'robust' = the default since 12-09, and 'robust' with your --set
overrides) it prints the share of frames with a detection, the distance distribution of the detections (from depth),
the median measured ball height (must be ~0.034 m) and the largest jump between consecutive detections (a jump of
metres = a ghost).  --floor also fits the floor plane in every 10th depth image and prints the camera pitch / roll /
height it measures, and then uses its median as the camera pose.  --save-dir writes annotated frames (one colour per
setting) so you can see what each one picked.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ball_dribble.ball_vision import camera_to_car, detect, fit_floor, pitch_from_ball  # noqa: E402

COLORS = [(0, 0, 255), (0, 255, 0), (255, 0, 255), (255, 255, 0)]


def frames_from_bag(path, every):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from replay_lidar_bag import read_bag
    from ball_dribble.ball_detector_node import imgmsg_to_bgr, imgmsg_to_depth
    K, depth, k = None, None, 0
    topics = ['/camera/camera/color/image_raw', '/camera/camera/aligned_depth_to_color/image_raw',
              '/camera/camera/color/camera_info']
    for tp, m, _ in read_bag(path, topics):
        if tp.endswith('camera_info'):
            K = (m.k[0], m.k[4], m.k[2], m.k[5])
        elif tp.endswith('aligned_depth_to_color/image_raw'):
            depth = imgmsg_to_depth(m, 0.001)
        elif K is not None:
            k += 1
            if k % every == 0:
                yield imgmsg_to_bgr(m), depth, K


def frames_from_dir(path, every, K):
    files = sorted([p for p in Path(path).iterdir() if p.suffix.lower() in ('.png', '.jpg', '.jpeg')])
    for i, f in enumerate(files):
        if i % every == 0:
            img = cv2.imread(str(f))
            if img.shape[:2] != (480, 640):
                img = cv2.resize(img, (640, 480), interpolation=cv2.INTER_AREA)
            yield img, None, K


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source', help='rosbag directory or a folder of images')
    ap.add_argument('--set', action='append', default=[], help='override for the third setting, e.g. col_weak=12')
    ap.add_argument('--pitch', type=float, default=15.5, help='cam_pitch_deg')
    ap.add_argument('--roll', type=float, default=4.3, help='cam_roll_deg (positive: left side up)')
    ap.add_argument('--cam-z', type=float, default=0.189)
    ap.add_argument('--floor', action='store_true', help='measure the camera pose from the floor in the depth images')
    ap.add_argument('--cam-x', type=float, default=0.295)
    ap.add_argument('--cam-y', type=float, default=0.035)
    ap.add_argument('--every', type=int, default=1, help='use every n-th frame')
    ap.add_argument('--save-dir')
    a = ap.parse_args()
    base = dict(h_min=20, h_max=48, s_min=58, v_min=23, pitch_rad=math.radians(a.pitch), roll_rad=math.radians(a.roll),
                cam_z=a.cam_z)
    over = {k: json.loads(v) for k, v in (it.split('=', 1) for it in a.set)}
    settings = {'core (12-02)': dict(base, detector='core'), 'robust': dict(base, detector='robust')}
    if over:
        settings['robust + ' + ' '.join(a.set)] = dict(base, detector='robust', **over)
    K0 = (612.198, 612.150, 303.5, 246.2)
    src = Path(a.source)
    is_bag = src.is_dir() and (any(src.glob('*.mcap')) or any(src.glob('*.db3')) or (src / 'metadata.yaml').exists())
    frames = frames_from_bag(src, a.every) if is_bag else frames_from_dir(src, a.every, K0)
    res = {k: dict(n=0, found=0, dist=[], h=[], pitch=[], last=None, jump=0.0) for k in settings}
    floors = []
    if a.save_dir:
        Path(a.save_dir).mkdir(parents=True, exist_ok=True)
    mount = (a.cam_x, a.cam_y, a.cam_z)
    for fi, (bgr, depth, K) in enumerate(frames):
        out = bgr.copy() if a.save_dir else None
        if a.floor and depth is not None and fi % 10 == 0:
            f = fit_floor(depth, K, bgr)
            if f is not None and f['inliers'] > 0.8:
                floors.append((f['pitch_deg'], f['roll_deg'], f['height']))
                if len(floors) >= 3:
                    pm, rm, zm = np.median(np.array(floors), axis=0)
                    mount = (a.cam_x, a.cam_y, zm)
                    for prm in settings.values():
                        prm.update(pitch_rad=math.radians(pm), roll_rad=math.radians(rm), cam_z=zm)
        for ci, (name, prm) in enumerate(settings.items()):
            d = detect(bgr, depth, K, prm)
            r = res[name]
            r['n'] += 1
            if d is None:
                continue
            ok = d['z_surface'] is not None or depth is None
            r['found'] += ok
            if d['z_surface'] is not None:
                z = d['z_surface'] + 0.0335
                opt = [(d['cx'] - K[2]) * z / K[0], (d['cy'] - K[3]) * z / K[1], z]
                pt = camera_to_car(opt, prm['pitch_rad'], mount, prm['roll_rad'])
                r['dist'].append(float(pt[0]))
                if r['last'] is not None and fi - r['last'][0] <= 2:
                    r['jump'] = max(r['jump'], math.hypot(pt[0] - r['last'][1], pt[1] - r['last'][2]))
                r['last'] = (fi, float(pt[0]), float(pt[1]))
                if 0.4 < z < 2.5:
                    r['h'].append(float(pt[2]))
                    pe = pitch_from_ball(opt, prm['cam_z'], 0.0335)
                    if pe is not None and abs(prm['roll_rad']) < 1e-9:
                        r['pitch'].append(math.degrees(pe))
            if out is not None:
                cv2.circle(out, (d['cx'], d['cy']), int(round(d['r'])) + 2 * ci, COLORS[ci % 4], 2)
        if out is not None:
            for ci, name in enumerate(settings):
                cv2.putText(out, name, (5, 15 + 15 * ci), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLORS[ci % 4], 1)
            cv2.imwrite(str(Path(a.save_dir) / ('frame_%05d.jpg' % fi)), out)
    if floors:
        f = np.array(floors)
        print('floor fit (%d depth frames): pitch %.1f [%.1f..%.1f] deg, roll %.1f deg, height %.3f m  -> cam_pitch_deg / '
              'cam_roll_deg / cam_z' % (len(f), np.median(f[:, 0]), f[:, 0].min(), f[:, 0].max(), np.median(f[:, 1]),
                                       np.median(f[:, 2])))
    for name, r in res.items():
        line = '%-28s detected in %d/%d frames (%.0f %%)' % (name, r['found'], r['n'], 100.0 * r['found'] / max(r['n'], 1))
        if r['dist']:
            q = np.percentile(r['dist'], [5, 50, 95])
            line += ' | x ahead p5/50/95 %.2f/%.2f/%.2f m' % tuple(q)
        if len(r['h']) >= 5:
            line += ' | ball height median %.3f m' % np.median(r['h'])
            if r['pitch']:
                line += ' -> pitch that fits %.1f deg' % np.median(r['pitch'])
        if r['dist']:
            line += ' | largest jump between detections %.2f m' % r['jump']
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
