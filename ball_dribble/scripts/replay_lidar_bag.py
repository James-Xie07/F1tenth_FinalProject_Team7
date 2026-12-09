#!/usr/bin/env python3
"""Replay a real-car rosbag through the LiDAR obstacle detector offline: what it saw, why, and what other settings do.

Record on the car (REAL_CAR_GUIDE §5e) at least /scan, /pf/pose/odom, /map (start the recording BEFORE the map
server, or the latched /map is missed: then pass --map with the map YAML), optionally /ball_push_node/ball and
/lidar_obstacles.  Then, with ROS sourced (ROS Python, not the venv):

    source /opt/ros/jazzy/setup.bash
    PYTHONPATH=$PWD:$PYTHONPATH /usr/bin/python3 scripts/replay_lidar_bag.py BAG_DIR [--map map.yaml] \
        [--det car | --det key=value ...] [--compare] [--out replay.png] [--odom-is-rear-axle]

Prints per 2 s: obstacles, non-wall points per scan, the WALL RESIDUAL (median distance from scan points near a wall
to the mapped wall: ~0.02-0.04 m = the scan lies on the map; > ~0.08 m = localisation / timing / map mismatch, the
source of phantom obstacles), the scan-to-pose time offset and the yaw rate.  --compare runs the old defaults and the
real-car settings side by side.  The figure shows the map, the car path, all non-wall points (coloured by time) and
the final obstacles of each setting.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    p = Path(path)
    storage = 'mcap' if any(p.glob('*.mcap')) or p.suffix == '.mcap' else 'sqlite3'
    if p.is_dir() and (p / 'metadata.yaml').exists():
        # a renamed bag file (e.g. cam_dbg_0-001.mcap after a copy) no longer matches metadata.yaml: open the file itself
        import yaml
        listed = (yaml.safe_load(open(p / 'metadata.yaml')).get('rosbag2_bagfile_information', {})
                  .get('relative_file_paths', []))
        files = sorted(p.glob('*.mcap')) or sorted(p.glob('*.db3'))
        if listed and not all((p / f).exists() for f in listed) and len(files) == 1:
            print('metadata.yaml lists %s, not found: reading %s' % (', '.join(listed), files[0].name))
            path = files[0]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in topics if t not in types]
    if missing:
        print('not in the bag:', ', '.join(missing))
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic in cls:
            yield topic, deserialize_message(data, cls[topic]), t_ns * 1e-9


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class MapFromYaml:
    """Stand-in for an OccupancyGrid built from a map_server YAML + image."""

    def __init__(self, yaml_file):
        import yaml
        from PIL import Image
        meta = yaml.safe_load(open(yaml_file))
        img = np.array(Image.open(Path(yaml_file).resolve().parent / meta['image']).convert('L'), float)
        occ = (255 - img) / 255.0 if not meta.get('negate', 0) else img / 255.0
        data = np.where(occ > meta.get('occupied_thresh', 0.65), 100, np.where(occ < meta.get('free_thresh', 0.196), 0, -1))
        data = data[::-1]                                    # image row 0 = top; OccupancyGrid row 0 = bottom (origin)

        class O:
            pass
        self.info = O()
        self.info.width, self.info.height, self.info.resolution = img.shape[1], img.shape[0], float(meta['resolution'])
        self.info.origin = O()
        self.info.origin.position = O()
        self.info.origin.position.x, self.info.origin.position.y = map(float, meta['origin'][:2])
        self.info.origin.orientation = O()
        self.info.origin.orientation.x = self.info.origin.orientation.y = self.info.origin.orientation.z = 0.0
        self.info.origin.orientation.w = 1.0
        self.data = data.astype(np.int16).ravel().tolist()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--map', help='map YAML (if /map is not in the bag)')
    ap.add_argument('--det', action='append', default=[], help="'car' or DetectorParams key=value")
    ap.add_argument('--compare', action='store_true', help='old defaults vs real-car settings')
    ap.add_argument('--odom-is-rear-axle', action='store_true', help='/pf/pose/odom is the rear axle (default: LiDAR pose)')
    ap.add_argument('--lidar-offset', type=float, default=0.275)
    ap.add_argument('--out', default='replay_lidar.png')
    a = ap.parse_args()

    import json
    from ball_dribble.lidar_obstacles import CAR_DETECTOR, DetectorParams, LidarObstacleDetector, LidarParams
    from ball_dribble.mapwalls import MapWalls

    def det_kw(items):
        kw = {}
        for it in items:
            if it == 'car':
                kw.update(CAR_DETECTOR)
            else:
                k, v = it.split('=', 1)
                kw[k] = json.loads(v)
        return kw
    settings = {'old defaults': {}, 'car settings': dict(CAR_DETECTOR)} if a.compare else {'given': det_kw(a.det)}

    msgs = list(read_bag(a.bag, ['/scan', '/pf/pose/odom', '/map', '/ball_push_node/ball', '/lidar_obstacles']))
    grid = next((m for tp, m, _ in msgs if tp == '/map'), None)
    if grid is None:
        if not a.map:
            print('no /map in the bag: pass --map your_map.yaml')
            return 1
        grid = MapFromYaml(a.map)
    walls = MapWalls(grid)
    dets = {k: LidarObstacleDetector(walls, DetectorParams(**kw), LidarParams()) for k, kw in settings.items()}

    poses, ball, path, allpts = [], None, [], {k: [] for k in dets}
    t_log, acc = None, {k: dict(n=0, nonwall=0, resid=[], age=[]) for k in dets}
    yaw_rate = 0.0
    recorded_obs = []
    for tp, m, t_bag in msgs:
        if tp == '/pf/pose/odom':
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            x, y = m.pose.pose.position.x, m.pose.pose.position.y
            if a.odom_is_rear_axle:
                x, y = x + a.lidar_offset * math.cos(yaw), y + a.lidar_offset * math.sin(yaw)
            if poses and stamp(m) > poses[-1][0] + 1e-4:
                yaw_rate = ((yaw - poses[-1][3] + math.pi) % (2 * math.pi) - math.pi) / (stamp(m) - poses[-1][0])
            poses.append((stamp(m), x, y, yaw))
            poses = poses[-50:]
            path.append((x, y))
        elif tp == '/ball_push_node/ball':
            ball = (m.pose.position.x, m.pose.position.y) if m.action == 0 else None
        elif tp == '/lidar_obstacles':
            recorded_obs = [(mk.pose.position.x, mk.pose.position.y, mk.scale.x / 2) for mk in m.markers if mk.action == 0]
        elif tp == '/scan' and len(poses) >= 2:
            ts = stamp(m)
            # pose interpolated to the scan time (as lidar_obstacle_node does)
            i = len(poses) - 1
            while i > 0 and poses[i - 1][0] > ts:
                i -= 1
            pa, pb = (poses[i - 1], poses[i]) if i > 0 else (poses[0], poses[1])
            u = (ts - pa[0]) / max(pb[0] - pa[0], 1e-4)
            u = min(max(u, -2.0), 3.0)
            dyaw = (pb[3] - pa[3] + math.pi) % (2 * math.pi) - math.pi
            pose = (pa[1] + u * (pb[1] - pa[1]), pa[2] + u * (pb[2] - pa[2]), pa[3] + u * dyaw)
            r = np.asarray(m.ranges, float)
            ang = m.angle_min + m.angle_increment * np.arange(len(r))
            for k, d in dets.items():
                d.lidar.range_min, d.lidar.range_max = m.range_min, m.range_max
                d.lidar.fov = float(ang[-1] - ang[0])
                d.update(r, ang, pose, ball, t=ts)
                st = d.stats
                ac = acc[k]
                ac['n'] += 1
                ac['nonwall'] += st['nonwall']
                if math.isfinite(st['wall_resid']):
                    ac['resid'].append(st['wall_resid'])
                ac['age'].append(ts - poses[-1][0])
                if len(d.last_points):
                    allpts[k].append(np.column_stack([d.last_points, np.full(len(d.last_points), ts)]))
            if t_log is None:
                t_log = ts
            if ts - t_log >= 2.0:
                for k, d in dets.items():
                    ac = acc[k]
                    print('t %7.1f  %-13s obstacles %2d | non-wall pts/scan %5.1f | wall residual %.3f m | scan-pose %+.3f s | '
                          'yaw rate %+.2f' % (ts, k, len(d.obstacles()), ac['nonwall'] / max(ac['n'], 1),
                                               np.median(ac['resid']) if ac['resid'] else math.nan,
                                               np.median(ac['age']) if ac['age'] else math.nan, yaw_rate))
                    acc[k] = dict(n=0, nonwall=0, resid=[], age=[])
                t_log = ts

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, len(dets), figsize=(9 * len(dets), 8), squeeze=False)
    free = np.array(grid.data).reshape(grid.info.height, grid.info.width) == 0
    ox, oy, res = grid.info.origin.position.x, grid.info.origin.position.y, grid.info.resolution
    ext = [ox, ox + res * grid.info.width, oy, oy + res * grid.info.height]
    P = np.array(path) if path else np.zeros((0, 2))
    for ax, (k, d) in zip(axs[0], dets.items()):
        ax.imshow(free, origin='lower', extent=ext, cmap='gray', vmin=-1, vmax=1.5)
        if len(P):
            ax.plot(P[:, 0], P[:, 1], 'c-', lw=1, label='LiDAR path')
        if allpts[k]:
            Q = np.vstack(allpts[k])[::3]
            sc = ax.scatter(Q[:, 0], Q[:, 1], c=Q[:, 2] - Q[0, 2], s=1, cmap='plasma', label='non-wall scan points')
            fig.colorbar(sc, ax=ax, label='time [s]')
        for o in d.obstacles():
            ax.add_patch(plt.Circle((o.x, o.y), o.radius, fill=False, color='r', lw=2))
        for x, y, r in recorded_obs:
            ax.add_patch(plt.Circle((x, y), r, fill=False, color='lime', lw=1, ls='--'))
        dr = getattr(d, 'dropped', {})
        ax.set_title('%s: %d obstacles at the end (red; recorded /lidar_obstacles green)\ndropped: %s' % (k, len(d.obstacles()), dr))
        if len(P):
            ax.set_xlim(P[:, 0].min() - 3, P[:, 0].max() + 3)
            ax.set_ylim(P[:, 1].min() - 3, P[:, 1].max() + 3)
        ax.set_aspect('equal')
        ax.legend(loc='upper right', fontsize=8)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print('wrote', a.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
