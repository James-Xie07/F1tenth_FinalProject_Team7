#!/usr/bin/env python3
"""Render a simulation run (benchmark output: traces/<name>.npz + scenarios/<name>.json) as an animated GIF.

    python3 scripts/make_video.py results/r3_final levine2nd_level4_s0 videos/static_level4.gif [--t0 0] [--t1 30]
            [--speedup 3] [--fps 10] [--view 7] [--title "..."]

Camera follows the car (view x view metres).  Drawn: walls, ball path (dashed), obstacles (moving ones where they are at
that moment), car body + scoop, ball and its trail, target circle; text: mode, time, car speed, ball-scoop distance.
GIF needs only Pillow; with imageio-ffmpeg installed, a .mp4 output name works too.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

from ball_dribble.episode import MODES  # noqa: E402
from ball_dribble.obstacles import Obstacle, body_polygon  # noqa: E402
from ball_dribble.physics import car_to_world, make_scoop  # noqa: E402
from ball_dribble.scenarios import Scenario, base_path, load_walls  # noqa: E402

MODE_COLORS = dict(PUSH='tab:green', APPROACH='tab:orange', CHASE='tab:orange', SEARCH='tab:red', BLOCKED='tab:purple',
                   REVERSE='tab:brown', KICK='tab:blue')


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('scenario')
    ap.add_argument('out')
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=None)
    ap.add_argument('--speedup', type=float, default=3.0)
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--view', type=float, default=7.0)
    ap.add_argument('--title', default=None)
    ap.add_argument('--dpi', type=int, default=70)
    ap.add_argument('--minimap', action='store_true', help='inset with the whole track and the car (long tracks)')
    ap.add_argument('--duration', type=float, default=None,
                    help='target clip length [s]: sets --speedup (at least 1) from the run length')
    ap.add_argument('--scoop', default='channel', help="pusher drawn: channel (simulator default) or notch (the real car's V notch, apex 0.50)")
    a = ap.parse_args(argv)

    tr = np.load(os.path.join(a.run_dir, 'traces', a.scenario + '.npz'), allow_pickle=True)
    with open(os.path.join(a.run_dir, 'scenarios', a.scenario + '.json')) as f:
        scn = Scenario.from_dict(json.load(f))
    walls, bp = load_walls(scn.map), base_path(scn.map)
    obstacles = [Obstacle.from_dict(o) for o in scn.obstacles]
    t = tr['t']
    t1 = t[-1] if a.t1 is None else min(a.t1, t[-1])
    if a.duration:
        a.speedup = max(1.0, round((t1 - a.t0) / a.duration))
    dt_frame = a.speedup / a.fps
    frames = np.searchsorted(t, np.arange(a.t0, t1 + 1e-9, dt_frame))
    frames = frames[frames < len(t)]

    # static background: walls over the whole run's extent
    pad = a.view
    xs, ys = np.r_[tr['car_x'][frames], tr['ball_x'][frames]], np.r_[tr['car_y'][frames], tr['ball_y'][frames]]
    step = 0.04 if max(np.ptp(xs), np.ptp(ys)) < 40.0 else 0.08           # big tracks: coarser wall image
    gx = np.arange(xs.min() - pad, xs.max() + pad, step)
    gy = np.arange(ys.min() - pad, ys.max() + pad, step)
    X, Y = np.meshgrid(gx, gy)
    wall = walls.dist(X.ravel(), Y.ravel()).reshape(X.shape) <= step / 2

    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    ax.imshow(wall, extent=(gx[0], gx[-1], gy[0], gy[-1]), origin='lower', cmap='Greys', vmin=0, vmax=1.3,
              interpolation='nearest')
    ax.plot(bp.xy[:, 0], bp.xy[:, 1], '--', color='0.55', lw=0.8)
    ax.plot(np.r_[bp.xy[-1:, 0], bp.xy[:1, 0]], np.r_[bp.xy[-1:, 1], bp.xy[:1, 1]], '--', color='0.55', lw=0.8)
    ax.add_patch(Circle(scn.target_xy, scn.target_radius, fill=False, color='tab:green', lw=1.5))
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    obs_patches = []
    for o in obstacles:
        p = Polygon(o.corners(0.0), closed=True, color='tab:red', alpha=0.7)
        ax.add_patch(p)
        obs_patches.append(p)
    body_pts, scoop_pts = body_polygon(), make_scoop(a.scoop, apex_x=0.50 if a.scoop == 'notch' else None)
    body = Polygon(body_pts, closed=True, fill=False, color='tab:blue', lw=1.5)
    ax.add_patch(body)
    scoop_line, = ax.plot([], [], color='tab:blue', lw=1.5)
    trail, = ax.plot([], [], color='tab:green', lw=1.0, alpha=0.6)
    ball = Circle((0, 0), 0.06, color='yellowgreen', ec='k', lw=0.8, zorder=5)   # drawn 2x size to be visible
    ax.add_patch(ball)
    txt = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=10, family='monospace',
                  bbox=dict(facecolor='white', alpha=0.8, edgecolor='none'))
    ax.set_title(a.title or a.scenario, fontsize=10)
    fig.tight_layout()
    if '\n' in (a.title or ''):                                          # two-line title: keep room above the map
        fig.subplots_adjust(top=0.90)
    mini_car = mini_ball = None
    if a.minimap:
        pos = ax.get_position()                                         # inside the map's top-right corner
        w, h = 0.30 * pos.width, 0.30 * pos.height
        mx = fig.add_axes([pos.x1 - w - 0.01, pos.y1 - h - 0.01, w, h])
        mx.plot(bp.xy[:, 0], bp.xy[:, 1], color='0.3', lw=0.8)
        for o in obstacles:
            c = o.center(0.0)
            mx.plot(c[0], c[1], '.', color='tab:red', ms=2)
        mini_ball, = mx.plot([], [], 'o', color='yellowgreen', mec='k', ms=4)
        mini_car, = mx.plot([], [], 's', color='tab:blue', ms=4)
        mx.set_aspect('equal')
        mx.set_xticks([])
        mx.set_yticks([])
        mx.patch.set_alpha(0.85)

    def draw(k):
        i = frames[k]
        pose = (tr['car_x'][i], tr['car_y'][i], tr['car_yaw'][i])
        body.set_xy(car_to_world(pose, body_pts))
        sc = car_to_world(pose, scoop_pts)
        scoop_line.set_data(sc[:, 0], sc[:, 1])
        ball.center = (tr['ball_x'][i], tr['ball_y'][i])
        j0 = max(0, i - int(4.0 / max(t[1] - t[0], 1e-3)))
        trail.set_data(tr['ball_x'][j0:i + 1], tr['ball_y'][j0:i + 1])
        for o, p in zip(obstacles, obs_patches):
            if o.dynamic:
                p.set_xy(o.corners(t[i]))
        mode = MODES[int(tr['mode'][i])] if 0 <= int(tr['mode'][i]) < len(MODES) else '?'
        body.set_color(MODE_COLORS.get(mode, 'tab:blue'))
        scoop_line.set_color(MODE_COLORS.get(mode, 'tab:blue'))
        txt.set_text('t %5.1f s   %-8s\nv %4.2f m/s  ball-scoop %4.2f m\nx%.0f speed' % (t[i], mode, tr['car_v'][i],
                                                                                        tr['ball_car_dist'][i], a.speedup))
        if mini_car is not None:
            mini_car.set_data([pose[0]], [pose[1]])
            mini_ball.set_data([tr['ball_x'][i]], [tr['ball_y'][i]])
        cx, cy = pose[0] + 1.2 * math.cos(pose[2]), pose[1] + 1.2 * math.sin(pose[2])
        ax.set_xlim(cx - a.view / 2, cx + a.view / 2)
        ax.set_ylim(cy - a.view / 2, cy + a.view / 2)
        return body, scoop_line, ball, trail, txt

    anim = animation.FuncAnimation(fig, draw, frames=len(frames), blit=False)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    writer = animation.PillowWriter(fps=a.fps) if a.out.endswith('.gif') else animation.FFMpegWriter(fps=a.fps)
    anim.save(a.out, writer=writer, dpi=a.dpi)
    print('%s: %d frames, %.1f MB' % (a.out, len(frames), os.path.getsize(a.out) / 1e6))


if __name__ == '__main__':
    main()
