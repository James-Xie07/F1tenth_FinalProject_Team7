"""Matplotlib figures for scenarios and episode traces (no ROS).  Imported lazily by the scripts."""
import math

import numpy as np

from .obstacles import Obstacle, body_polygon
from .physics import car_to_world, make_scoop


def _mpl():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    return plt


def draw_walls(ax, walls, xlim, ylim, res=0.05):
    gx, gy = np.arange(xlim[0], xlim[1], res), np.arange(ylim[0], ylim[1], res)
    X, Y = np.meshgrid(gx, gy)
    d = walls.dist(X.ravel(), Y.ravel()).reshape(X.shape)
    ax.imshow(d <= 0.02, extent=(gx[0], gx[-1], gy[0], gy[-1]), origin='lower', cmap='Greys', alpha=0.85, vmin=0, vmax=1.4,
              interpolation='nearest')


def draw_car(ax, pose, color='tab:blue', alpha=0.9, scoop='channel'):
    body = car_to_world(pose, body_polygon())
    ax.plot(body[:, 0], body[:, 1], color=color, lw=1.0, alpha=alpha)
    sc = car_to_world(pose, make_scoop(scoop))
    ax.plot(sc[:, 0], sc[:, 1], color=color, lw=1.0, alpha=alpha)


def draw_obstacles(ax, obstacles, t=0.0, color='tab:red', label=True):
    for i, o in enumerate(obstacles):
        o = o if isinstance(o, Obstacle) else Obstacle.from_dict(o)
        c = o.corners(t)
        ax.fill(c[:, 0], c[:, 1], color=color, alpha=0.55, lw=0, label='obstacle' if (label and i == 0) else None)
        if o.dynamic:
            p0, p1 = o.center(o.t0), o.center(o.t0 + (o.t_span if o.t_span > 0 else 3.0))
            ax.annotate('', p1, p0, arrowprops=dict(arrowstyle='->', color=color, lw=1.0))
            c0 = o.corners(0.0)
            ax.plot(c0[:, 0], c0[:, 1], color=color, lw=0.6, ls=':')


def scenario_extent(sc, path, pad=1.2, traces=()):
    s0, s1 = sc.start_s - 1.0, sc.start_s + ((sc.target_s - sc.start_s) % path.length) + 1.0
    pts = [path.at(np.arange(s0, s1, 0.2))[0], np.array([sc.car_pose[:2]]), np.array([sc.ball_xy])]
    for tr in traces:
        pts.append(tr)
    pts = np.vstack(pts)
    lo, hi = pts.min(0) - pad, pts.max(0) + pad
    return (lo[0], hi[0]), (lo[1], hi[1])


def plot_scenario(sc, walls, path, ax=None, traces=None, title=None, fn=None):
    """Scenario layout, optionally with episode traces: dict(label -> trace dict from episode.run)."""
    plt = _mpl()
    own = ax is None
    traces = traces or {}
    extra = [np.column_stack([tr['car_x'], tr['car_y']]) for tr in traces.values()]
    xlim, ylim = scenario_extent(sc, path, traces=extra)
    if own:
        w, h = xlim[1] - xlim[0], ylim[1] - ylim[0]
        fig, ax = plt.subplots(figsize=(min(14, 3 + 0.9 * w), min(12, 2.5 + 0.9 * h)))
    draw_walls(ax, walls, xlim, ylim)
    s0, s1 = sc.start_s - 1.0, sc.start_s + ((sc.target_s - sc.start_s) % path.length) + 1.0
    ref = path.at(np.arange(s0, s1, 0.05))[0]
    ax.plot(ref[:, 0], ref[:, 1], color='0.55', lw=0.8, ls='--', label='base ball path')
    draw_obstacles(ax, sc.obstacles)
    draw_car(ax, sc.car_pose, color='0.3')
    ax.plot(*sc.ball_xy, 'o', color='gold', mec='k', ms=5, label='ball start')
    ax.add_patch(plt.Circle(sc.target_xy, sc.target_radius, fill=False, color='tab:green', lw=1.5, label='target'))
    colors = ['tab:blue', 'tab:purple', 'tab:orange', 'tab:cyan']
    for k, (label, tr) in enumerate(traces.items()):
        c = colors[k % len(colors)]
        ax.plot(tr['car_x'], tr['car_y'], color=c, lw=1.0, alpha=0.8, label='%s rear axle' % label)
        ax.plot(tr['ball_x'], tr['ball_y'], color=c, lw=1.6, ls='-', alpha=0.45, label='%s ball' % label)
        for ev in tr.get('events', []):
            kind, x, y = ev['kind'], ev['x'], ev['y']
            if kind == 'car_obstacle' or kind == 'car_wall':
                ax.plot(x, y, 'X', color='red', ms=9, mec='k', label='car collision')
            elif kind == 'ball_obstacle':
                ax.plot(x, y, 's', color='orange', ms=6, mec='k', label='ball-obstacle contact')
            elif kind == 'contact_lost':
                ax.plot(x, y, 'v', color='magenta', ms=7, mec='k', label='contact lost')
        n = len(tr['car_x'])
        for i in range(0, n, max(1, n // 12)):
            draw_car(ax, (tr['car_x'][i], tr['car_y'][i], tr['car_yaw'][i]), color=c, alpha=0.35)
    h, l = ax.get_legend_handles_labels()
    uniq = dict(zip(l, h))
    ax.legend(uniq.values(), uniq.keys(), fontsize=7, loc='best', framealpha=0.85)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.set_title(title or '%s  (feasible=%s, bottleneck %.2f m)' % (sc.name, sc.feasible, sc.feasibility.get('bottleneck', math.nan)),
                 fontsize=9)
    if own and fn:
        ax.figure.tight_layout()
        ax.figure.savefig(fn, dpi=110)
        plt.close(ax.figure)
    return ax
