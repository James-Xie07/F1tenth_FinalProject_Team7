#!/usr/bin/env python3
"""Kick vs dribble clip (SIMULATION ONLY; EXPERIMENT_LOG E46): one corner segment (scripts/kick_bench.py) run twice,
dribble-only (SIMMAX) and with the hybrid kick controller (SIMHYBRID), rendered as the kick run with the dribble run
drawn as a grey "ghost" car + ball.  The text shows the planner's predicted saving at the moment it decided to kick and,
live, how far the kicked ball is ahead of the dribbled one; the final line compares the two finish times.

    python3 scripts/make_kick_video.py --map rtspielberg --corner 1 ../videos/64_kick_spielberg.gif
    python3 scripts/make_kick_video.py --scenario-file seg.json --t0 10 ... out.gif

Writes the two runs' traces / scenarios to --keep DIR (benchmark layout) when given.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

from ball_dribble import episode, kick  # noqa: E402
from ball_dribble.benchmark import controller_config, parse_overrides  # noqa: E402
from ball_dribble.episode import MODES  # noqa: E402
from ball_dribble.obstacles import body_polygon  # noqa: E402
from ball_dribble.physics import CarParams, car_to_world, make_scoop  # noqa: E402
from ball_dribble.scenarios import base_path, load_walls  # noqa: E402
from kick_bench import corners, progress, seg_scenario  # noqa: E402

MODE_COLORS = dict(PUSH='tab:green', APPROACH='tab:orange', CHASE='tab:orange', SEARCH='tab:red', BLOCKED='tab:purple',
                   REVERSE='tab:brown', KICK='tab:blue')


def run(scn, controller, over):
    cfg = controller_config(controller, scn, over)
    plans, box = [], {}
    orig = kick.plan_release

    def rec(*a, **k):
        d = orig(*a, **k)
        plans.append(dict(s_from=a[1], s_release=a[3], J_kick_total=d.get('J_kick_total'),
                          J_dribble_total=d.get('J_dribble_total'), s_cmp=d.get('s_cmp')))
        return d
    kick.plan_release = rec
    m, tr = episode.run(scn, cfg, car_prm=CarParams(max_accel=5.0, max_brake=5.0), hook=lambda t, p, c, b: box.update(p=p))
    kick.plan_release = orig
    log = list(getattr(box.get('p'), 'kick_log', []) or [])
    return m, tr, log, plans


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--map', default='rtspielberg')
    ap.add_argument('--corner', type=int, default=0)
    ap.add_argument('--before', type=float, default=60.0)
    ap.add_argument('--after', type=float, default=40.0)
    ap.add_argument('--kick', default='simhybrid')
    ap.add_argument('--drib', default='simmax')
    ap.add_argument('--set', action='append', default=[])
    ap.add_argument('--t0', type=float, default=None, help='clip start [s] (default: 6 s before the release)')
    ap.add_argument('--t1', type=float, default=None, help='clip end [s] (default: the slower run has finished)')
    ap.add_argument('--speedup', type=float, default=2.0)
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--view', type=float, default=9.0)
    ap.add_argument('--dpi', type=int, default=70)
    ap.add_argument('--title', default=None)
    ap.add_argument('--keep', default=None)
    a = ap.parse_args(argv)

    cs = corners(a.map)
    c = cs[a.corner]
    bp = base_path(a.map)
    L = bp.length
    s0 = (c[0] - min(a.before, c[2] - 1.0)) % L
    D = min(a.before, c[2] - 1.0) + (c[1] - c[0]) % L + a.after
    scn = seg_scenario(a.map, s0, D)
    md, trd, _, _ = run(scn, a.drib, {})
    mk, trk, log, plans = run(scn, a.kick, parse_overrides(a.set))
    print('dribble: %s %.2f s | kick: %s %.2f s, %s kicks' % (md['failure'], md.get('time_to_target') or math.nan,
                                                              mk['failure'], mk.get('time_to_target') or math.nan, mk['kicks']))
    if a.keep:
        for name, tr, m in (('drib', trd, md), ('kick', trk, mk)):
            os.makedirs(os.path.join(a.keep, 'traces'), exist_ok=True)
            os.makedirs(os.path.join(a.keep, 'scenarios'), exist_ok=True)
            tr2 = dict(tr)
            ev = tr2.pop('events', [])
            np.savez_compressed(os.path.join(a.keep, 'traces', '%s_%s.npz' % (scn.name, name)), events=json.dumps(ev, default=float), **tr2)
            scn.save(os.path.join(a.keep, 'scenarios', '%s_%s.json' % (scn.name, name)))
    # the committed plan (the one that was released) and its predicted saving
    t_rel = None
    k_mode = np.flatnonzero(np.asarray(trk['mode']) == MODES.index('KICK'))
    if len(k_mode):
        t_rel = float(trk['t'][k_mode[0]])
    pred = None
    for r in log:
        if r.get('s_release') is not None and r.get('corner') != 'target' and (t_rel is None or r['t'] <= t_rel):
            q = [p for p in plans if abs(p['s_release'] - r['s_release']) < 1e-6 and abs(p['s_from'] - r['s_from']) < 1e-6]
            if q and q[-1]['J_kick_total'] is not None:
                pred = dict(t=r['t'], saving=q[-1]['J_dribble_total'] - q[-1]['J_kick_total'],
                            d_cmp=(q[-1]['s_cmp'] - s0) % L, d_from=(r['s_from'] - s0) % L)
    pk = progress(a.map, s0, np.column_stack([trk['ball_x'], trk['ball_y']]))
    pd = progress(a.map, s0, np.column_stack([trd['ball_x'], trd['ball_y']]))
    tk, td = trk['t'], trd['t']

    def t_at(prog, t, d):
        i = np.flatnonzero(prog >= d)
        return float(t[i[0]]) if len(i) else math.nan
    actual = None
    if pred is not None:
        actual = (t_at(pd, td, pred['d_cmp']) - t_at(pd, td, pred['d_from'])) - \
                 (t_at(pk, tk, pred['d_cmp']) - t_at(pk, tk, pred['d_from']))
        print('planner: predicted saving %.2f s, actual %.2f s (ball from %.1f m to %.1f m of the segment)'
              % (pred['saving'], actual, pred['d_from'], pred['d_cmp']))

    t0 = a.t0 if a.t0 is not None else max(0.0, (t_rel or 0.0) - 6.0)
    t_end = max(tk[-1], td[-1])
    t1 = min(a.t1 if a.t1 is not None else t_end, t_end)
    walls = load_walls(scn.map)
    dt_frame = a.speedup / a.fps
    times = np.arange(t0, t1 + 1e-9, dt_frame)
    ik = np.minimum(np.searchsorted(tk, times), len(tk) - 1)
    idd = np.minimum(np.searchsorted(td, times), len(td) - 1)

    pad = a.view
    xs = np.r_[trk['car_x'][ik], trd['car_x'][idd]]
    ys = np.r_[trk['car_y'][ik], trd['car_y'][idd]]
    step = 0.04
    gx = np.arange(xs.min() - pad, xs.max() + pad, step)
    gy = np.arange(ys.min() - pad, ys.max() + pad, step)
    X, Y = np.meshgrid(gx, gy)
    wall = walls.dist(X.ravel(), Y.ravel()).reshape(X.shape) <= step / 2
    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    ax.imshow(wall, extent=(gx[0], gx[-1], gy[0], gy[-1]), origin='lower', cmap='Greys', vmin=0, vmax=1.3,
              interpolation='nearest')
    ax.plot(bp.xy[:, 0], bp.xy[:, 1], '--', color='0.55', lw=0.8)
    ax.add_patch(Circle(scn.target_xy, scn.target_radius, fill=False, color='tab:green', lw=1.5))
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    body_pts, scoop_pts = body_polygon(), make_scoop('channel')
    ghost = Polygon(body_pts, closed=True, fill=True, color='0.5', alpha=0.35, lw=0)
    ax.add_patch(ghost)
    ghost_ball = Circle((0, 0), 0.06, color='0.45', alpha=0.6, zorder=4)
    ax.add_patch(ghost_ball)
    body = Polygon(body_pts, closed=True, fill=False, color='tab:blue', lw=1.8)
    ax.add_patch(body)
    scoop_line, = ax.plot([], [], color='tab:blue', lw=1.8)
    trail, = ax.plot([], [], color='tab:green', lw=1.0, alpha=0.6)
    ball = Circle((0, 0), 0.06, color='yellowgreen', ec='k', lw=0.8, zorder=5)
    ax.add_patch(ball)
    txt = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=9, family='monospace',
                  bbox=dict(facecolor='white', alpha=0.85, edgecolor='none'))
    txt2 = ax.text(0.02, 0.02, '', transform=ax.transAxes, va='bottom', fontsize=9, family='monospace',
                   bbox=dict(facecolor='white', alpha=0.85, edgecolor='none'))
    ax.set_title(a.title or '%s, corner %d: kick (colour) vs dribble only (grey)' % (a.map[2:].capitalize(), a.corner),
                 fontsize=10)
    fig.tight_layout()
    fig.subplots_adjust(top=0.94)
    mk_arr = np.asarray(trk['mode'])
    i_kick = np.flatnonzero(mk_arr == MODES.index('KICK'))
    shadow = np.zeros(len(mk_arr), bool)                  # APPROACH between a release and the next PUSH = shadowing
    for i0 in i_kick:
        j = i0
        while j < len(mk_arr) and mk_arr[j] != MODES.index('PUSH'):
            shadow[j] = mk_arr[j] == MODES.index('APPROACH')
            j += 1

    def draw(k):
        i, j = ik[k], idd[k]
        tt = times[k]
        pose = (trk['car_x'][i], trk['car_y'][i], trk['car_yaw'][i])
        body.set_xy(car_to_world(pose, body_pts))
        sc = car_to_world(pose, scoop_pts)
        scoop_line.set_data(sc[:, 0], sc[:, 1])
        ghost.set_xy(car_to_world((trd['car_x'][j], trd['car_y'][j], trd['car_yaw'][j]), body_pts))
        ghost_ball.center = (trd['ball_x'][j], trd['ball_y'][j])
        ball.center = (trk['ball_x'][i], trk['ball_y'][i])
        j0 = max(0, i - 80)
        trail.set_data(trk['ball_x'][j0:i + 1], trk['ball_y'][j0:i + 1])
        mode = MODES[int(trk['mode'][i])] if 0 <= int(trk['mode'][i]) < len(MODES) else '?'
        body.set_color(MODE_COLORS.get(mode, 'tab:blue'))
        scoop_line.set_color(MODE_COLORS.get(mode, 'tab:blue'))
        if shadow[i]:
            mode = 'SHADOW'                                   # following the free ball ~10 cm behind
        lines = ['t %5.1f s  %-8s x%.0f speed' % (tt, mode, a.speedup),
                 'kick car  %4.2f m/s   ghost %4.2f m/s' % (trk['car_v'][i], trd['car_v'][j])]
        if pred is not None and tt >= pred['t']:
            lines.append('planner (t=%.1f): kick saves %.1f s' % (pred['t'], pred['saving']))
        if actual is not None and t_rel is not None and tt >= t_rel:
            lines.append('measured at the same point: %+.1f s' % actual)
        txt.set_text('\n'.join(lines))
        lead = pk[i] - pd[j]
        fin = ''
        if tt >= min(tk[-1], td[-1]):
            fin = '\nfinish: kick %.1f s, dribble %.1f s' % (mk.get('time_to_target') or math.nan,
                                                            md.get('time_to_target') or math.nan)
        txt2.set_text('kicked ball %+.1f m vs dribble-only ball%s' % (lead, fin))
        cx, cy = pose[0] + 1.5 * math.cos(pose[2]), pose[1] + 1.5 * math.sin(pose[2])
        ax.set_xlim(cx - a.view / 2, cx + a.view / 2)
        ax.set_ylim(cy - a.view / 2, cy + a.view / 2)
        return body, scoop_line, ball, trail, txt, txt2, ghost, ghost_ball

    anim = animation.FuncAnimation(fig, draw, frames=len(times), blit=False)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    writer = animation.PillowWriter(fps=a.fps) if a.out.endswith('.gif') else animation.FFMpegWriter(fps=a.fps)
    anim.save(a.out, writer=writer, dpi=a.dpi)
    print('%s: %d frames, %.1f MB' % (a.out, len(times), os.path.getsize(a.out) / 1e6))


if __name__ == '__main__':
    main()
