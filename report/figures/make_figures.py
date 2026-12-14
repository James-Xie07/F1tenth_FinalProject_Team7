#!/usr/bin/env python3
"""Figures of the final report (SVG, vector).  Run from the repo root:

    python3 report/figures/make_figures.py [--traces DIR]

Data sources (all in the repo): ball_dribble/results/{baseline_v2,r3_final,e46_lap_simmax,e46_lap_simhybrid3}/runs.csv,
the planner and the speed profile computed live from ball_dribble, the real-car hold-budget table of EXPERIMENT_LOG E44.
The trajectory figure needs traces from four short re-runs (see report/README.md); without --traces it is skipped.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                     # noqa: E402
import numpy as np                                  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Polygon, Circle, FancyArrowPatch, Rectangle  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PKG = os.path.join(ROOT, 'ball_dribble')
RES = os.path.join(PKG, 'results')
OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, PKG)

# reference palette (dataviz skill, validated light-mode categorical slots 1-3) and text inks
OURS, BASE, THIRD = '#257de0', '#f47230', '#00b894'
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
WALL, FREE = '#d9d9d9', '#ffffff'

plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['Nimbus Roman', 'Liberation Serif', 'DejaVu Serif'],
    'mathtext.fontset': 'dejavuserif', 'font.size': 8.5, 'axes.titlesize': 9, 'axes.labelsize': 8.5,
    'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5, 'legend.fontsize': 7.5, 'axes.edgecolor': INK2,
    'axes.labelcolor': INK, 'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK, 'axes.linewidth': 0.6,
    'xtick.major.width': 0.6, 'ytick.major.width': 0.6, 'axes.spines.top': False, 'axes.spines.right': False,
    'svg.fonttype': 'path', 'legend.frameon': False, 'figure.dpi': 150,
})


def save(fig, name):
    p = os.path.join(OUT, name)
    fig.savefig(p, bbox_inches='tight', pad_inches=0.02)
    if os.environ.get('PREVIEW_PNG'):  # optional raster copy for quick inspection
        fig.savefig(os.path.join(os.environ['PREVIEW_PNG'], name.replace('.svg', '.png')), dpi=170,
                    bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
    print('wrote', os.path.relpath(p, ROOT))


def rows(folder):
    return list(csv.DictReader(open(os.path.join(RES, folder, 'runs.csv'))))


def grid_y(ax):
    ax.yaxis.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def grid_x(ax):
    ax.xaxis.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


# ------------------------------------------------------------------------------------------------ architecture
def fig_architecture():
    fig, ax = plt.subplots(figsize=(7.0, 2.7))
    fig.subplots_adjust(0, 0, 1, 1)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 45)
    ax.axis('off')

    def box(x, y, w, h, title, body='', fc='#f4f8fd', ec=OURS, fs=7.4):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.2,rounding_size=0.8', fc=fc, ec=ec, lw=0.8))
        ax.text(x + w / 2, y + h - 1.3, title, ha='center', va='top', fontsize=fs, fontweight='bold')
        if body:
            ax.text(x + w / 2, y + h - 4.3, body, ha='center', va='top', fontsize=6.3, color=INK2, linespacing=1.2)

    def arrow(pts, label='', lx=None, ly=None, ha='center'):
        pts = np.asarray(pts, float)
        if len(pts) > 2:
            ax.plot(pts[:-1, 0], pts[:-1, 1], color=INK2, lw=0.7)
        ax.add_patch(FancyArrowPatch(tuple(pts[-2]), tuple(pts[-1]), arrowstyle='-|>', mutation_scale=7, lw=0.7,
                                     color=INK2, shrinkA=0, shrinkB=0))
        if label:
            ax.text(lx, ly, label, fontsize=5.8, color=INK2, ha=ha, va='bottom', style='italic')

    sens = dict(fc='#fafafa', ec='#9a9a9a')
    box(0.3, 33.0, 13.5, 8.6, 'RealSense', 'D435i RGB-D\n~30 Hz', **sens)
    box(0.3, 22.0, 13.5, 8.6, '2-D LiDAR', '/scan, 270°', **sens)
    box(0.3, 11.0, 13.5, 8.6, 'Particle filter', 'pose on the map', **sens)
    box(0.3, 0.5, 13.5, 8.6, 'VESC', 'wheel speed', **sens)
    box(16.8, 33.0, 15.4, 8.6, 'ball detector', 'Lab colour, circle\nfit, 3-D check')
    box(16.8, 22.0, 15.4, 8.6, 'LiDAR obstacles', 'scan − map →\ntracked circles')
    arrow([(13.8, 37.3), (16.8, 37.3)])
    arrow([(13.8, 26.3), (16.8, 26.3)])
    arrow([(13.8, 15.3), (15.3, 15.3), (15.3, 24.0), (16.8, 24.0)])
    # controller frame, its title above it
    ax.add_patch(FancyBboxPatch((35.0, 0.3), 53.6, 41.6, boxstyle='round,pad=0.3,rounding_size=1.2', fc='#ffffff', ec=INK2,
                                lw=0.8, ls=(0, (3, 2))))
    ax.text(35.0, 44.8, 'controller node: BallPusher.update(), every 50 ms (ROS-free Python core)', fontsize=6.9,
            fontweight='bold', va='top')
    W, X = 16.2, (36.5, 54.2, 71.9)
    box(X[0], 26.5, W, 13.5, 'Estimation', 'ball Kalman filter\n(contact model,\nlatency rewind),\nactuator model')
    box(X[1], 26.5, W, 13.5, 'Mode logic', 'PUSH, APPROACH,\nCHASE, SEARCH,\nREVERSE, BLOCKED,\nKICK (sim)')
    box(X[2], 26.5, W, 13.5, 'Ball-path planner', 'Frenet DP + QP\naround obstacles,\nevery 0.25 s\n(own thread)')
    box(X[0], 12.5, W, 10.5, 'Speed profile', 'held-ball limit,\nfwd/back pass')
    box(X[1], 12.5, W, 10.5, 'PUSH: MPC', '2 s LTV-QP, hold +\nclearance limits')
    box(X[2], 12.5, W, 10.5, 'Other modes', 'Stanley, staging\ncurve, reverse')
    box(48.0, 1.2, 28.0, 8.6, 'Safety filter', 'predicted footprint vs. obstacles\nand walls: brake or stop')
    arrow([(X[0] + W, 33.0), (X[1], 33.0)])
    arrow([(X[2], 33.0), (X[1] + W, 33.0)])
    for x_ in X:
        arrow([(x_ + W / 2, 26.5), (x_ + W / 2, 23.0)])
    arrow([(X[0] + W, 17.75), (X[1], 17.75)])
    arrow([(X[1] + W / 2, 12.5), (X[1] + W / 2, 9.8)])
    arrow([(X[2] + W / 2, 12.5), (X[2] + W / 2, 5.5), (76.0, 5.5)])
    # topics into the controller node (labels in the caption)
    arrow([(32.2, 37.3), (36.5, 37.3)])
    arrow([(32.2, 28.5), (36.5, 28.5)])
    arrow([(13.8, 4.8), (33.0, 4.8), (33.0, 17.75), (36.5, 17.75)], 'pose, speed', lx=22.0, ly=5.0)
    ax.plot([13.8, 15.3], [15.3, 15.3], color=INK2, lw=0.7)
    ax.add_patch(FancyBboxPatch((91.0, 13.0), 8.6, 9.0, boxstyle='round,pad=0.2,rounding_size=0.8', fc='#fafafa',
                                ec='#9a9a9a', lw=0.8))
    ax.text(95.3, 20.7, 'VESC +\nservo', ha='center', va='top', fontsize=7.4, fontweight='bold', linespacing=1.1)
    arrow([(76.0, 3.0), (89.6, 3.0), (89.6, 17.5), (91.0, 17.5)], '/drive, 20 Hz', lx=82.8, ly=3.2)
    save(fig, 'fig_architecture.svg')


def fig_geometry():
    from ball_dribble.physics import make_scoop, BODY_FRONT, BODY_REAR, HALF_WIDTH
    scoop = make_scoop('notch', apex_x=0.50)
    fig, ax = plt.subplots(figsize=(3.35, 2.1))
    ax.set_aspect('equal')
    ax.axis('off')
    body = np.array([[BODY_REAR, -HALF_WIDTH], [BODY_FRONT, -HALF_WIDTH], [BODY_FRONT, HALF_WIDTH], [BODY_REAR, HALF_WIDTH]])
    ax.add_patch(Polygon(body, closed=True, fc='#f2f2f2', ec=INK2, lw=0.7))
    # wheels
    for x0 in (0.0, 0.33):
        for sy in (-1, 1):
            ax.add_patch(Rectangle((x0 - 0.05, sy * 0.13 - 0.02), 0.10, 0.04, fc='#9a9a9a', ec='none'))
    # notch: two solid wedges whose inner faces form the V (apex 0.50 m, tips at 0.603 m / +-6.6 cm)
    back = BODY_FRONT
    for sgn in (1, -1):
        wedge = np.array([[back, 0.0], [0.50, 0.0], [0.603, sgn * 0.066], [back, sgn * 0.08]])
        ax.add_patch(Polygon(wedge, closed=True, fc='#e8eef8', ec=OURS, lw=0.9))
    xb = 0.562
    ax.add_patch(Circle((xb, 0.0), 0.0335, fc='#d7e86a', ec='#7a8a1a', lw=0.8))
    ax.plot([0, 0], [-0.2, 0.2], color=INK2, lw=0.5, ls=(0, (2, 2)))
    ax.plot(0, 0, 'o', ms=3, color=INK)
    ax.text(0.012, 0.205, 'rear axle', fontsize=6.3, ha='left', va='top', color=INK2)
    # x_b dimension
    ax.annotate('', xy=(xb, -0.245), xytext=(0, -0.245), arrowprops=dict(arrowstyle='<->', lw=0.6, color=INK))
    ax.text(xb / 2 + 0.05, -0.26, r'$x_b \approx 0.56$ m', fontsize=7, ha='center', va='top')
    # heading, yaw rate
    ax.annotate('', xy=(0.86, 0.0), xytext=(0.64, 0.0), arrowprops=dict(arrowstyle='-|>', lw=0.8, color=INK))
    ax.text(0.865, 0.012, r'$v,\ a$', fontsize=7.5, va='bottom')
    ax.annotate('', xy=(-0.11, 0.09), xytext=(-0.11, -0.09),
                arrowprops=dict(arrowstyle='-|>', lw=0.8, color=INK, connectionstyle='arc3,rad=0.55'))
    ax.text(-0.205, 0.0, r'$\omega$', fontsize=8, va='center')
    # wall angle
    ax.text(0.62, 0.07, r'$\alpha = 33^\circ$', fontsize=6.6, ha='left', va='bottom', color=OURS)
    ax.text(0.64, -0.075, 'V notch (tips ±6.6 cm)', fontsize=6.0, ha='left', va='top', color=INK2)
    ax.set_xlim(-0.24, 0.98)
    ax.set_ylim(-0.31, 0.2)
    save(fig, 'fig_geometry.svg')


# ------------------------------------------------------------------------------------------------ speed profile
def fig_profile():
    from ball_dribble.ball_control import Config, PathRef
    from ball_dribble.scenarios import MAPS
    pf = MAPS['levineclosed']['path']
    common = dict(path_file=pf, max_speed=5.0, ball_roll_decel=0.187, hold_margin=0.95, profile_brake_scale=0.6,
                  profile_turn_scale=0.6, v_min=0.3, lat_accel_limit=3.0, chase_speed=5.0, chase_lat_accel=3.0,
                  chase_brake=2.0, speed_up=1.0)
    ch = PathRef(Config(scoop_kind='channel', **common))
    no = PathRef(Config(scoop_kind='notch', scoop_apex_x=0.50, profile_lat_tan=0.64, **common))
    t = lambda p, v: float(np.sum(p.seg / np.maximum(v, 1e-3)))   # noqa: E731
    fig, (ax0, ax) = plt.subplots(2, 1, figsize=(6.9, 1.85), sharex=True, gridspec_kw=dict(height_ratios=[1, 2.4]))
    ax0.fill_between(ch.s, np.abs(ch.kappa), color='#c9c9c9', lw=0)
    ax0.set_ylabel(r'$|\kappa|$ [1/m]')
    ax0.set_yticks([0, 0.5])
    grid_y(ax0)
    ax.plot(ch.s, ch.v_free, color=INK2, lw=1.2, label='car alone: lap %.1f s' % t(ch, ch.v_free))
    ax.plot(ch.s, ch.v_ref, color=OURS, lw=1.6, label='ball held, channel pusher: %.1f s' % t(ch, ch.v_ref))
    ax.plot(no.s, no.v_ref, color=BASE, lw=1.6, label='ball held, V notch (real car): %.1f s' % t(no, no.v_ref))
    ax.set_ylabel('speed [m/s]')
    ax.set_xlabel('distance along the 63 m Levine loop [m]')
    ax.set_xlim(0, ch.length)
    ax.set_ylim(0, 5.2)
    grid_y(ax)
    ax0.legend(*ax.get_legend_handles_labels(), loc='lower center', ncol=3, bbox_to_anchor=(0.5, 1.0), handlelength=1.6,
               borderaxespad=0.1, columnspacing=1.2)
    fig.align_ylabels([ax0, ax])
    save(fig, 'fig_profile.svg')


# ------------------------------------------------------------------------------------------------ planner illustration
def fig_planner():
    from ball_dribble import benchmark
    from ball_dribble.ball_control import BallPusher
    from ball_dribble.obstacles import ObstacleSet
    from ball_dribble.scenarios import load_walls
    scn = benchmark.scenario_from_name('levine2nd_level4_s0')
    cfg = benchmark.controller_config('improved', scn)
    walls = load_walls(scn.map)
    bp = BallPusher(cfg, walls=walls)
    obs = list(ObstacleSet(scn.obstacles))
    pl = bp._ensure_planner()
    s_a, e_a = pl.base.to_frenet(np.array(scn.ball_xy, float) if hasattr(scn, 'ball_xy') else pl.base.xy[0])
    s_a, e_a = float(s_a[0]), float(e_a[0])
    # anchor a little before the first obstacle so that two of them fall in the 7 m window
    s_obs = sorted(float(pl.base.to_frenet(np.asarray(o.center(0.0), float))[0][0]) for o in obs)
    s_a = (s_obs[0] - 2.0) % pl.L
    plan = pl.plan(s_a, 0.0, 0.0, obs, 0.0, v=0.5)
    s_st = plan['s']
    n = len(s_st)
    E = pl.e_grid
    wall_bad = pl._wall_clearance(s_st) < 0.0
    blocked = pl._blocked_intervals(s_st, obs, 0.0, s_a, 0.5)
    obs_bad = np.zeros((n, len(E)), bool)
    for i, iv in enumerate(blocked):
        for a, b in iv:
            obs_bad[i] |= (E >= a) & (E <= b)
    x = s_st - s_a
    fig, ax = plt.subplots(figsize=(6.9, 1.7))
    img = np.zeros((len(E), n, 3)) + 1.0
    img[wall_bad.T] = [0.82, 0.82, 0.82]
    img[obs_bad.T] = [0.99, 0.80, 0.70]
    ax.imshow(img, origin='lower', aspect='auto', extent=[x[0] - 0.05, x[-1] + 0.05, E[0] - 0.02, E[-1] + 0.02],
              interpolation='nearest')
    # obstacle outlines in Frenet coordinates
    for o in obs:
        pts = pl._outline(o, 0.0)
        so, eo = pl.base.to_frenet(pts)
        so = (so - s_a + pl.L / 2) % pl.L - pl.L / 2
        if so.min() > x[0] - 0.5 and so.max() < x[-1] + 0.5:
            ax.add_patch(Polygon(np.column_stack([so, eo]), closed=True, fc=BASE, ec='#a8481a', lw=0.6, alpha=0.9))
    ax.plot(x, plan['e_dp'], color=INK2, lw=1.0, ls=(0, (3, 2)), drawstyle='steps-mid', label='stage 1: DP path (4 cm grid)')
    ax.fill_between(x, plan['lo'], plan['hi'], color=OURS, alpha=0.10, lw=0, label='corridor handed to the QP')
    ax.plot(x, plan['e'], color=OURS, lw=1.8, label='stage 2: QP-smoothed ball path')
    ax.axhline(0, color=INK, lw=0.5)
    ax.plot([0], [0], 'o', color=INK, ms=3.5)
    ax.text(0.08, 0.06, 'ball', fontsize=6.5, va='bottom')
    ax.set_xlim(-0.65, x[-1])
    ax.set_ylim(-0.95, 0.95)
    ax.set_xlabel('distance ahead of the ball along the base path, $s - s_{\\rm ball}$ [m]')
    ax.set_ylabel('lateral offset $e$ [m]')
    h = [Rectangle((0, 0), 1, 1, fc=[0.82] * 3), Rectangle((0, 0), 1, 1, fc=[0.99, 0.80, 0.70]),
         Rectangle((0, 0), 1, 1, fc=BASE, ec='#a8481a')]
    l1 = ax.legend(h, ['car footprint hits a wall', 'car footprint sweeps an obstacle', 'obstacle'],
                   loc='lower left', fontsize=6.6, ncol=3, bbox_to_anchor=(0.0, -0.02))
    ax.add_artist(l1)
    ax.legend(loc='upper left', fontsize=6.6, ncol=3, bbox_to_anchor=(0.0, 1.03))
    save(fig, 'fig_planner.svg')
    return plan


# ------------------------------------------------------------------------------------------------ suite per group
GROUP_ORDER = ['level0', 'level1', 'level2', 'level3', 'level4', 'direct', 'narrow', 'near_ball', 'near_vehicle',
               'between', 'approach_angle', 'sudden', 'separation', 'near_target', 'dynamic', 'level5']
GROUP_LABEL = dict(level0='L0 no obstacles', level1='L1 beside path', level2='L2 on the path', level3='L3 gates',
                   level4='L4 slalom', direct='direct hit', narrow='narrow gate', near_ball='near ball',
                   near_vehicle='near car', between='ball behind obst.', approach_angle='ball off path',
                   sudden='pop-up obstacles', separation='ball knocked away', near_target='near target',
                   dynamic='crossing movers*', level5='L5 + patrol movers*')


def group_of(r):
    return r['family'] if r['family'] not in ('', 'None', 'level') else 'level' + r['level']


def fig_suite():
    base, ours = rows('baseline_v2'), rows('r3_final')
    def tally(rs):
        g = {}
        for r in rs:
            k = group_of(r)
            n, s, c = g.get(k, (0, 0, 0))
            g[k] = (n + 1, s + (r['success'] == 'True'), c + (float(r['veh_obs_collisions'] or 0) > 0))
        return g
    gb, go = tally(base), tally(ours)
    groups = [k for k in GROUP_ORDER if k in go]
    y = np.arange(len(groups))[::-1]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(3.6, 2.85), sharey=True, gridspec_kw=dict(wspace=0.1))
    h = 0.4
    for ax, idx, title in ((a1, 1, 'success'), (a2, 2, 'collision runs')):
        vb = [gb[k][idx] / gb[k][0] for k in groups]
        vo = [go[k][idx] / go[k][0] for k in groups]
        ax.barh(y + h / 2 + 0.01, vb, h - 0.02, color=BASE, label='stage-1 (baseline)')
        ax.barh(y - h / 2 - 0.01, vo, h - 0.02, color=OURS, label='final')
        ax.set_xlim(0, 1.0)
        ax.set_xticks([0, 0.5, 1.0])
        ax.set_xticklabels(['0', '50', '100 %'], fontsize=6.8)
        ax.set_title(title, loc='left', fontsize=7.6)
        grid_x(ax)
        ax.tick_params(axis='y', length=0)
    a1.set_yticks(y)
    a1.set_yticklabels(['%s (%d)' % (GROUP_LABEL[k], go[k][0]) for k in groups], fontsize=6.8)
    a1.legend(loc='lower center', bbox_to_anchor=(0.55, -0.2), ncol=2, fontsize=6.8, handlelength=1.2, columnspacing=1.0)
    save(fig, 'fig_suite.svg')


# ------------------------------------------------------------------------------------------------ real-car hold model
def fig_holdcheck():
    # EXPERIMENT_LOG E44 §1: 5085 PUSH ticks of the final car runs with the camera seeing the ball seated
    bins = ['< 0.5', '0.5–1.0', '1.0–1.3', '1.3–1.7', '> 1.7']
    share = [72, 14, 7, 3, 4]
    left = [0.4, 0.7, 4.4, 7.9, 24.0]
    fig, ax = plt.subplots(figsize=(3.3, 2.0))
    xs = np.arange(len(bins))
    cols = [OURS if i < 2 else BASE for i in range(len(bins))]
    ax.bar(xs, left, 0.62, color=cols)
    for x_, l_, s_ in zip(xs, left, share):
        ax.text(x_, l_ + 0.6, '%.1f %%' % l_, ha='center', va='bottom', fontsize=6.8)
        ax.text(x_, -3.6, '%d %% of ticks' % s_, ha='center', va='top', fontsize=6.0, color=INK2)
    ax.set_xticks(xs)
    ax.set_xticklabels(bins)
    ax.set_xlabel('commanded hold-budget use  $(x_b\\omega^2 + \\tan\\alpha\\,|v\\omega| + a_{\\rm brake})/\\mu$',
                  labelpad=12)
    ax.set_ylabel('ball left the notch\nwithin 1 s [%]')
    ax.set_ylim(0, 28)
    ax.axvline(1.5, color=INK2, lw=0.6, ls=(0, (2, 2)))
    ax.text(1.55, 25, 'budget\nexceeded →', fontsize=6.3, color=INK2, va='top')
    grid_y(ax)
    save(fig, 'fig_holdcheck.svg')


# ------------------------------------------------------------------------------------------------ kicking savings
def fig_kick():
    a = {r['scenario']: r for r in rows('e46_lap_simmax')}
    b = {r['scenario']: r for r in rows('e46_lap_simhybrid3')}
    names, saved, kicks, lap = [], [], [], []
    for k in a:
        ta, tb = float(a[k]['time_to_target']), float(b[k]['time_to_target'])
        names.append(k.split('_')[0][2:])
        saved.append(ta - tb)
        lap.append(ta)
        kicks.append(int(float(b[k].get('kicks') or 0)))
    o = np.argsort(saved)[::-1]
    pretty = dict(austin='Austin', brandshatch='Brands Hatch', budapest='Budapest', catalunya='Catalunya',
                  hockenheim='Hockenheim', ims='IMS', melbourne='Melbourne', mexicocity='Mexico City', montreal='Montreal',
                  monza='Monza', moscowraceway='Moscow', nuerburgring='Nürburgring', oschersleben='Oschersleben',
                  sakhir='Sakhir', saopaulo='São Paulo', sepang='Sepang', shanghai='Shanghai', silverstone='Silverstone',
                  sochi='Sochi', spa='Spa', spielberg='Spielberg', yasmarina='Yas Marina', zandvoort='Zandvoort')
    fig, ax = plt.subplots(figsize=(6.9, 1.6))
    xs = np.arange(len(o))
    ax.bar(xs, [saved[i] for i in o], 0.66, color=OURS)
    for j, i in enumerate(o):
        ax.text(j, saved[i] + 0.12, '%d' % kicks[i], ha='center', va='bottom', fontsize=6.3, color=INK2)
    ax.set_xticks(xs)
    ax.set_xticklabels([pretty[names[i]] for i in o], rotation=40, ha='right', rotation_mode='anchor')
    ax.set_ylabel('lap time saved [s]')
    ax.set_ylim(0, 7.0)
    ax.set_xlim(-0.6, len(o) - 0.4)
    grid_y(ax)
    ax.text(len(o) - 0.5, 6.7, 'number above a bar = kicks in the lap', ha='right', va='top', fontsize=6.6, color=INK2)
    save(fig, 'fig_kick.svg')
    print('kick: total saved %.1f s, faster %d/23, max %.1f s, pct range %.2f-%.2f %%' % (
        sum(saved), sum(s > 0.05 for s in saved), max(saved),
        min(100 * s / l for s, l in zip(saved, lap) if s > 0.05), max(100 * s / l for s, l in zip(saved, lap))))


# ------------------------------------------------------------------------------------------------ trajectories
def _load_trace(folder, name):
    p = os.path.join(folder, 'traces', name + '.npz')
    return dict(np.load(p, allow_pickle=True)) if os.path.exists(p) else None


def _map_image(ax, map_name, xlim=None, ylim=None):
    from ball_dribble.scenarios import MAPS
    import yaml
    from PIL import Image
    y = yaml.safe_load(open(MAPS[map_name]['yaml']))
    img = np.asarray(Image.open(os.path.join(os.path.dirname(MAPS[map_name]['yaml']), y['image'])).convert('L'), float) / 255
    res, ox, oy = y['resolution'], y['origin'][0], y['origin'][1]
    h, w = img.shape
    free = img > 0.6
    rgb = np.where(free[..., None], np.array([1.0, 1.0, 1.0]), np.array([0.80, 0.80, 0.80]))
    ax.imshow(rgb, origin='upper', extent=[ox, ox + w * res, oy, oy + h * res], interpolation='nearest')


def fig_traj(tdir):
    from ball_dribble import benchmark
    from ball_dribble.obstacles import ObstacleSet
    fig = plt.figure(figsize=(6.9, 2.3))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.25], wspace=0.05)
    # (a) Levine suite scenario, baseline vs ours
    ax = fig.add_subplot(gs[0])
    name = 'levine2nd_level4_s0'
    scn = benchmark.scenario_from_name(name)
    _map_image(ax, scn.map)
    tb = _load_trace(os.path.join(tdir, 'suite_base'), name)
    to = _load_trace(os.path.join(tdir, 'suite_imp'), name)
    for o in ObstacleSet(scn.obstacles):
        _draw_obstacle(ax, o)
    ax.plot(to['ball_x'], to['ball_y'], color=OURS, lw=1.5, label='ours: ball')
    ax.plot(tb['ball_x'], tb['ball_y'], color=BASE, lw=1.2, ls=(0, (3, 1.5)), label='baseline: ball')
    ev = json.loads(str(tb['events']))
    _collision_marks(ax, tb, ev)
    ax.add_patch(Circle(scn.target_xy, scn.target_radius, fc='none', ec='#2d8a3a', lw=1.0))
    ax.text(scn.target_xy[0] + 0.4, scn.target_xy[1] + 0.15, 'target', fontsize=6.5, color='#2d8a3a')
    bx, by = to['ball_x'][0], to['ball_y'][0]
    ax.plot(bx, by, 'o', color=INK, ms=3)
    ax.text(bx + 0.25, by - 0.2, 'start', fontsize=6.5, va='top')
    xs = np.r_[to['ball_x'], tb['ball_x']]
    ys = np.r_[to['ball_y'], tb['ball_y']]
    ax.set_xlim(xs.min() - 0.9, xs.max() + 0.9)
    ax.set_ylim(ys.min() - 0.9, ys.max() + 0.9)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(True)
        s.set_color('#bdbdbd')
    ax.set_title('(a) slalom, level 4 (5 obstacles), 0.5 m/s', loc='left', fontsize=8)
    ax.plot([], [], 'x', color='#c62828', ms=5, mew=1.4, label='car hits obstacle')
    ax.legend(loc='upper right', fontsize=6.5, handlelength=1.4)
    # (b) closed loop lap with LiDAR detection
    ax = fig.add_subplot(gs[1])
    name = 'levineclosed_lap5x2_s7'
    scn = benchmark.scenario_from_name(name)
    _map_image(ax, scn.map)
    to = _load_trace(os.path.join(tdir, 'lap_full'), name)
    tb = _load_trace(os.path.join(tdir, 'lap_base'), name)
    for o in ObstacleSet(scn.obstacles):
        _draw_obstacle(ax, o)
    if tb is not None:
        k = int(np.searchsorted(tb['t'], 12.0))
        ax.plot(tb['ball_x'][:k], tb['ball_y'][:k], color=BASE, lw=1.1, zorder=4)
        evb = [e for e in json.loads(str(tb['events'])) if e.get('kind') == 'car_obstacle' and e['t'] < 12.0]
        if evb:
            ax.plot(evb[0]['x'], evb[0]['y'], 'x', color='#c62828', ms=6, mew=1.6, zorder=5)
            ax.annotate('baseline hits the first\nobstacle at %.1f s' % evb[0]['t'], xy=(evb[0]['x'], evb[0]['y']),
                        xytext=(0.03, 0.10), textcoords='axes fraction', fontsize=6.3, color=INK2,
                        arrowprops=dict(arrowstyle='-', lw=0.5, color=INK2))
    ax.plot(to['ball_x'], to['ball_y'], color=OURS, lw=1.5, zorder=3)
    ax.text(0.53, 0.45, 'ours: 80.2 s,\n0 collisions,\n0 ball losses', transform=ax.transAxes, ha='center', va='center',
            fontsize=7.2, color=OURS)
    ax.add_patch(Circle(scn.target_xy, scn.target_radius, fc='none', ec='#2d8a3a', lw=1.0))
    xs, ys = to['car_x'], to['car_y']
    ax.set_xlim(xs.min() - 1.2, xs.max() + 1.2)
    ax.set_ylim(ys.min() - 1.2, ys.max() + 1.2)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(True)
        s.set_color('#bdbdbd')
    ax.plot(to['ball_x'][0], to['ball_y'][0], 'o', color=INK, ms=3, zorder=5)
    ax.text(to['ball_x'][0] + 0.5, to['ball_y'][0] + 0.3, 'start / finish', fontsize=6.3)
    ax.set_title('(b) closed Levine lap, 14 obstacles found by the LiDAR, 0.8 m/s', loc='left', fontsize=8)
    save(fig, 'fig_traj.svg')


def _draw_obstacle(ax, o):
    if o.kind == 'circle':
        ax.add_patch(Circle(o.center(0.0), o.radius, fc=BASE, ec='#a8481a', lw=0.5))
    else:
        ax.add_patch(Polygon(o.corners(0.0)[:-1], closed=True, fc=BASE, ec='#a8481a', lw=0.5))


def _collision_marks(ax, tr, ev):
    for e in ev:
        if e.get('kind') == 'car_obstacle':
            ax.plot(e['x'], e['y'], 'x', color='#c62828', ms=5, mew=1.4)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--traces', default=None)
    ap.add_argument('--only', nargs='*')
    a = ap.parse_args()
    figs = dict(architecture=fig_architecture, geometry=fig_geometry, profile=fig_profile, planner=fig_planner,
                suite=fig_suite, holdcheck=fig_holdcheck, kick=fig_kick)
    for k, f in figs.items():
        if not a.only or k in a.only:
            f()
    if a.traces and (not a.only or 'traj' in a.only):
        fig_traj(a.traces)
