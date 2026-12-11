#!/usr/bin/env python3
"""Corner test bench for the hybrid dribble / kick controller (SIMULATION ONLY; EXPERIMENT_LOG E46).

A segment scenario: the car starts at rest with the ball in the scoop `--before` metres before a corner of a track, the
target is `--after` metres past the corner's end.  The same segment is run with a dribble-only and one or more kick
configurations; for every kick plan the planner's predicted saving is compared with the actual one (the time the ball
needs from the decision point to the plan's comparison point s_cmp, in the kick run and in the dribble run).

    python3 scripts/kick_bench.py --map rtbudapest --corners 0 1 2 --kick simmaxkick --set kick_follow=true
    python3 scripts/kick_bench.py --map rtbudapest --list            # corners with the longest straights before them
"""
import argparse
import json
import math
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ball_dribble import episode, kick  # noqa: E402
from ball_dribble.benchmark import controller_config, parse_overrides  # noqa: E402
from ball_dribble.laps import generate_lap  # noqa: E402
from ball_dribble.physics import BallParams, CarParams, make_scoop, rider_x  # noqa: E402
from ball_dribble.scenarios import base_path  # noqa: E402


def corners(map_name, kmin=0.25, min_len=0.5):
    """(s_start, s_end, straight_before) of the base path's corners, longest straight before first."""
    bp = base_path(map_name)
    k = np.abs(np.convolve(np.r_[bp.kappa[-4:], bp.kappa, bp.kappa[:4]], np.ones(9) / 9, mode='valid')) > kmin
    n, L = len(k), bp.length
    out = []
    i0 = int(np.flatnonzero(~k)[0])
    idx = list(np.roll(np.arange(n), -i0))
    i = 0
    while i < n:
        j = idx[i]
        if k[j]:
            a = i
            while i < n and k[idx[i]]:
                i += 1
            s_a, s_b = bp.s[idx[a]], bp.s[idx[min(i, n - 1)]]
            if (s_b - s_a) % L >= min_len:
                out.append([float(s_a), float(s_b)])
        else:
            i += 1
    for m, c in enumerate(out):
        prev_end = out[m - 1][1]
        c.append(float((c[0] - prev_end) % L))
    return sorted(out, key=lambda c: -c[2])


def seg_scenario(map_name, s0, D, seed=0, t_max=None):
    scn = generate_lap(0, 0, seed, map_name)
    bp = base_path(map_name)
    L = bp.length
    x_b = rider_x(make_scoop('channel'), BallParams().radius)
    ball = bp.to_world(s0 % L, 0.0)
    yaw = float(bp.at(s0 % L)[1])
    rear = ball - x_b * np.array([math.cos(yaw), math.sin(yaw)])
    scn.name = '%s_seg%d+%d' % (map_name, int(s0), int(D))
    scn.start_s, scn.target_s = float(s0 % L), float((s0 + D) % L)
    scn.target_xy = [float(v) for v in bp.to_world(scn.target_s, 0.0)]
    scn.car_pose = [float(rear[0]), float(rear[1]), yaw]
    scn.ball_xy = [float(ball[0]), float(ball[1])]
    scn.obstacles = []
    scn.t_max = t_max or (D / 0.6 + 60.0)
    scn.obstacle_sensing = dict(range=8.0, noise=0.0, reveal_range=0.0)
    return scn


def progress(map_name, s0, xy):
    """Unwrapped ball progress along the base path from s0 for a time series of points."""
    bp = base_path(map_name)
    s = bp.to_frenet(xy)[0]
    d = (s - s0) % bp.length
    d = np.where(d > bp.length - 5.0, d - bp.length, d)          # just behind the start
    return np.maximum.accumulate(d)                              # progress only counts forward (first passage)


def run_one(args):
    map_name, s0, D, controller, over, car_kw, tag = args
    scn = seg_scenario(map_name, s0, D)
    cfg = controller_config(controller, scn, over)
    plans = []
    orig = kick.plan_release

    def rec_plan(*a, **k):                                       # remember every evaluated release
        d = orig(*a, **k)
        plans.append(dict(s_from=a[0 + 1], v_from=a[2], s_release=a[3], **{q: d.get(q) for q in (
            'J_kick_total', 'J_dribble_total', 's_cmp', 'v_release', 'reason', 'gain', 't_to_release', 'J_kick')}))
        return d
    kick.plan_release = rec_plan
    box = {}

    def hook(t, pusher, car, ball_xy):
        box['p'] = pusher
    t0 = time.perf_counter()
    m, tr = episode.run(scn, cfg, car_prm=CarParams(**car_kw), hook=hook)
    kick.plan_release = orig
    p = box.get('p')
    log = [dict(r) for r in (getattr(p, 'kick_log', []) or [])]
    for r in log:
        for k_, v in list(r.items()):
            if isinstance(v, np.ndarray):
                r[k_] = v.tolist()
    ev = tr.pop('events')
    xy = np.column_stack([tr['ball_x'], tr['ball_y']])
    prog = progress(map_name, scn.start_s, xy)
    return dict(tag=tag, scenario=scn.name, success=bool(m.get('success')), t=m.get('time_to_target'), failure=m.get('failure'),
                kicks=m.get('kicks'), losses=m.get('lost_contact_events'), wall=time.perf_counter() - t0,
                kick_log=log, plans=plans, t_trace=tr['t'].tolist(), prog=prog.tolist(), mode=[str(x) for x in tr['mode']],
                car_v=tr['car_v'].tolist(), events=ev)


def time_at(res, d):
    """First time the ball's progress reaches d [m] (nan if never)."""
    prog = np.asarray(res['prog'])
    i = np.flatnonzero(prog >= d)
    return float(res['t_trace'][i[0]]) if len(i) else math.nan


def compare(drib, kickr, map_name, s0):
    """Per committed kick plan: predicted vs actual saving."""
    bp = base_path(map_name)
    rows = []
    for r in kickr['kick_log']:
        if 's_release' not in r or r.get('corner') == 'target':
            continue
        d_from = (r['s_from'] - s0) % bp.length
        match = [q for q in kickr['plans'] if abs(q['s_release'] - r['s_release']) < 1e-6 and abs(q['s_from'] - r['s_from']) < 1e-6]
        q = match[-1] if match else {}
        if not q.get('s_cmp'):
            continue
        d_cmp = (q['s_cmp'] - s0) % bp.length
        pred = (q['J_dribble_total'] or math.nan) - (q['J_kick_total'] or math.nan)
        t_k = time_at(kickr, d_cmp) - time_at(kickr, d_from)
        t_d = time_at(drib, d_cmp) - time_at(drib, d_from)
        rows.append(dict(t=r['t'], d_from=d_from, d_cmp=d_cmp, pred_saving=pred, pred_kick=q['J_kick_total'],
                         pred_drib=q['J_dribble_total'], act_kick=t_k, act_drib=t_d, act_saving=t_d - t_k))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='rtbudapest')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--corners', type=int, nargs='*', default=[0])
    ap.add_argument('--before', type=float, default=60.0)
    ap.add_argument('--after', type=float, default=40.0)
    ap.add_argument('--drib', default='simmax')
    ap.add_argument('--kick', default='simmaxkick')
    ap.add_argument('--set', action='append', default=[], help='kick-run Config override')
    ap.add_argument('--set-drib', action='append', default=[], help='dribble-run Config override')
    ap.add_argument('--no-drib', action='store_true')
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--out', default=None, help='JSON file for the raw results')
    a = ap.parse_args()
    cs = corners(a.map)
    if a.list:
        for i, c in enumerate(cs):
            print('%2d corner %.1f-%.1f (%.1f m), straight before %.1f m' % (i, c[0], c[1], c[1] - c[0], c[2]))
        return
    car = dict(max_accel=5.0, max_brake=5.0)
    jobs = []
    L = base_path(a.map).length
    for ci in a.corners:
        c = cs[ci]
        s0 = (c[0] - min(a.before, c[2] - 1.0)) % L
        D = min(a.before, c[2] - 1.0) + (c[1] - c[0]) % L + a.after
        if not a.no_drib:
            jobs.append((a.map, s0, D, a.drib, parse_overrides(a.set_drib), car, 'drib%d' % ci))
        jobs.append((a.map, s0, D, a.kick, parse_overrides(a.set), car, 'kick%d' % ci))
    with Pool(min(a.jobs, len(jobs))) as pool:
        res = pool.map(run_one, jobs)
    by = {r['tag']: r for r in res}
    for ci in a.corners:
        c = cs[ci]
        s0 = (c[0] - min(a.before, c[2] - 1.0)) % L
        k = by['kick%d' % ci]
        d = by.get('drib%d' % ci)
        print('corner %d (%.1f-%.1f, straight %.0f m) %s' % (ci, c[0], c[1], c[2], k['scenario']))
        if d:
            print('  dribble: %s t=%s losses=%s' % (d['failure'], d['t'] and round(d['t'], 2), d['losses']))
        print('  kick   : %s t=%s losses=%s kicks=%s' % (k['failure'], k['t'] and round(k['t'], 2), k['losses'], k['kicks']))
        bp = base_path(a.map)
        s_rel = None
        for r in k['kick_log']:
            if r.get('s_release') is not None:
                s_rel = r['s_release']
            if 'release_check' in r and s_rel is not None and r.get('hd') is not None:
                yaw = float(bp.at(s_rel)[1])
                e_b = float(bp.to_frenet(np.array(r['p']))[1][0]) if r.get('p') is not None else float('nan')
                print('    release: heading error %+.3f rad, ball %+.3f m off the path, v %.2f' % (
                    math.remainder(r['hd'] - yaw, math.tau), e_b, r.get('v') or float('nan')))
            if ('saving' in r and r.get('corner') != 'target') or 'commit_check' in r or 'release_check' in r:
                print('    log', {q: (round(v, 2) if isinstance(v, float) else v) for q, v in r.items() if q not in ('rest', 'p')})
        if d:
            for row in compare(d, k, a.map, s0):
                print('    plan t=%.1f from %.1f m to %.1f m: predicted saving %.2f s (kick %.2f / drib %.2f), actual %.2f s '
                      '(kick %.2f / drib %.2f)' % (row['t'], row['d_from'], row['d_cmp'], row['pred_saving'], row['pred_kick'],
                                                   row['pred_drib'], row['act_saving'], row['act_kick'], row['act_drib']))
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(res, f, default=float)


if __name__ == '__main__':
    main()
