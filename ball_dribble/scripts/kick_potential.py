#!/usr/bin/env python3
"""Planning-model kick potential per corner of a loop (EXPERIMENT_LOG E19 / E25).

For every corner start on the base path and every release offset (m relative to the corner start), runs kick.plan_release
from a decision point `--ahead` metres before the corner, at the held-ball profile speed there, and prints the planned
saving J_dribble - J_kick [s] for the exact release heading and the worst case over release-heading errors
(+-`--htol` rad) and the wall restitution range.  "x" = no safe release (rolls back / hits / stops at a wall).

    python3 scripts/kick_potential.py --vmax 5 --set profile_brake_scale=0.7
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ball_dribble.ball_control import BallPusher  # noqa: E402
from ball_dribble.benchmark import controller_config, scenario_from_name  # noqa: E402
from ball_dribble.kick import plan_release  # noqa: E402
from ball_dribble.physics import BallParams  # noqa: E402
from ball_dribble.scenarios import load_walls  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--scenario', default='levineclosed_lap0x0_s0')
ap.add_argument('--vmax', type=float, default=5.0)
ap.add_argument('--ahead', type=float, default=14.0)
ap.add_argument('--htol', type=float, default=0.1)
ap.add_argument('--ptol', type=float, default=0.0, help='release position tolerance [m]')
ap.add_argument('--offsets', type=float, nargs='*', default=[-5, -4, -3, -2, -1, 0, 1, 2, 3])
ap.add_argument('--set', action='append', default=[])
a = ap.parse_args()
over = dict(max_speed=a.vmax, mpc_max_speed=a.vmax, chase_speed=a.vmax, mpc_max_accel=3.0, mpc_max_brake=3.0, speed_up=2.0,
            chase_brake=2.0)
for it in a.set:
    k, v = it.split('=', 1)
    over[k] = json.loads(v)
scn = scenario_from_name(a.scenario)
cfg = controller_config('fast', scn, over)
walls = load_walls(scn.map)
p = BallPusher(cfg, walls=walls)
bp = p.base_path
prm = BallParams(radius=cfg.ball_radius, e_wall=cfg.ball_e_wall, wall_tangential=cfg.ball_wall_tangential,
                 roll_decel=cfg.ball_roll_decel)
e_walls = (cfg.kick_e_wall_lo, cfg.kick_e_wall_hi)
print('roll_decel %.3f, budget %.3f m/s^2, e_wall %s, vmax %.1f; offsets %s' % (cfg.ball_roll_decel, bp.budget(), e_walls,
                                                                              a.vmax, a.offsets))
total_exact, total_robust = 0.0, 0.0
for c in p._corner_starts():
    s_from = (c - a.ahead) % bp.length
    v_from = float(np.interp(s_from, bp.s, bp.v_ref, period=bp.length))
    row_e, row_r = [], []
    for off in a.offsets:
        s_r = (c + off) % bp.length
        d = plan_release(bp, s_from, v_from, s_r, walls=walls, prm=prm, e_walls=e_walls, max_speed=a.vmax, margin=0.0)
        se = d['J_dribble_total'] - d['J_kick_total'] if 'J_kick_total' in d else None
        d = plan_release(bp, s_from, v_from, s_r, walls=walls, prm=prm, e_walls=e_walls, max_speed=a.vmax, margin=0.0,
                         heading_tol=a.htol, pos_tol=a.ptol)
        sr = d['J_dribble_total'] - d['J_kick_total'] if 'J_kick_total' in d else None
        row_e.append(se)
        row_r.append(sr)
    f = lambda r: ' '.join('%5s' % ('x' if v is None else '%+.1f' % v) for v in r)
    be = max([v for v in row_e if v is not None] or [0.0])
    br = max([v for v in row_r if v is not None] or [0.0])
    total_exact += max(be, 0)
    total_robust += max(br, 0)
    print('corner at s=%5.1f  exact: %s | +-%.2f rad: %s' % (c, f(row_e), a.htol, f(row_r)))
print('sum of the best per corner: exact heading %.1f s, robust %.1f s' % (total_exact, total_robust))
