"""Benchmark: run controllers over a seeded scenario suite in parallel, save every scenario, metric and trace.

    python3 -m ball_dribble.benchmark --controller baseline --levels 0 1 2 3 4 5 --seeds 0-9 --out results/baseline
    python3 -m ball_dribble.benchmark --controller improved --families near_ball dynamic --seeds 0-4 --out results/x
    python3 -m ball_dribble.benchmark --controller improved --set mpc_horizon=30 --set avoid_margin=0.06 ...

Output directory:
    scenarios/<name>.json      the exact scenario (obstacles, start, target, sensing) — reload with Scenario.load
    runs.jsonl                 one metrics record per run (plus controller name and overrides)
    runs.csv                   the same, flat
    traces/<name>.npz          per-run trace (with --traces)
    summary.json / summary.md  aggregates per level / family
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from . import episode
from .scenarios import FAMILIES, LEVELS, Scenario, generate

AGG = (  # (metric, how) shown in tables
    ('success', 'rate'), ('reached', 'rate'), ('contact_pct', 'mean'), ('lost_contact_events', 'mean'),
    ('veh_obs_collisions', 'sum'), ('veh_wall_collisions', 'sum'), ('ball_obs_contacts', 'sum'), ('ball_obs_impacts', 'sum'),
    ('time_to_target', 'mean'), ('progress', 'mean'), ('ball_track_err_rms', 'mean'), ('ball_speed_err_rms', 'mean'),
    ('car_track_err_rms', 'mean'), ('ball_car_dist_mean', 'mean'), ('effort_accel', 'mean'), ('effort_steer_rate', 'mean'),
    ('max_abs_steer', 'max'), ('max_abs_accel', 'max'), ('mpc_ms_mean', 'mean'), ('mpc_ms_p95', 'mean'), ('mpc_ms_max', 'max'),
    ('mpc_failures', 'sum'), ('mpc_infeasible', 'sum'), ('mpc_soft_violations', 'sum'), ('controller_errors', 'sum'),
    ('min_obs_clearance', 'min'), ('min_wall_clearance', 'min'),
)


def controller_config(name, scn, overrides=None):
    """Named controller presets.  'baseline' = the launch-profile configuration of the original controller."""
    kw = {}
    if name == 'baseline':
        pass
    elif name == 'stanley':
        kw['push_controller'] = 'stanley'
    elif name == 'improved':
        kw.update(IMPROVED)
    elif name == 'fast':
        kw.update(FAST)
    elif name == 'lap':
        kw.update(LAP)
    elif name == 'simfast':
        kw.update(SIMFAST)
    elif name == 'simkick':
        kw.update(SIMKICK)
    elif name == 'simmax':
        kw.update(SIMMAX)
    elif name == 'simmaxkick':
        kw.update(SIMMAXKICK)
    elif name == 'simhybrid':
        kw.update(SIMHYBRID)
    else:
        raise ValueError('unknown controller %s' % name)
    kw.update(overrides or {})
    return episode.baseline_config(scn, **kw)


# The obstacle-aware controller: obstacle_mode on, a 2 s / 0.1 s MPC horizon (see EXPERIMENT_LOG.md for how each value
# was chosen).  Every key is a ball_control.Config field, so the same values work as ROS parameters.
IMPROVED = dict(obstacle_mode=True, mpc_dt=0.1, mpc_horizon_s=2.0, mpc_n_obs=3, mpc_obs_margin=0.03, mpc_ball_hold=True,
                mpc_q_terminal=0.0, avoid_margin=0.05, mpc_solver='CLARABEL',
                search_unseen_speed=0.4,
                unstick_time=2.0, safety_margin_free=0.02, safety_governor=True)   # E11a + E11d (EXPERIMENT_LOG)


# Higher speeds (max_speed / mpc_max_speed / chase_speed set per run): the MPC speed-lag fix, speed-aware safety stop,
# speed-dependent dodge curvature, car limits for the profiles (EXPERIMENT_LOG E15-E16).
FAST = dict(IMPROVED, mpc_lag_comp=True, safety_speed_aware=True, avoid_kappa_speed=True, mpc_max_accel=1.0, mpc_max_brake=1.0,
            lat_accel_limit=3.0, chase_lat_accel=3.0)


# Closed-loop lap with sparse static obstacles (prompt round 3, task 1): FAST at 1.5 m/s with the E24/E27 best settings
# (hold_margin 0.9 = 0.9 x the controller's 0.15 m/s^2, itself 0.8 x the measured median: owner to confirm).  Needs an
# 8 m obstacle look-ahead: the LiDAR detector's max_range (8 m) or --obs-range 8 with ideal perception.
LAP = dict(FAST, max_speed=1.5, mpc_max_speed=1.5, chase_speed=1.6, profile_brake_scale=0.7, hold_margin=0.9)


# Simulation-only presets at the car's own limits (HANDOFF §0: 5 m/s, 5 m/s^2 longitudinal, 3 m/s^2 lateral), for the
# SpatialTrajoptRacing tracks (owner, 2026-12-03).  Run with `--car max_accel=5 --car max_brake=5` for the plant.  The held
# ball still limits braking to hold_margin x ball_roll_decel.  SIMKICK = + the E25 kick stack.
SIMFAST = dict(LAP, max_speed=3.0, mpc_max_speed=3.0, chase_speed=3.0, mpc_max_accel=3.0, mpc_max_brake=3.0)
SIMKICK = dict(SIMFAST, kick_mode=True, kick_commit=True, track_walls=True, kick_pos_tol=0.25, recover_reverse=True)
# SIMULATION ONLY, "as fast as the controller can" (owner, 2026-12-04: not conservative, sim only; the real car stays on
# Levine with config/car_lap.yaml).  Run with `--car max_accel=5 --car max_brake=5`.  EXPERIMENT_LOG E34 has why each is here.
SIMMAX = dict(SIMFAST,
              # the car's limits, the sim ball's own rolling deceleration (0.187, no 0.8 factor)
              max_speed=5.0, mpc_max_speed=5.0, chase_speed=5.0, mpc_max_accel=5.0, mpc_max_brake=5.0, speed_up=3.0,
              ball_roll_decel=0.187, hold_margin=0.95,
              # keep 40 % of the ball-hold budget in reserve in corners and when braking for them: at 3-4 m/s the turn
              # itself uses most of it and the MPC (soft speed tracking) lags the profile, so there was none left to
              # correct a lateral error or to brake (11 of 23 empty laps lost the ball before)
              profile_brake_scale=0.6, profile_turn_scale=0.6,
              # MPC: re-linearise around the reference when the first solve is infeasible-ish (full-lock plans at > 3 m/s)
              mpc_relinearize=True,
              # safety filter: the sim car brakes at 5 m/s^2; Stanley-mode look-ahead 0.4 s without the 1 m/s^2 governor;
              # PUSH hard stop only after 3 ticks of predicted penetration (a one-tick MPC glitch dropped the ball)
              safety_hard_brake=5.0, safety_governor=False, safety_time=0.4, safety_confirm=3,
              # re-catching a lost ball quickly: chase / approach / search faster, brake into the final approach along a
              # profile, back up to a ball just behind instead of a whole lap, look-reverse up to 9.5 m at 1 m/s
              chase_brake=4.0, approach_decel=3.0, search_speed=2.0, lost_time=2.5, approach_speed=2.0, stage_speed=1.5,
              chase_brake_profile=True, chase_back=8.0, track_walls=True, recover_reverse=True, recover_look=True,
              recover_dist=8.0, recover_back_max=9.5, unstick_speed=1.0, unstick_stop_profile=True)
# SIMMAXKICK: + a relaxed kick planner (a kick only needs to save 0.2 s, corners up to 30 m ahead, run-up / chase at
# 3 m/s^2, release position tolerance off, heading tolerance 0.1 rad)
SIMMAXKICK = dict(SIMMAX, kick_mode=True, kick_commit=True, kick_margin=0.2, kick_plan_ahead=30.0, kick_accel=3.0,
                  kick_decel=5.0, kick_pos_tol=0.0, kick_heading_tol=0.1)

# SIMHYBRID (E46, the "Bonus" task, SIMULATION ONLY): the hybrid dribble / kick controller made to win.  Releases are
# "straight kicks": the free ball slows at its own rolling deceleration (faster than the held-ball profile may brake) and
# is shadowed ~10 cm behind and re-seated before the corner, never banked off a wall.  The planner chooses the release
# point AND speed, predicts every release sample to its catch and takes the expected time with a failure penalty.
SIMHYBRID = dict(SIMMAXKICK, kick_follow=True, kick_follow_pred=True, kick_launch=True, kick_catch_wall=0.25,
                 kick_heading_tol=0.05, kick_lat_tol=0.03, kick_fail_cost=15.0, kick_min_success=0.7, kick_v_options=5,
                 kick_screen=4, kick_offsets_far=20.0, kick_no_bounce=True, kick_plan_ahead=50.0, kick_release_window=1.0,
                 kick_margin=0.5, kick_catch_clear=5.0)


# Controller values used before the real-car measurements (2026-11-29), for --legacy (with physics.LEGACY_*).
LEGACY_CFG = dict(wheelbase=0.46, cmd_delay=0.10, speed_tau=0.25, lead=0.18, scoop_apex_x=0.1651 + 0.58 / 2 + 0.02, ball_roll_decel=0.35, ball_e_wall=0.45, ball_wall_tangential=1.0,
                  kick_e_wall_lo=0.45, kick_e_wall_hi=0.85)


def _job(args):
    scn_dict, controller, overrides, trace_dir, run_kw = args
    scn = Scenario.from_dict(scn_dict)
    try:
        cfg = controller_config(controller, scn, overrides)
        m, tr = episode.run(scn, cfg, **run_kw)
    except Exception as exc:                                  # a crash is a result too: record it, never hide it
        import traceback
        return dict(scenario=scn.name, level=scn.level, family=scn.family, seed=scn.seed, feasible=scn.feasible, success=False,
                    reached=False, failure='crash', error=repr(exc), traceback=traceback.format_exc()[-2000:])
    ev = tr.pop('events')
    if trace_dir:
        np.savez_compressed(os.path.join(trace_dir, scn.name + '.npz'), events=json.dumps(ev, default=float), **tr)
    m['events'] = ev
    return m


def parse_seeds(spec):
    out = []
    for part in spec:
        if '-' in str(part):
            a, b = str(part).split('-')
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def parse_overrides(items):
    out = {}
    for it in items or []:
        k, v = it.split('=', 1)
        try:
            out[k] = json.loads(v)
        except json.JSONDecodeError:
            out[k] = v
    return out


def scenario_from_name(name):
    """'levine2nd_level4_s3' -> generate(4, 3); 'levine2nd_near_ball_s1' -> generate(0, 1, family='near_ball')."""
    map_name, rest = name.split('_', 1)
    fam, seed = rest.rsplit('_s', 1)
    if fam.startswith('lap') and 'x' in fam:                  # lap scenarios: levine2nd_lap5x2_s0 (laps.py)
        from .laps import generate_lap
        nl, ns = fam[3:].split('x')
        ns, nd = ns.split('d') if 'd' in ns else (ns, 0)        # lap6x2d3: + 3 moving obstacles
        return generate_lap(int(nl), int(ns), int(seed), map_name, n_dyn=int(nd))
    if fam.startswith('level') and fam[5:].isdigit():
        return generate(int(fam[5:]), int(seed), map_name)
    return generate(0, int(seed), map_name, family=fam)


def build_suite(levels, families, seeds, family_seeds, map_name):
    scns = [generate(lv, s, map_name) for lv in levels for s in seeds]
    for fam in families:
        scns += [generate(0, s, map_name, family=fam) for s in family_seeds]
    return scns


def aggregate(rows, key):
    groups = {}
    for r in rows:
        groups.setdefault(r.get(key), []).append(r)
    out = {}
    for g, rs in sorted(groups.items(), key=lambda kv: str(kv[0])):
        d = dict(n=len(rs), feasible=sum(bool(r.get('feasible')) for r in rs), crashes=sum(r.get('failure') == 'crash' for r in rs))
        for metric, how in AGG:
            vals = [r.get(metric) for r in rs if r.get(metric) is not None]
            vals = [float(v) for v in vals if not (isinstance(v, float) and math.isnan(v))]
            if not vals:
                d[metric] = None
            elif how == 'rate':
                d[metric] = float(np.mean(vals))
            elif how == 'mean':
                d[metric] = float(np.mean(vals))
            elif how == 'sum':
                d[metric] = float(np.sum(vals))
            elif how == 'max':
                d[metric] = float(np.max(vals))
            elif how == 'min':
                d[metric] = float(np.min(vals))
        fails = {}
        for r in rs:
            fails[r.get('failure')] = fails.get(r.get('failure'), 0) + 1
        d['failures'] = fails
        out[str(g)] = d
    return out


TABLE_COLS = (('success', 'succ', '{:.0%}'), ('reached', 'reach', '{:.0%}'), ('contact_pct', 'contact', '{:.0%}'),
              ('lost_contact_events', 'losses', '{:.1f}'), ('veh_obs_collisions', 'car-obs', '{:.0f}'),
              ('veh_wall_collisions', 'car-wall', '{:.0f}'), ('ball_obs_contacts', 'ball-obs', '{:.0f}'),
              ('time_to_target', 't_target', '{:.1f}'), ('progress', 'progress', '{:.0%}'),
              ('ball_track_err_rms', 'ball_err', '{:.3f}'), ('mpc_ms_mean', 'mpc_ms', '{:.1f}'), ('mpc_failures', 'mpc_fail', '{:.0f}'))


def table(agg, title):
    lines = ['| %s | n | %s | failure modes |' % (title, ' | '.join(c[1] for c in TABLE_COLS)),
             '|' + '---|' * (len(TABLE_COLS) + 3)]
    for g, d in agg.items():
        cells = []
        for key, _, fmt in TABLE_COLS:
            v = d.get(key)
            cells.append('—' if v is None else fmt.format(v))
        fm = ', '.join('%s %d' % (k, v) for k, v in sorted(d['failures'].items(), key=lambda kv: -kv[1]))
        lines.append('| %s | %d | %s | %s |' % (g, d['n'], ' | '.join(cells), fm))
    return '\n'.join(lines)


def run_suite(scns, controller, overrides, out, jobs=4, traces=False, run_kw=None, quiet=False):
    os.makedirs(os.path.join(out, 'scenarios'), exist_ok=True)
    trace_dir = os.path.join(out, 'traces') if traces else None
    if trace_dir:
        os.makedirs(trace_dir, exist_ok=True)
    for s in scns:
        s.save(os.path.join(out, 'scenarios', s.name + '.json'))
    tasks = [(s.to_dict(), controller, overrides, trace_dir, run_kw or {}) for s in scns]
    rows = []
    t0 = time.time()
    with open(os.path.join(out, 'runs.jsonl'), 'w') as fj:
        with Pool(jobs) as pool:
            for m in pool.imap_unordered(_job, tasks):
                m['controller'] = controller
                m['overrides'] = overrides
                rows.append(m)
                fj.write(json.dumps(m, default=float) + '\n')
                fj.flush()
                if not quiet:
                    print('[%4.0fs] %-36s %-17s reach=%-5s contact=%3.0f%% car-obs=%s mpc=%.1fms %s' % (
                        time.time() - t0, m['scenario'], m.get('failure'), m.get('reached'), 100 * (m.get('contact_pct') or 0),
                        m.get('veh_obs_collisions'), m.get('mpc_ms_mean') or float('nan'),
                        ('t=%.1f' % m['time_to_target']) if m.get('reached') else ''), flush=True)
    rows.sort(key=lambda r: (r.get('family', ''), r.get('level', 0), r.get('seed', 0)))
    keys = [k for k in rows[0].keys() if k not in ('events', 'modes', 'overrides', 'traceback')] if rows else []
    for r in rows:
        for k in r:
            if k not in keys and k not in ('events', 'modes', 'overrides', 'traceback'):
                keys.append(k)
    with open(os.path.join(out, 'runs.csv'), 'w', newline='') as fc:
        w = csv.DictWriter(fc, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in keys})
    summ = dict(controller=controller, overrides=overrides, n=len(rows), wall_time=time.time() - t0,
                by_family=aggregate(rows, 'family'), overall=aggregate([dict(r, all='all') for r in rows], 'all'),
                overall_feasible=aggregate([dict(r, all='feasible') for r in rows if r.get('feasible')], 'all'))
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(summ, f, indent=1, default=float)
    md = '\n\n'.join([table(summ['by_family'], 'group'), table(summ['overall'], 'all'), table(summ['overall_feasible'], 'feasible')])
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write('# %s %s\n\n%s\n' % (controller, json.dumps(overrides), md))
    if not quiet:
        print(md)
    return rows, summ


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--controller', default='baseline', choices=('baseline', 'stanley', 'improved', 'fast', 'lap', 'simfast', 'simkick', 'simmax', 'simmaxkick', 'simhybrid'))
    ap.add_argument('--levels', nargs='*', type=int, default=[])
    ap.add_argument('--families', nargs='*', default=[], help='any of: ' + ' '.join(FAMILIES) + ' | all')
    ap.add_argument('--seeds', nargs='*', default=['0-9'])
    ap.add_argument('--family-seeds', nargs='*', default=None)
    ap.add_argument('--map', default='levine2nd')
    ap.add_argument('--out', required=True)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--traces', action='store_true')
    ap.add_argument('--set', action='append', help='Config override key=value (JSON value)')
    ap.add_argument('--no-stop', action='store_true', help='keep running after the target is reached')
    ap.add_argument('--sim-roll-decel', type=float, default=None,
                    help='rolling deceleration of the SIMULATED ball (default BallParams: measured 0.187); set ball_roll_decel too')
    ap.add_argument('--perception', default='ideal', choices=('ideal', 'lidar'),
                    help="obstacle perception: 'ideal' (range + line of sight) or 'lidar' (simulated scan + detector)")
    ap.add_argument('--lidar-ball', action='store_true',
                    help="perception lidar: the simulated scan also hits the ball (as on the real car, owner 2026-12-01)")
    ap.add_argument('--lidar-det', action='append', default=[],
                    help='perception lidar: DetectorParams override key=value, e.g. --lidar-det min_width=0.1; '
                         "'--lidar-det car' = the real-car values of config/ball.yaml")
    ap.add_argument('--legacy', action='store_true',
                    help='plant and controller values used before the real-car measurements (roll 0.35, e_wall 0.45, '
                         'wheelbase 0.46, scoop apex 0.475): reproduces results from before 2026-11-29')
    ap.add_argument('--cam', action='append', default=[],
                    help='simulated camera override CameraParams key=value (angles in degrees with a _deg suffix), '
                         'e.g. --cam pitch_deg=18')
    ap.add_argument('--car', action='append', default=[],
                    help='simulated car override CarParams key=value, e.g. --car speed_deadband=0.2 (the real VESC)')
    ap.add_argument('--obstacle-file', default=None,
                    help='replace every scenario\'s obstacles with these (JSON/YAML list or scenario, map frame), e.g. '
                         'the positions the owner placed on the real track')
    ap.add_argument('--obs-range', type=float, default=None,
                    help="ideal perception: report obstacles this far ahead (scenario default 4 m; the LiDAR detector: 8 m)")
    ap.add_argument('--t-max', type=float, default=None, help='cap every scenario at this simulated time [s]')
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--scenarios', nargs='*', default=[], help='explicit names, e.g. levine2nd_level4_s3 levine2nd_near_ball_s1')
    a = ap.parse_args(argv)
    fams = list(FAMILIES) if a.families == ['all'] else a.families
    seeds = parse_seeds(a.seeds)
    fseeds = parse_seeds(a.family_seeds) if a.family_seeds else seeds
    levels = list(LEVELS) if a.levels == [-1] else a.levels
    scns = build_suite(levels, fams, seeds, fseeds, a.map)
    scns += [scenario_from_name(n) for n in a.scenarios]
    if a.t_max is not None:
        for sc in scns:
            sc.t_max = min(sc.t_max, a.t_max)
    if a.obstacle_file:
        from .ros_obstacles import load_obstacles
        obs = [o.to_dict() for o in load_obstacles(a.obstacle_file)]
        for sc in scns:
            sc.obstacles = list(obs)
    if a.obs_range is not None:
        for sc in scns:
            sc.obstacle_sensing = dict(sc.obstacle_sensing or {}, range=a.obs_range)
    print('%d scenarios, controller %s, overrides %s' % (len(scns), a.controller, parse_overrides(a.set)), flush=True)
    run_kw = dict(stop_on_reach=not a.no_stop, perception='lidar' if a.perception == 'lidar' else True)
    if a.perception == 'lidar':
        from .lidar_obstacles import CAR_DETECTOR
        det = {}
        for it in a.lidar_det:
            if it == 'car':
                det.update(CAR_DETECTOR)
            else:
                k, v = it.split('=', 1)
                det[k] = json.loads(v)
        run_kw['lidar_kw'] = dict(ball_in_scan=a.lidar_ball, det=det)
    from .physics import BallParams, CameraParams, CarParams, LEGACY_BALL, LEGACY_CAMERA, LEGACY_CAR, LEGACY_SCOOP_APEX_X
    overrides = parse_overrides(a.set)
    ball_kw = {}
    if a.legacy:
        overrides = {**LEGACY_CFG, **overrides}
        ball_kw = dict(LEGACY_BALL)
        run_kw.update(car_prm=CarParams(**LEGACY_CAR), scoop_apex=LEGACY_SCOOP_APEX_X, cam_prm=CameraParams(**LEGACY_CAMERA))
    if a.car:
        car_kw = dict(run_kw['car_prm'].__dict__) if 'car_prm' in run_kw else {}
        for it in a.car:
            k, v = it.split('=', 1)
            car_kw[k] = float(v)
        run_kw['car_prm'] = CarParams(**car_kw)
    if a.sim_roll_decel is not None:
        ball_kw['roll_decel'] = a.sim_roll_decel
    if ball_kw:
        run_kw['ball_prm'] = BallParams(**ball_kw)
    if a.cam:
        import math
        cam_kw = dict(run_kw['cam_prm'].__dict__) if 'cam_prm' in run_kw else {}
        for it in a.cam:
            k, v = it.split('=', 1)
            if k.endswith('_deg'):
                k, v = k[:-4], math.radians(float(v))
            cam_kw[k] = float(v)
        run_kw['cam_prm'] = CameraParams(**cam_kw)
    run_suite(scns, a.controller, overrides, a.out, a.jobs, a.traces, run_kw, quiet=a.quiet)


if __name__ == '__main__':
    sys.exit(main())
