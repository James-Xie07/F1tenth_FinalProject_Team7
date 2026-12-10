"""Closed-loop sim with the CAR's own parameter stack (config/ball.yaml + car_obstacles.yaml + extra yaml + key=value),
the real pusher (notch, apex 0.50), a plant that turns like the real car (effective wheelbase 0.47), the VESC deadband,
the real-car LiDAR detector with the ball in the scan.
  python3 scripts/sim_car_config.py NAME "extra.yaml[,k=v,...]" scenario ...   -> one JSON line per scenario
spec BASELINE[,k=v] = the original controller (episode.baseline_config: MPC push, 0.5 m/s, no obstacle handling) on the
same notch / plant / perception; it stalls below the VESC deadband from standstill: use BASELINE,min_drive_speed=0.3.  Environment: TMAX (s, default 200), JOBS (4), OUT (folder: also save traces/<scn>.npz and
scenarios/<scn>.json in the benchmark layout, for make_football_video.py / report.py), PERC (lidar | ideal; ideal = the
episode's range-limited obstacle perception, 8 m), DET (LiDAR detector overrides k=v,k=v on CAR_DETECTOR);
diagnostics only: SCOOP (channel: the pusher modelled before E39), WB (plant wheelbase), BALLSCAN=0 (the LiDAR does not see the
ball, as with a scan plane above it)."""
import sys, json, os
from multiprocessing import Pool
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO + '/scripts'); sys.path.insert(0, REPO)
os.chdir(REPO)
from replay_controller import load_params, build
from ball_dribble import episode
from ball_dribble.benchmark import scenario_from_name
from ball_dribble.physics import CarParams
from ball_dribble.lidar_obstacles import CAR_DETECTOR
from ball_dribble.scenarios import base_path
from ball_dribble.obstacles import ObstacleSet
import numpy as np


def loss_context(scn, tr):
    """Every contact loss with what was around it: car speed / yaw rate, the nearest obstacle surface to the ball, the
    largest base-path curvature within 1.5 m of the ball.  cause: 'obstacle' (an obstacle within 1.5 m of the ball:
    a dodge / a late obstacle), 'corner' (|kappa| > 0.3 near the ball), else 'other'."""
    bp = base_path(scn.map)
    obs = ObstacleSet(scn.obstacles)
    t = tr['t']
    yr = np.gradient(np.unwrap(tr['car_yaw']), t) if len(t) > 2 else np.zeros(len(t))
    out = []
    for e in tr['events']:
        if e['kind'] != 'contact_lost':
            continue
        i = int(np.clip(np.searchsorted(t, e['t'] - 0.3), 0, len(t) - 1))   # the moment the contact ended
        s_b = float(bp.to_frenet(np.array([[e['x'], e['y']]]))[0][0])
        ds = (bp.s - s_b + bp.length / 2) % bp.length - bp.length / 2
        kmax = float(np.max(np.abs(bp.kappa[np.abs(ds) < 1.5]))) if np.any(np.abs(ds) < 1.5) else 0.0
        d_obs = float(obs.sdf(e['x'], e['y'], e['t'])) if len(obs) else float('inf')
        cause = 'obstacle' if d_obs < 1.5 else ('corner' if kmax > 0.3 else 'other')
        out.append(dict(t=round(e['t'], 2), s=round(s_b, 1), v=round(float(tr['car_v'][i]), 2),
                        yaw_rate=round(float(yr[i]), 2), kappa=round(kmax, 2),
                        d_obs=round(d_obs, 2) if d_obs != float('inf') else None, cause=cause))
    return out

def det_params():
    """CAR_DETECTOR + the DET environment variable's overrides (k=v,k=v)."""
    import yaml
    d = dict(CAR_DETECTOR)
    for q in [q for q in os.environ.get('DET', '').split(',') if q]:
        k, v = q.split('=', 1)
        d[k] = yaml.safe_load(v)
    return d


def job(a):
    name, spec, scn_name, t_max = a
    parts = [s for s in spec.split(',') if s]
    if scn_name.endswith('.json'):                         # a saved scenario (e.g. results/<run>/scenarios/<name>.json)
        from ball_dribble.scenarios import Scenario
        scn = Scenario.load(scn_name)
    else:
        scn = scenario_from_name(scn_name)
    if parts and parts[0] == 'BASELINE':
        import yaml
        cfg = episode.baseline_config(scn, **{k: yaml.safe_load(v) for k, v in (q.split('=', 1) for q in parts[1:])})
    else:
        p = load_params(['config/' + f for f in parts if f.endswith('.yaml')], [s for s in parts if '=' in s])
        p['avoid_async'] = 0
        cfg = build(p)
    scn.t_max = min(scn.t_max, t_max)
    perc = os.environ.get('PERC', 'lidar')
    if perc == 'ideal':
        scn.obstacle_sensing = dict(scn.obstacle_sensing or {}, range=8.0)
    scoop = os.environ.get('SCOOP', 'notch')                  # diagnostics only: 'channel' = the pusher modelled before E39
    if scoop != 'notch' and cfg is not None:
        from ball_dribble.physics import SCOOP_APEX_X
        cfg.scoop_kind, cfg.scoop_apex_x = scoop, SCOOP_APEX_X
    m, tr = episode.run(scn, cfg, scoop=scoop, scoop_apex=0.50 if scoop == 'notch' else None,
                       car_prm=CarParams(wheelbase=float(os.environ.get('WB', 0.47)), speed_deadband=0.2),
                       perception='lidar' if perc == 'lidar' else True,
                       lidar_kw=dict(ball_in_scan=os.environ.get('BALLSCAN', '1') != '0', det=det_params()), stop_on_reach=True)
    out = os.environ.get('OUT')
    if out:
        os.makedirs(out + '/traces', exist_ok=True); os.makedirs(out + '/scenarios', exist_ok=True)
        scn.save(out + '/scenarios/' + scn.name + '.json')
        np.savez_compressed(out + '/traces/' + scn.name + '.npz', events=json.dumps(tr['events'], default=float),
                            **{k: v for k, v in tr.items() if k != 'events'})
    keys = ('success', 'reached', 'time_to_target', 'progress', 'contact_pct', 'lost_contact_events', 'veh_obs_collisions',
            'veh_wall_collisions', 'mpc_ms_mean', 'controller_errors', 'failure', 't_end', 'recoveries',
            'min_obs_clearance', 'min_wall_clearance')
    r = dict(name=name, scenario=scn_name, **{k: (round(m[k], 3) if isinstance(m.get(k), float) else m.get(k)) for k in keys})
    r['losses'] = loss_context(scn, tr)
    return r

if __name__ == '__main__':
    name, spec, scns = sys.argv[1], sys.argv[2], sys.argv[3:]
    t_max = float(os.environ.get('TMAX', 200))
    with Pool(int(os.environ.get('JOBS', 4))) as pool:
        for r in pool.imap_unordered(job, [(name, spec, s, t_max) for s in scns]):
            print(json.dumps(r), flush=True)
