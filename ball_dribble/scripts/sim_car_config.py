"""Closed-loop sim with the CAR's own parameter stack (config/ball.yaml + car_obstacles.yaml + extra yaml + key=value),
the real pusher (notch, apex 0.50), a plant that turns like the real car (effective wheelbase 0.47), the VESC deadband,
the real-car LiDAR detector with the ball in the scan.
  python3 scripts/sim_car_config.py NAME "extra.yaml[,k=v,...]" scenario ...   -> one JSON line per scenario"""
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

def job(a):
    name, spec, scn_name, t_max = a
    parts = [s for s in spec.split(',') if s]
    p = load_params(['config/' + f for f in parts if f.endswith('.yaml')], [s for s in parts if '=' in s])
    p['avoid_async'] = 0
    cfg = build(p)
    scn = scenario_from_name(scn_name)
    scn.t_max = min(scn.t_max, t_max)
    m, _ = episode.run(scn, cfg, scoop='notch', scoop_apex=0.50, car_prm=CarParams(wheelbase=0.47, speed_deadband=0.2),
                       perception='lidar', lidar_kw=dict(ball_in_scan=True, det=dict(CAR_DETECTOR)), stop_on_reach=True)
    keys = ('success', 'reached', 'time_to_target', 'progress', 'contact_pct', 'lost_contact_events', 'veh_obs_collisions',
            'veh_wall_collisions', 'mpc_ms_mean', 'controller_errors')
    return dict(name=name, scenario=scn_name, **{k: (round(m[k], 3) if isinstance(m.get(k), float) else m.get(k)) for k in keys})

if __name__ == '__main__':
    name, spec, scns = sys.argv[1], sys.argv[2], sys.argv[3:]
    t_max = float(os.environ.get('TMAX', 200))
    with Pool(int(os.environ.get('JOBS', 4))) as pool:
        for r in pool.imap_unordered(job, [(name, spec, s, t_max) for s in scns]):
            print(json.dumps(r), flush=True)
