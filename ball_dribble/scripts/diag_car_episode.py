"""Per-tick controller state of one car-stack sim episode (scripts/sim_car_config.py settings: ball.yaml +
car_obstacles.yaml + extra, V notch, plant wheelbase 0.47 + VESC deadband, real-car LiDAR detector, ball in the scan),
to see how the planned ball path and the PUSH MPC reference change between replans (EXPERIMENT_LOG E44 §3 / E45).
    python3 scripts/diag_car_episode.py SPEC SCENARIO T0:T1 [every n-th tick]     (TMAX = t1 + 1 by default)
Columns: t, mode, car speed, steering command [deg], whether a plan is installed (P = avoid plan, - = base path),
ball s / e on the base path, the plan's offset e_plan and its heading against the base path at the ball (deg), the
MPC reference's second point (k = 1, 0.1 s on; k = 0 is the car's own pose with mpc_ref_trailer) in the car
frame (x, y, heading deg) and its heading at k = 10 (1 s on), the car's heading against
the base path (deg)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__))))
import sim_car_config as S                                          # noqa: E402  (chdir to the package root)
from ball_dribble import episode                                    # noqa: E402
from ball_dribble.benchmark import scenario_from_name               # noqa: E402
from ball_dribble.physics import CarParams, wrap                    # noqa: E402
from ball_dribble.push_mpc import push_reference                    # noqa: E402
from replay_controller import load_params, build                    # noqa: E402


def main():
    spec, scn_name = sys.argv[1], sys.argv[2]
    t0, t1 = map(float, sys.argv[3].split(':'))
    every = int(sys.argv[4]) if len(sys.argv) > 4 else 2
    parts = [s for s in spec.split(',') if s]
    p = load_params(['config/' + f for f in parts if f.endswith('.yaml')], [s for s in parts if '=' in s])
    p['avoid_async'] = 0
    cfg = build(p)
    scn = scenario_from_name(scn_name)
    scn.t_max = float(os.environ.get('TMAX', t1 + 1.0))
    k = [0]

    def hook(t, pu, car, ball):
        if not t0 <= t <= t1:
            return
        k[0] += 1
        if k[0] % every:
            return
        bp = pu.base_path
        x, y, yaw = car.pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        tc = lambda px, py: ((px - x) * c + (py - y) * s_, -(px - x) * s_ + (py - y) * c)
        sb, eb, yb = bp.project(np.asarray(ball, float))[:3]
        sc, _, yc = bp.project(np.array([x, y]))[:3]
        planned = pu.path is not bp
        e_pl, h_pl = 0.0, 0.0
        if planned:
            sp, ep, yp = pu.path.project(np.asarray(ball, float))[:3]
            q = pu.path.at(sp)[0]
            e_pl = float(bp.project(q)[1])
            h_pl = math.degrees(wrap(yp - yb))
        ref = ''
        mpc = pu.push_mpc
        if pu.mode == 'PUSH' and mpc is not None:
            rider = np.array([x + pu.rider * c, y + pu.rider * s_])
            sr = pu.path.project(rider)[0]
            R = push_reference(pu.path, mpc.cfg, sr, yaw, 0.5, rear0=np.array([x, y]) if pu.cfg.mpc_ref_trailer else None)
            r0 = tc(*R[:2, 1])
            ref = 'ref1 (%+.2f %+.2f %+5.1f) ref10 %+5.1f' % (r0[0], r0[1], math.degrees(wrap(R[3, 1] - yaw)),
                                                             math.degrees(wrap(R[3, min(R.shape[1] - 1, 10)] - yaw)))
        print('%6.2f %-8s v %.2f st %+5.1f %s | ball s %6.2f e %+.2f | plan e %+.2f h %+5.1f | car hdg %+5.1f | %s' % (
            t, pu.mode, car.v, math.degrees(pu.steer_cmd), 'P' if planned else '-', sb, eb, e_pl, h_pl,
            math.degrees(wrap(yaw - yc)), ref), flush=True)

    m, tr = episode.run(scn, cfg, scoop='notch', scoop_apex=0.50,
                        car_prm=CarParams(wheelbase=0.47, speed_deadband=0.2), perception='lidar',
                        lidar_kw=dict(ball_in_scan=True, det=S.det_params()), stop_on_reach=True, hook=hook)
    print({q: m[q] for q in ('success', 'veh_obs_collisions', 'lost_contact_events', 'failure', 't_end')})


if __name__ == '__main__':
    main()
