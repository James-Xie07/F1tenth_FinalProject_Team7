"""Per-tick controller state of one benchmark episode (LAP preset at 0.8 m/s, LiDAR car detector, ball not in the scan:
the settings of results/run_e41_regression.sh), e.g. to see why a run stands still (EXPERIMENT_LOG E42 §1).
    python3 scripts/diag_benchmark_episode.py <scenario.json> <t_max> <t0>:<t1> [every n-th tick] ['{"key": value}']
Prints mode, speed, commands, whether the tracker has the ball, the ball in the car frame, safety filter / blocked
flags and the reported obstacles within 2 m (car frame), then the episode metrics."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ball_dribble import benchmark, episode
from ball_dribble.lidar_obstacles import CAR_DETECTOR
from ball_dribble.scenarios import Scenario


def main():
    fn, tmax = sys.argv[1], float(sys.argv[2])
    t0, t1 = map(float, sys.argv[3].split(':'))
    every = int(sys.argv[4]) if len(sys.argv) > 4 else 4
    extra = json.loads(sys.argv[5]) if len(sys.argv) > 5 else {}
    scn = Scenario.load(fn)
    scn.t_max = tmax
    cfg = benchmark.controller_config('lap', scn, dict(max_speed=0.8, mpc_max_speed=0.8, chase_speed=0.9, **extra))
    k = [0]

    def hook(t, pu, car, ball):
        if not t0 <= t <= t1:
            return
        k[0] += 1
        if k[0] % every:
            return
        x, y, yaw = car.pose
        c, s = math.cos(yaw), math.sin(yaw)
        tc = lambda px, py: ((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c)
        det = ' '.join('(%.2f,%+.2f r%.2f)' % (*tc(o.x, o.y), getattr(o, 'radius', 0) or 0)
                       for o in pu.obstacles if math.hypot(*tc(o.x, o.y)) < 2.0)
        i = pu.info
        print('%6.2f %-8s v %+.2f vcmd %+.2f st %+5.1f hasball %s ball(%.2f %+.2f) saf %s blk %s | det<2m %s' % (
            t, pu.mode, car.v, pu.v_cmd, math.degrees(pu.steer_cmd), pu.tracker.has, *tc(*ball), i.get('safety'),
            i.get('blocked'), det), flush=True)

    m, _ = episode.run(scn, cfg, stop_on_reach=True, perception='lidar',
                       lidar_kw=dict(ball_in_scan=False, det=dict(CAR_DETECTOR)), hook=hook)
    print({q: m[q] for q in ('success', 'veh_obs_collisions', 'lost_contact_events', 'failure')})


if __name__ == '__main__':
    main()
