"""Replay a recorded real-car run through the CURRENT controller (BallPusher, ROS-free), tick by tick at the recorded
/drive times, with the recorded pose, VESC speed, ball detections and LiDAR obstacles, as ball_push_node does.  Compares
its decisions with what the car did (EXPERIMENT_LOG E39: 92-96 % mode agreement on the code that was on the car).

    scripts/bag_to_run.py BAG run.pkl                                   (ROS python, once per bag)
    python3 scripts/replay_controller.py run.pkl --sync [--set key=value ...] [--params extra.yaml] [--trace t0,t1]

Parameters: config/ball.yaml + config/car_obstacles.yaml (+ --params, + --set), like car.launch.py obstacles:=true.
--trace prints every tick between t0 and t1 (s from the bag start): replayed mode / speed / steering vs recorded, the ball
estimate in the car frame, obstacles, safety filter.  It is open loop: the car moves as recorded, whatever the replay
commands, so only the decision at each moment can be compared."""
import argparse, math, pickle, sys, time
from dataclasses import fields
import numpy as np, yaml
from pathlib import Path
REPO = str(Path(__file__).resolve().parents[1])
sys.path.insert(0, REPO)
from ball_dribble.ball_control import BallPusher, Config
from ball_dribble.ros_obstacles import ObstacleTracker
from ball_dribble.mapwalls import MapWalls
from ball_dribble.physics import wrap

class NS:
    def __init__(self, **k): self.__dict__.update(k)

def make_map(M):
    info = NS(width=M['w'], height=M['h'], resolution=M['res'],
              origin=NS(position=NS(x=M['ox'], y=M['oy']), orientation=NS(x=0., y=0., z=0., w=1.)))
    return NS(info=info, data=M['data'].ravel())

def make_marker(o):
    typ, oid, x, y, sx, sy, th = o
    return NS(type=typ, id=oid, ns='obstacles', action=0, pose=NS(position=NS(x=x, y=y), orientation=NS(x=0., y=0., z=math.sin(th / 2), w=math.cos(th / 2))),
              scale=NS(x=sx, y=sy))

def load_params(extra_files=(), sets=()):
    p = {}
    for f in ['config/ball.yaml', 'config/car_obstacles.yaml'] + list(extra_files):
        d = yaml.safe_load(open(REPO + '/' + f)).get('ball_push_node', {}).get('ros__parameters', {})
        p.update(d)
    p['obstacle_topic'] = '/lidar_obstacles'
    for s in sets:
        k, v = s.split('=', 1)
        p[k] = yaml.safe_load(v)
    return p

def build(p):
    defaults = {f.name: f.default for f in fields(Config)}
    kw = {}
    for name, d in defaults.items():
        if name in p:
            kw[name] = type(d)(p[name]) if not isinstance(d, bool) else bool(p[name])
    wf = p.get('waypoint_file', 'ball_path.csv')
    kw['path_file'] = wf if wf.startswith('/') else REPO + '/paths/' + wf
    return Config(**{**{k: v for k, v in defaults.items()}, **kw})

def run(D, p, t_lo=None, t_hi=None, trace=None, quiet=False):
    cfg = build(p)
    pusher = BallPusher(cfg, control_period=0.05)
    pusher.walls = MapWalls(make_map(D['map']))
    pusher.planner = None
    otr = ObstacleTracker(timeout=1.0)
    LOX = float(p.get('lidar_offset_x', 0.275))
    ev = []
    for r in D['pf']: ev.append((r[0], 0, r))
    for r in D['odom']: ev.append((r[0], 1, r))
    for r in D['ballobs']: ev.append((r[0], 2, r))
    for t, obs in D['obs']: ev.append((t, 3, obs))
    for r in D['drive']: ev.append((r[0], 4, r))
    ev.sort(key=lambda e: (e[0], e[1]))
    pose = None; pose_stamp = None; yaw_rate = 0.0; prev_yaw = None; speed = 0.0; vesc = None; vesc_t = None; pose_t = None
    out = []
    t_base = D['pf'][0, 0]
    for t, kind, r in ev:
        if kind == 0:
            stamp, x, y, yaw, vx = r[1], r[2], r[3], r[4], r[5]
            x -= math.cos(yaw) * LOX; y -= math.sin(yaw) * LOX
            if pose_stamp is not None and stamp > pose_stamp + 1e-4 and prev_yaw is not None:
                rate = wrap(yaw - prev_yaw) / (stamp - pose_stamp)
                if abs(rate) < 8.0:
                    yaw_rate = 0.5 * yaw_rate + 0.5 * rate
            prev_yaw = yaw; pose = (x, y, yaw); pose_stamp = stamp; pose_t = t; speed = vx
        elif kind == 1:
            vesc, vesc_t = r[2], t
        elif kind == 2:
            pusher.observe(min(r[1], t), (r[2], r[3]))
        elif kind == 3:
            otr.update([make_marker(o) for o in r if o[0] != 'del'], t)
        elif kind == 4:
            if pose is None or t - pose_t > 0.5:
                continue
            if t_lo is not None and (t - t_base < t_lo or t - t_base > t_hi):
                # keep the state warm but do not tick outside the window? tick anyway (state continuity)
                pass
            sp = vesc if (vesc is not None and t - vesc_t <= 0.3) else speed
            obs = otr.obstacles(t)
            b = pusher.tracker.p if pusher.tracker.has else None
            keep = []
            for o in obs:
                if b is not None and float(o.bound_radius) <= 0.11 and math.hypot(o.x - b[0], o.y - b[1]) < 0.10:
                    continue
                keep.append(o)
            pusher.set_obstacles(keep, t)
            try:
                v_cmd, steer = pusher.update(t, pose, sp, yaw_rate, t_pose=min(pose_stamp, t))
            except Exception as exc:
                v_cmd, steer = 0.0, 0.0
                print('controller error at %.2f: %r' % (t - t_base, exc))
            info = pusher.info
            out.append((t - t_base, info['mode'], v_cmd, steer, r[2], r[3], len(keep), info.get('safety', False)))
            if trace and trace[0] <= t - t_base <= trace[1]:
                bc = None
                if pusher.tracker.has:
                    from ball_dribble.physics import world_to_car
                    bc = world_to_car(pose, pusher.tracker.p)[0]
                print('%6.2f %-8s v %.2f st %+5.1f | rec v %.2f st %+5.1f | ball(car) %s obs %d safety %s plan %s' % (
                    t - t_base, info['mode'], v_cmd, math.degrees(steer), r[2], math.degrees(r[3]),
                    'none' if bc is None else '(%.2f %+.2f)' % tuple(bc), len(keep), info.get('safety'), 'y' if pusher.plan is not None else 'n'))
    return out, pusher

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('pkl'); ap.add_argument('--set', action='append', default=[]); ap.add_argument('--trace', default=None)
    ap.add_argument('--sync', action='store_true', help='avoid_async 0')
    ap.add_argument('--params', action='append', default=[], help='extra yaml in config/, loaded last')
    a = ap.parse_args()
    D = pickle.load(open(a.pkl, 'rb'))
    p = load_params(extra_files=['config/' + f for f in a.params], sets=a.set)
    if a.sync:
        p['avoid_async'] = 0
    tr = [float(x) for x in a.trace.split(',')] if a.trace else None
    out, pusher = run(D, p, trace=tr)
    modes = [o[1] for o in out]
    agree = np.mean([o[1] == min(D['mode'], key=lambda s: abs(s[0] - (o[0] + D['pf'][0, 0])))[1] for o in out])
    dv = np.array([abs(o[2] - o[4]) for o in out]); ds = np.array([abs(o[3] - o[5]) for o in out])
    print('ticks %d  mode agreement %.0f%%  |dv| median %.3f  |dsteer| median %.1f deg p90 %.1f' % (len(out), 100 * agree, np.median(dv), math.degrees(np.median(ds)), math.degrees(np.percentile(ds, 90))))
