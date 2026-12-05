"""Closed-loop episode of a dribbling scenario with obstacles and a target, with full instrumentation (ROS-free).

Same plant, sensing and timing model as sim.run (car with servo / speed lags and command latency, rolling ball against the
scoop and walls, D435-like camera with latency, noisy and delayed pose), plus:
  * static and moving obstacles: the ball bounces off them, they block the camera's line of sight, the car's footprint is
    checked against them;
  * an obstacle "perception" stage that hands the controller the obstacles it could see (range, line of sight, optional
    pop-up range, position noise) — only if the controller has set_obstacles();
  * a target: the episode ends when the ball centre is within target_radius of it;
  * metrics for every item of the evaluation plan and a trace for plots.

A controller error (e.g. a failed MPC solve) is handled the way ball_push_node does it: that tick commands zero speed and
steering, and the failure is counted.
"""
import math
import time
from copy import deepcopy

import numpy as np

from .ball_control import BallPusher, Config
from .obstacles import ObstacleSet, Obstacle, World, ball_obstacle_contact, car_outline, exact_clearance
from .physics import (BallParams, Camera, CameraParams, Car, CarParams, ball_step, car_to_world, car_velocity_field,
                      footprint_points, make_scoop, rider_x, wall_clearance)
from .scenarios import base_path, load_walls, start_pose

MODES = ('SEARCH', 'PUSH', 'APPROACH', 'CHASE', 'BLOCKED', 'REVERSE', 'KICK')
INFEASIBLE = ('infeasible', 'infeasible_inaccurate', 'unbounded', 'unbounded_inaccurate')


class ObstaclePerception:
    """What the controller is told about obstacles: those within `range` of the car with a clear line of sight to the map
    walls (and within `reveal_range` when > 0: pop-up obstacles), with Gaussian position noise.  Static obstacles are
    remembered once seen; moving ones are reported only while visible, with their (noisy) velocity."""

    def __init__(self, obstacles, walls, range=4.0, noise=0.0, reveal_range=0.0, seed=0):
        self.obs, self.walls = list(obstacles), walls
        self.range, self.noise, self.reveal = float(range), float(noise), float(reveal_range)
        self.rng = np.random.default_rng(seed)
        self.seen = {}                      # index -> Obstacle as first perceived (static ones keep their noisy estimate)

    def _visible(self, o, pose, t):
        eye = np.array([pose[0] + 0.3 * math.cos(pose[2]), pose[1] + 0.3 * math.sin(pose[2])])
        c = o.center(t)
        d_surf = float(o.sdf(eye[0], eye[1], t))
        lim = self.range if self.reveal <= 0 else min(self.range, self.reveal)
        if d_surf > lim:
            return False
        n = max(3, int(np.hypot(*(c - eye)) / 0.05))
        seg = eye + np.outer(np.linspace(0, 1, n), c - eye)
        return float(self.walls.dist(seg[:, 0], seg[:, 1]).min()) > 0.0

    def perceive(self, pose, t):
        out = []
        for i, o in enumerate(self.obs):
            vis = self._visible(o, pose, t)
            if not o.dynamic:
                if vis and i not in self.seen:
                    q = deepcopy(o)
                    if self.noise > 0:
                        q.x += self.rng.normal(0, self.noise)
                        q.y += self.rng.normal(0, self.noise)
                    self.seen[i] = q
                if i in self.seen:
                    out.append(self.seen[i])
            elif vis:
                c, v = o.center(t), o.velocity(t)
                nz = self.rng.normal(0, self.noise, 2) if self.noise > 0 else np.zeros(2)
                out.append(Obstacle(o.kind, float(c[0] + nz[0]), float(c[1] + nz[1]), radius=o.radius, hx=o.hx, hy=o.hy, yaw=o.yaw,
                                    vx=float(v[0]), vy=float(v[1]), t_span=0.0, t0=t))   # constant-velocity prediction from now
        return out


def instrument_mpc(pusher, stats):
    """Wrap the push MPC's solve() to time it and count failures, without changing what it returns or raises."""
    mpc = getattr(pusher, 'push_mpc', None)
    if mpc is None:
        return
    orig = mpc.solve

    def timed(*a, **k):
        t0 = time.perf_counter()
        try:
            out = orig(*a, **k)
        except Exception:
            stats['failures'] += 1
            status = str(getattr(getattr(mpc, 'problem', None), 'status', 'error'))
            stats['statuses'][status] = stats['statuses'].get(status, 0) + 1
            if status in INFEASIBLE:
                stats['infeasible'] += 1
            raise
        finally:
            stats['times'].append(time.perf_counter() - t0)
        extra = getattr(mpc, 'last_stats', None) or {}
        if extra.get('slack_max', 0.0) > stats['slack_tol']:
            stats['soft_violations'] += 1
        stats['slack_max'] = max(stats['slack_max'], extra.get('slack_max', 0.0))
        return out
    mpc.solve = timed


def baseline_config(scn, **kw):
    """The controller exactly as the launch profiles configure it (config/sim*.yaml): MPC push, 0.5 m/s, channel scoop."""
    base = dict(path_file=scn.path_file, push_controller='mpc', max_speed=0.5)
    base.update(kw)
    return Config(**base)


def run(scn, cfg=None, dt=0.002, control_period=0.05, trace_dt=0.05, car_prm=None, ball_prm=None, cam_prm=None,
        scoop='channel', stop_on_reach=True, perception=True, wall_time_limit=None, hook=None, scoop_apex=None,
        lidar_kw=None):
    """Run one scenario.  Returns (metrics dict, trace dict).  hook(t, pusher, car, ball_xy) is called after every
    controller tick (debugging).  lidar_kw (perception='lidar'): ball_in_scan (the scan also hits the ball, as on a car
    whose LiDAR plane is low enough), det (DetectorParams overrides)."""
    walls = load_walls(scn.map)
    bpath = base_path(scn.map)
    cfg = deepcopy(cfg) if cfg is not None else baseline_config(scn)
    cfg.path_file = scn.path_file
    cfg.scoop_kind = scoop
    seed = int(scn.seed)
    obstacles = ObstacleSet(scn.obstacles)
    world = World(walls, obstacles)

    wall_t0 = time.perf_counter()
    pusher = BallPusher(cfg, walls=walls, control_period=control_period)
    init_time = time.perf_counter() - wall_t0
    set_obs = getattr(pusher, 'set_obstacles', None)
    set_target = getattr(pusher, 'set_target', None)
    if set_target is not None:
        set_target(np.array(scn.target_xy, float), scn.target_radius)
    if perception == 'lidar':                            # simulated 2D LiDAR + LidarObstacleDetector (lidar_obstacles.py)
        from .lidar_obstacles import DetectorParams, LidarParams, SimLidarPerception
        lk = dict(lidar_kw or {})
        percep = SimLidarPerception(obstacles, walls, seed=seed + 2, lidar=LidarParams(rate=20.0),
                                    det=DetectorParams(**lk.get('det', {})), ball_in_scan=bool(lk.get('ball_in_scan', False)))
    else:
        percep = ObstaclePerception(obstacles, walls, seed=seed + 2, **scn.obstacle_sensing) if perception else None
    mstats = dict(times=[], failures=0, infeasible=0, soft_violations=0, slack_max=0.0, slack_tol=0.02, statuses={})
    instrument_mpc(pusher, mstats)
    ctrl_errors = 0

    rng = np.random.default_rng(seed)
    ball_prm = ball_prm or BallParams()
    sens = scn.sensing or {}
    cam_kw = dict(sens.get('cam', {}))
    if cam_prm is not None:
        cam_kw = {**cam_prm.__dict__, **cam_kw}
    cam = Camera(CameraParams(**cam_kw), seed=seed + 1)
    pose_noise = tuple(sens.get('pose_noise', (0.01, 0.005)))
    pose_latency = float(sens.get('pose_latency', 0.03))
    scoop_pts = make_scoop(scoop, apex_x=scoop_apex)       # the true scoop (default: measured SCOOP_APEX_X)
    foot_wall = footprint_points(scoop_pts)                  # 4 cm outline, as sim.run
    outline = car_outline(scoop_pts)                      # exact car outline for obstacle collisions
    x_b = rider_x(scoop_pts, ball_prm.radius)

    car = Car(tuple(start_pose(scn.car_pose, scn.ball_xy, scoop_apex, scoop)), car_prm or CarParams())
    ball_p, ball_v = np.array(scn.ball_xy, float), np.array(scn.ball_v, float)
    target = np.array(scn.target_xy, float)
    s_ball0 = float(bpath.to_frenet(ball_p)[0][0])
    D = (scn.target_s - s_ball0) % bpath.length

    static_obs = [o for o in obstacles if not o.dynamic]
    static_c = [(o.center(0.0), o.bound_radius) for o in static_obs]
    dyn_obs = [o for o in obstacles if o.dynamic]

    t = 0.0
    next_ctrl, next_cam, next_trace = 0.0, 0.0, 0.0
    det_queue, pose_hist = [], []
    disturb = sorted([tuple(d) for d in scn.disturb])
    events = []
    tr = {k: [] for k in ('t', 'car_x', 'car_y', 'car_yaw', 'car_v', 'steer', 'v_cmd', 'steer_cmd', 'ball_x', 'ball_y', 'ball_vx',
                          'ball_vy', 'touching', 'mode', 'est_err', 'ball_path_err', 'car_path_err', 'ball_car_dist',
                          'car_obs_clear', 'ball_obs_clear', 'v_des')}
    touching = False
    touch_time, first_touch, touch_run = 0.0, None, 0.0
    loss_events, recoveries, in_loss = 0, 0, False
    veh_obs, veh_wall, ball_obs, ball_obs_impacts, ball_wall = 0, 0, 0, 0, 0
    in_vobs, in_vwall, in_bobs, in_bwall = False, False, False, False
    impact_counted = False
    min_wall_clear, min_obs_clear, min_ball_obs = math.inf, math.inf, math.inf
    reached_t = None
    modes = {}
    v_prev_cmd, s_prev_cmd, eff_acc, eff_steer = 0.0, 0.0, 0.0, 0.0
    max_steer, max_acc, max_steer_rate, v_old, d_old = 0.0, 0.0, 0.0, 0.0, 0.0
    last_vc, last_sc = 0.0, 0.0
    cur_obs_clear, cur_ball_obs = math.inf, math.inf
    timed_out_wall = False
    n_steps = int(scn.t_max / dt)
    for k in range(n_steps):
        t = k * dt
        world.set_time(t)
        # ---------------- controller tick ----------------
        if t >= next_ctrl - 1e-9:
            next_ctrl += control_period
            tp = max(0.0, t - pose_latency)
            i = max(0, len(pose_hist) - int(round(pose_latency / dt)) - 1)
            _, x, y, yaw, vv = pose_hist[i] if pose_hist else (0, *car.pose, car.v)
            pm = (x + rng.normal(0, pose_noise[0]), y + rng.normal(0, pose_noise[0]), yaw + rng.normal(0, pose_noise[1]))
            if set_obs is not None and percep is not None:
                if perception == 'lidar':
                    ball_est = pusher.tracker.p if pusher.tracker.has else None
                    set_obs(percep.perceive(car.pose, t, ball_xy=ball_est, pose_est=pm, ball_true=(ball_p, ball_prm.radius)), t)
                else:
                    set_obs(percep.perceive(car.pose, t), t)
            try:
                vc, sc = pusher.update(t, pm, vv + rng.normal(0, 0.02), car.yaw_rate, t_pose=tp)
            except Exception as exc:                        # what ball_push_node does: publish zero, keep going
                ctrl_errors += 1
                vc, sc = 0.0, 0.0
                if not events or events[-1].get('kind') != 'controller_error' or t - events[-1]['t'] > 1.0:
                    events.append(dict(kind='controller_error', t=t, x=car.x, y=car.y, msg=repr(exc)[:120]))
            car.command(t, vc, sc)
            imp = getattr(pusher, 'kick_impulse', 0.0)
            if imp > 0:
                # E35 solenoid model: a flat plunger at the scoop apex hits the ball along the car's heading, if the ball is
                # seated in the scoop (within 4 cm of its pushed position, 5 cm of the centre line); +-5 % speed and
                # +-0.03 rad direction scatter (1 sigma) for the stroke
                pusher.kick_impulse = 0.0
                c, s_ = math.cos(car.yaw), math.sin(car.yaw)
                rel = ball_p - np.array([car.x, car.y])
                bx, by = rel[0] * c + rel[1] * s_, -rel[0] * s_ + rel[1] * c
                seated = abs(bx - x_b) < 0.04 and abs(by) < 0.05
                if seated:
                    hd = car.yaw + rng.normal(0, 0.03)
                    ball_v = ball_v + imp * (1.0 + rng.normal(0, 0.05)) * np.array([math.cos(hd), math.sin(hd)])
                events.append(dict(kind='solenoid' if seated else 'solenoid_miss', t=t, x=float(ball_p[0]),
                                   y=float(ball_p[1]), dv=float(imp)))
            if hook is not None:                                  # debugging: inspect the controller at every tick
                hook(t, pusher, car, ball_p.copy())
            eff_acc += ((vc - v_prev_cmd) / control_period) ** 2 * control_period
            eff_steer += ((sc - s_prev_cmd) / control_period) ** 2 * control_period
            v_prev_cmd, s_prev_cmd, last_vc, last_sc = vc, sc, vc, sc
            modes[pusher.mode] = modes.get(pusher.mode, 0.0) + control_period
            if wall_time_limit and time.perf_counter() - wall_t0 > wall_time_limit:
                timed_out_wall = True
                break
        # ---------------- camera ----------------
        if t >= next_cam - 1e-9:
            next_cam += 1.0 / cam.prm.rate
            z = cam.sense(car.pose, ball_p, ball_prm.radius, world)
            if z is not None:
                det_queue.append((t + cam.prm.latency, t, z))
        while det_queue and det_queue[0][0] <= t:
            _, t_img, z = det_queue.pop(0)
            pusher.observe(t_img, z)
        # ---------------- knocks ----------------
        while disturb and disturb[0][0] <= t:
            _, along, side = disturb.pop(0)
            _, _, n = bpath.at(bpath.to_frenet(ball_p)[0][0])
            tng = np.array([n[1], -n[0]])
            ball_v = ball_v + along * tng + side * n
            events.append(dict(kind='knock', t=t, x=float(ball_p[0]), y=float(ball_p[1])))
        # ---------------- physics ----------------
        car.step(t, dt)
        acc = (car.v - v_old) / dt
        max_acc = max(max_acc, abs(acc))
        max_steer = max(max_steer, abs(car.delta))
        max_steer_rate = max(max_steer_rate, abs(car.delta - d_old) / dt)
        v_old, d_old = car.v, car.delta
        pose = car.pose
        pose_hist.append((t, *pose, car.v))
        if len(pose_hist) > 400:
            pose_hist.pop(0)
        sw = car_to_world(pose, scoop_pts)
        ball_p, ball_v, touching = ball_step(ball_p, ball_v, dt, ball_prm, sw, car_velocity_field(pose, car.v, car.yaw_rate), walls)
        if len(obstacles):
            near = [o for o, (c, r) in zip(static_obs, static_c) if math.hypot(ball_p[0] - c[0], ball_p[1] - c[1]) < r + 0.06] + dyn_obs
            if near:
                ball_p, ball_v, b_touch, impact = ball_obstacle_contact(ball_p, ball_v, ball_prm, near, t)
                if b_touch and not in_bobs:
                    ball_obs += 1
                    impact_counted = False
                    events.append(dict(kind='ball_obstacle', t=t, x=float(ball_p[0]), y=float(ball_p[1]), impact=impact))
                if b_touch and impact > 0.1 and not impact_counted:    # one count per contact event, not per step
                    ball_obs_impacts += 1
                    impact_counted = True
                in_bobs = b_touch
            else:
                in_bobs = False
        # ---------------- metrics (every 5 steps = 100 Hz) ----------------
        if k % 5 == 0:
            clear = wall_clearance(walls, pose, foot_wall)
            min_wall_clear = min(min_wall_clear, clear)
            if clear < 0 and not in_vwall:
                veh_wall += 1
                events.append(dict(kind='car_wall', t=t, x=pose[0], y=pose[1]))
            in_vwall = clear < 0
            if len(obstacles):
                cur_obs_clear = exact_clearance(pose, outline, obstacles, t)
                min_obs_clear = min(min_obs_clear, cur_obs_clear)
                if cur_obs_clear < 0 and not in_vobs:
                    veh_obs += 1
                    events.append(dict(kind='car_obstacle', t=t, x=pose[0], y=pose[1]))
                in_vobs = cur_obs_clear < 0
                cur_ball_obs = float(obstacles.sdf(ball_p[0], ball_p[1], t)) - ball_prm.radius
                min_ball_obs = min(min_ball_obs, cur_ball_obs)
            wd = float(walls.dist(ball_p[0], ball_p[1]))
            if wd < ball_prm.radius + 0.003 and not in_bwall and math.hypot(*ball_v) > 0.05:
                ball_wall += 1
            in_bwall = wd < ball_prm.radius + 0.003
            if touching:
                touch_time += 5 * dt
                if first_touch is None:
                    first_touch = t
            touch_run = 0.0 if touching else touch_run + 5 * dt
            if first_touch is not None:
                if touch_run > 0.3 and not in_loss and reached_t is None:
                    in_loss = True
                    loss_events += 1
                    events.append(dict(kind='contact_lost', t=t, x=float(ball_p[0]), y=float(ball_p[1])))
                if touching and in_loss:
                    in_loss = False
                    recoveries += 1
            if reached_t is None and math.hypot(*(ball_p - target)) <= scn.target_radius:
                reached_t = t
                events.append(dict(kind='target_reached', t=t, x=float(ball_p[0]), y=float(ball_p[1])))
                if stop_on_reach:
                    break
        # ---------------- trace ----------------
        if t >= next_trace - 1e-9:
            next_trace += trace_dt
            path = pusher.path
            s_b, e_b, _, _, vref = path.project(ball_p)
            rider = car_to_world(pose, np.array([[x_b, 0.0]]))[0]
            _, e_c, _, _, _ = path.project(rider)
            cap = pusher.push_mpc.cfg.max_speed if getattr(pusher, 'push_mpc', None) is not None else cfg.max_speed
            vdes = getattr(pusher, 'info', {}).get('v_des', min(vref, cap))
            for key, val in (('t', t), ('car_x', pose[0]), ('car_y', pose[1]), ('car_yaw', pose[2]), ('car_v', car.v),
                             ('steer', car.delta), ('v_cmd', last_vc), ('steer_cmd', last_sc), ('ball_x', ball_p[0]),
                             ('ball_y', ball_p[1]), ('ball_vx', ball_v[0]), ('ball_vy', ball_v[1]), ('touching', float(touching)),
                             ('mode', MODES.index(pusher.mode) if pusher.mode in MODES else -1),
                             ('est_err', float(np.hypot(*(pusher.tracker.p - ball_p))) if pusher.tracker.has else -1.0),
                             ('ball_path_err', e_b), ('car_path_err', e_c), ('ball_car_dist', float(np.hypot(*(ball_p - rider)))),
                             ('car_obs_clear', cur_obs_clear), ('ball_obs_clear', cur_ball_obs), ('v_des', vdes)):
                tr[key].append(float(val))
    t_end = t
    tr = {k: np.asarray(v) for k, v in tr.items()}
    tr['events'] = events

    push = tr['mode'] == MODES.index('PUSH')
    pre = np.ones(len(tr['t']), bool)
    if len(tr['t']):
        s_tr, _ = bpath.to_frenet(np.column_stack([tr['ball_x'], tr['ball_y']]))
        togo = (scn.target_s - s_tr) % bpath.length
        pre = togo > 2.0                                     # exclude the final stopping stretch from speed tracking
        bdev = np.abs(bpath.to_frenet(np.column_stack([tr['ball_x'], tr['ball_y']]))[1])
    else:
        bdev = np.zeros(0)
    sp_ball = np.hypot(tr['ball_vx'], tr['ball_vy'])
    held = push & (tr['touching'] > 0)

    def stat(a, f):
        return float(f(a)) if len(a) else float('nan')

    s_end = float(bpath.to_frenet(ball_p)[0][0])
    prog = ((s_end - s_ball0) % bpath.length) / D if D > 0 else 1.0
    if prog > 1.5:                                            # wrapped backwards
        prog -= bpath.length / D
    times = np.array(mstats['times']) * 1000.0
    reached = reached_t is not None
    collided = veh_obs + veh_wall > 0
    success = reached and not collided
    if success:
        failure = 'success'
    elif collided:
        failure = 'vehicle_collision'
    elif timed_out_wall:
        failure = 'wall_time_limit'
    elif tr['mode'].size and tr['mode'][-1] in (MODES.index('SEARCH'), MODES.index('CHASE'), MODES.index('APPROACH')):
        failure = 'ball_lost'
    elif tr['mode'].size and tr['mode'][-1] == MODES.index('BLOCKED'):
        failure = 'blocked_stop'
    else:
        failure = 'stalled'
    m = dict(
        scenario=scn.name, level=scn.level, family=scn.family, seed=scn.seed, feasible=scn.feasible,
        success=success, reached=reached, failure=failure,
        time_to_target=reached_t if reached else float('nan'), t_end=t_end, progress=float(np.clip(prog, -1.0, 1.0)),
        contact_pct=touch_time / max(t_end, 1e-9),
        contact_pct_after_first=(touch_time / max(t_end - first_touch, 1e-9)) if first_touch is not None else 0.0,
        push_held_pct=float(held.sum() / max(push.sum(), 1)),
        lost_contact_events=loss_events, recoveries=recoveries,
        ball_car_dist_mean=stat(tr['ball_car_dist'], np.mean), ball_car_dist_p95=stat(tr['ball_car_dist'], lambda a: np.percentile(a, 95)),
        ball_car_dist_max=stat(tr['ball_car_dist'], np.max),
        ball_track_err_rms=stat(tr['ball_path_err'][push], lambda a: np.sqrt(np.mean(a ** 2))),
        ball_track_err_max=stat(np.abs(tr['ball_path_err'][push]), np.max),
        ball_base_dev_max=stat(bdev, np.max),
        ball_speed_err_rms=stat((sp_ball - tr['v_des'])[push & pre], lambda a: np.sqrt(np.mean(a ** 2))),
        car_track_err_rms=stat(tr['car_path_err'][push], lambda a: np.sqrt(np.mean(a ** 2))),
        veh_obs_collisions=veh_obs, veh_wall_collisions=veh_wall, ball_obs_contacts=ball_obs, ball_obs_impacts=ball_obs_impacts,
        ball_wall_hits=ball_wall,
        min_wall_clearance=min_wall_clear, min_obs_clearance=min_obs_clear, min_ball_obs_clearance=min_ball_obs,
        effort_accel=eff_acc, effort_steer_rate=eff_steer, max_abs_steer=max_steer, max_abs_accel=max_acc,
        max_steer_rate=max_steer_rate,
        mpc_solves=len(times), mpc_ms_mean=stat(times, np.mean), mpc_ms_p95=stat(times, lambda a: np.percentile(a, 95)),
        mpc_ms_max=stat(times, np.max), mpc_failures=mstats['failures'], mpc_infeasible=mstats['infeasible'],
        mpc_soft_violations=mstats['soft_violations'], mpc_slack_max=mstats['slack_max'], controller_errors=ctrl_errors,
        mpc_fail_status=mstats['statuses'], safety_events=getattr(pusher, 'safety_events', 0),
        kicks=getattr(pusher, 'kick_count', 0), phantom_events=getattr(pusher, 'phantom_events', 0),
        kick_evals=sum(1 for r in (getattr(pusher, 'kick_log', []) or []) if 'corner' in r),
        kick_plans=sum(1 for r in (getattr(pusher, 'kick_log', []) or []) if 's_release' in r),
        kick_saving_max=max([r['saving'] for r in (getattr(pusher, 'kick_log', []) or []) if r.get('saving') is not None],
                            default=None),
        ball_wall_rejected=getattr(pusher, 'wall_rejected', 0),
        modes={k: round(v, 2) for k, v in modes.items()}, wall_time=time.perf_counter() - wall_t0, init_time=init_time,
    )
    for k, v in list(m.items()):
        if isinstance(v, float) and math.isinf(v):
            m[k] = None                                       # JSON-friendly ("no obstacle in the scenario")
    return m, tr
