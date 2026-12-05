"""Kicked-ball prediction for the hybrid dribble / kick controller (HYBRID_KICK_DESIGN.md).

A released ball rolls free: the same rolling, wall-bounce and obstacle-contact model as the simulator (physics.ball_step
without a scoop, obstacles.ball_obstacle_contact).  predict_roll() returns where and when it comes to rest, whether it
passes through the target circle, what it hits on the way, and a few risk features; predict_robust() repeats that over
perturbed release conditions (speed, heading, rolling deceleration), because the kick physics is assumed, not measured.
"""
import math
from dataclasses import replace

import numpy as np

from .obstacles import ball_obstacle_contact
from .physics import BallParams, ball_step


def predict_roll(p0, v0, walls=None, obstacles=(), prm=None, t0=0.0, dt=0.01, t_max=20.0, target=None, path=None):
    """p0, v0: ball position / velocity at release (world).  walls: wall field with dist/grad (map), or None.
    obstacles: Obstacle list (moving ones at their predicted positions).  target: (xy, radius) or None.
    path: PathRef/BasePath with project(xy) -> (s, e, ...) for the rest point's lateral offset, or None.
    Returns dict(traj (K, 2), t_rest, rest, wall_hits, obstacle_hits, max_impact, t_target, min_wall_dist, rest_e)."""
    prm = prm or BallParams()
    p, v = np.array(p0, float), np.array(v0, float)
    traj = [p.copy()]
    t, wall_hits, obs_hits, max_impact, t_target = 0.0, 0, 0, 0.0, None
    min_wall = math.inf
    in_wall = in_obs = False
    n = int(t_max / dt)
    for _ in range(n):
        v_before = v.copy()
        p, v, _ = ball_step(p, v, dt, prm, None, None, walls)
        if walls is not None:
            w = float(walls.dist(p[0], p[1]))
            min_wall = min(min_wall, w)
            hit = w < prm.radius + 0.002 and float(np.dot(v - v_before, v - v_before)) > 1e-6
            if hit and not in_wall:
                wall_hits += 1
                max_impact = max(max_impact, float(np.linalg.norm(v - v_before)))
            in_wall = hit
        if obstacles:
            p, v, touching, impact = ball_obstacle_contact(p, v, prm, obstacles, t0 + t + dt)
            if touching and not in_obs:
                obs_hits += 1
            in_obs = touching
            max_impact = max(max_impact, impact)
        t += dt
        traj.append(p.copy())
        if target is not None and t_target is None and math.hypot(*(p - np.asarray(target[0]))) <= target[1]:
            t_target = t
        if not v.any():
            break
    out = dict(traj=np.array(traj), t_rest=t, rest=p, wall_hits=wall_hits, obstacle_hits=obs_hits, max_impact=max_impact,
               t_target=t_target, min_wall_dist=min_wall, rest_in_target=False, rest_e=float('nan'))
    if target is not None:
        out['rest_in_target'] = bool(math.hypot(*(p - np.asarray(target[0]))) <= target[1])
    if path is not None:
        out['rest_e'] = float(path.project(p)[1])
    return out


def predict_robust(p0, speed, heading, walls=None, obstacles=(), prm=None, speed_tol=0.10, heading_tol=0.05, decel_tol=0.20,
                   **kw):
    """Nominal prediction plus the corners of (release speed +-speed_tol, heading +-heading_tol rad, roll_decel
    +-decel_tol).  Returns (nominal, list of perturbed predictions)."""
    prm = prm or BallParams()

    def run(sp, hd, rd):
        return predict_roll(p0, (sp * math.cos(hd), sp * math.sin(hd)), walls, obstacles, replace(prm, roll_decel=rd), **kw)

    nominal = run(speed, heading, prm.roll_decel)
    perturbed = [run(speed * (1 + a), heading + b, prm.roll_decel * (1 + c))
                 for a in (-speed_tol, speed_tol) for b in (-heading_tol, heading_tol) for c in (-decel_tol, decel_tol)]
    return nominal, perturbed


def roll_distance(speed, roll_decel):
    """Free-roll distance on a flat floor without contacts [m]."""
    return speed * speed / (2.0 * roll_decel)


# ---------------------------------------------------------------------------------------------------------------------
# Kick decision: J = min(J_dribble, J_kick), both as the time to bring the ball to a common point on the path
# ---------------------------------------------------------------------------------------------------------------------
def travel_time(path, s_from, s_to, v0, profile, accel, ds=0.1, return_v=False):
    """Time to go from s_from to s_to (forward, along the loop) starting at speed v0, following the speed profile
    (array over path.s: v_ref = ball held, v_free = car only) with forward acceleration `accel`.  The profile already
    contains the braking before corners."""
    d = (s_to - s_from) % path.length
    if d <= 1e-6:
        return (0.0, v0) if return_v else 0.0
    n = max(1, int(math.ceil(d / ds)))
    h = d / n
    s = s_from + h * (np.arange(n) + 0.5)
    vp = np.interp(s % path.length, path.s, profile, period=path.length)
    t, v = 0.0, max(v0, 0.05)
    for k in range(n):
        v_next = min(vp[k], math.sqrt(v * v + 2.0 * accel * h))
        v_next = max(v_next, 0.05)
        t += 2.0 * h / (v + v_next)
        v = v_next
    return (t, v) if return_v else t


def _progress(path, s0, s):
    """Signed forward progress from s0 to s along the loop (-L/2 .. L/2)."""
    d = (s - s0) % path.length
    return d - path.length if d > path.length / 2 else d


def kick_decision(path, ball_p, ball_v, car_s, car_v, walls=None, obstacles=(), prm=None, e_walls=(0.45, 0.85),
                  target=None, target_s=None, accel=1.0, reacquire_overhead=0.5, stage_dist=0.6, min_gain_dist=1.5,
                  wall_min=0.10, beyond=2.0, t0=0.0, margin=0.5, release_loss=0.4, t_catch_min=1.0, heading_tol=0.0,
                  pos_tol=0.0):
    """Should the ball be released now?

    path: PathRef of the current (planned) ball path, with v_ref (ball-held profile) and v_free (car-only profile).
    ball_p, ball_v: ball position / velocity if released now (world).  car_s, car_v: car progress on the path and speed.
    Returns dict(kick, J_dribble, J_kick, reason, preds) - J are times to bring the ball to s_cmp = rest point + `beyond`
    (or into the target if the predicted roll ends in it).  The worst case over `e_walls` is used.

    Re-acquisition model: after the release (the car slows by `release_loss` to let the ball go) the car follows the path
    with its car-only profile (v_free) and re-catches the ball - rolling or at rest - when it has caught up with it, but
    not before `t_catch_min`; then `reacquire_overhead` for the final alignment and touch, then dribbling (v_ref) from the
    ball's speed at that moment.  kick = eligible and J_kick + margin < J_dribble."""
    prm = prm or BallParams()
    s_b = float(path.project(np.asarray(ball_p, float))[0])
    preds, worst = [], None
    sp, hd = float(np.hypot(*ball_v)), math.atan2(ball_v[1], ball_v[0])
    headings = (0.0,) if heading_tol <= 0 else (-heading_tol, 0.0, heading_tol)   # robust to the release direction
    shifts = (0.0,) if pos_tol <= 0 else (-pos_tol, 0.0, pos_tol)                  # ... and to where it happens
    for ew, dh, ds in [(ew, dh, ds) for ew in e_walls for dh in headings for ds in shifts]:
        vv = (sp * math.cos(hd + dh), sp * math.sin(hd + dh))
        p0 = np.asarray(ball_p, float) + ds * np.array([math.cos(hd), math.sin(hd)])
        r = predict_roll(p0, vv, walls, obstacles, replace(prm, e_wall=ew), t0=t0, target=target, dt=0.01, t_max=15.0)
        s_traj = np.array([path.project(q)[0] for q in r['traj'][::10]] + [path.project(r['rest'])[0]])
        prog = np.array([_progress(path, s_b, s) for s in s_traj])
        r['gain'] = float(prog[-1])
        r['backwards'] = bool(np.max(prog) - prog[-1] > 0.5 or np.min(prog) < -0.3)
        r['rest_wall'] = float(walls.dist(*r['rest'])) if walls is not None else math.inf
        preds.append(r)
        if worst is None or r['gain'] < worst['gain']:
            worst = r
    out = dict(kick=False, J_dribble=math.nan, J_kick=math.nan, reason='', preds=preds)
    for r in preds:
        if r['obstacle_hits']:
            out['reason'] = 'ball would hit an obstacle'
            return out
        if r['backwards']:
            out['reason'] = 'ball would roll back'
            return out
        if r['rest_wall'] < prm.radius + wall_min:
            out['reason'] = 'ball would stop against a wall'
            return out
    if worst['gain'] < min_gain_dist:
        out['reason'] = 'gain %.1f m too small' % worst['gain']
        return out
    s_rest = (s_b + worst['gain']) % path.length
    finishes = target is not None and all(r['rest_in_target'] for r in preds)
    if target_s is not None and not finishes:
        d_target = _progress(path, s_b, target_s)
        if 0 < d_target < worst['gain'] + beyond:
            out['reason'] = 'would roll past the target'
            return out
    if finishes:
        s_cmp = target_s if target_s is not None else s_rest
        J_kick = max(r['t_rest'] for r in preds)
    else:
        s_cmp = (s_rest + beyond) % path.length
        J_kick = max(_catch_time(path, r, s_b, car_s, car_v, s_cmp, accel, reacquire_overhead, stage_dist, release_loss,
                                 t_catch_min) for r in preds)
    J_dribble = travel_time(path, s_b, s_cmp, car_v, path.v_ref, accel)
    out.update(J_dribble=J_dribble, J_kick=J_kick, s_cmp=s_cmp, finishes=finishes, gain=worst['gain'])
    out['kick'] = bool(J_kick + margin < J_dribble)
    out['reason'] = 'ok' if out['kick'] else 'dribbling is faster'
    return out


def _catch_time(path, r, s_b, car_s, car_v, s_cmp, accel, overhead, stage_dist, release_loss, t_catch_min, dt=0.05):
    """Time from the release until the ball is back in the scoop and pushed on to s_cmp (see kick_decision)."""
    traj, dt_traj = r['traj'], 0.01
    t_rest = r['t_rest']
    v, s_car, t = max(car_v - release_loss, 0.1), 0.0, 0.0       # car progress relative to car_s
    gap0 = _progress(path, car_s, s_b)                             # ball ahead of the car's path position
    L = path.length
    while t < 30.0:
        t += dt
        vp = float(np.interp((car_s + s_car) % L, path.s, path.v_free, period=L))
        v = min(vp, v + accel * dt) if v < vp else vp
        s_car += v * dt
        k = min(len(traj) - 1, int(round(t / dt_traj)))
        prog_ball = gap0 + _progress(path, s_b, float(path.project(traj[k])[0]))
        if s_car + stage_dist > prog_ball:                         # the car cannot pass the ball: it waits behind it
            s_car = prog_ball - stage_dist
            v = min(v, max(prog_ball - s_car, 0.0) / dt)
        if t < t_catch_min or s_car + stage_dist < prog_ball - 0.05:
            continue
        # caught up: take the ball back only once it has slowed to the dribbling speed there (letting a faster ball roll
        # on is free progress), or when it has stopped
        v_ball = 0.0 if t >= t_rest else float(np.linalg.norm(traj[min(k + 1, len(traj) - 1)] - traj[k]) / dt_traj)
        s_catch = (s_b + prog_ball - gap0) % L
        v_ref_here = float(np.interp(s_catch, path.s, path.v_ref, period=L))
        if v_ball <= v_ref_here + 0.15 or t >= t_rest:
            return t + overhead + travel_time(path, s_catch, s_cmp, v_ball, path.v_ref, accel)
    return math.inf


def _runup(path, s_from, s_release, v_from, accel, max_speed=None, ds=0.1):
    """Time and speed at s_release when the ball stays held until there: the ball-hold limits (steady-turn yaw rate,
    braking within the budget) apply to every curve BEFORE the release, the braking for what comes after does not."""
    d = (s_release - s_from) % path.length
    if d <= 1e-6:
        return 0.0, v_from
    n = max(1, int(math.ceil(d / ds)))
    h = d / n
    s = (s_from + h * np.arange(n + 1)) % path.length
    kap = np.interp(s, path.s, path.kappa, period=path.length)
    kr = np.abs(path.rear_curvature(kap))
    mu = path.budget()
    vmax = np.minimum(np.interp(s, path.s, path.v_free, period=path.length),
                      np.sqrt(mu / path.x_b) / np.maximum(kr, 1e-6))
    if max_speed is not None:
        vmax = np.minimum(vmax, max_speed)
    v = vmax.copy()
    for i in range(n - 1, -1, -1):                                  # braking with the ball held, up to the release
        v[i] = min(v[i], math.sqrt((v[i + 1] ** 2 + 2 * h * mu) / (1 + 2 * h * kr[i] ** 2 * path.x_b)))
    v[0] = min(v[0], max(v_from, 0.05)) if v_from < v[0] else v[0]
    t = 0.0
    for i in range(n):                                              # forward: acceleration
        v[i + 1] = min(v[i + 1], math.sqrt(v[i] ** 2 + 2 * accel * h))
        t += 2 * h / max(v[i] + v[i + 1], 1e-3)
    return t, float(v[-1])


def plan_release(path, s_from, v_from, s_release, walls=None, obstacles=(), prm=None, e_walls=(0.45, 0.85), accel=1.0,
                 max_speed=None, margin=0.5, solenoid_dv=0.0, **kw):
    """Planned kick: from the decision point (s_from, speed v_from, ball held) the car dribbles WITHOUT the ball-hold
    braking up to s_release (it only accelerates, up to max_speed / its car-only profile), releases the ball there along
    the path heading, then follows and re-catches it (kick_decision's model).  Compared with dribbling from s_from under
    the ball-hold profile.  Returns kick_decision's dict plus t_to_release, v_release, J_dribble_total, J_kick_total.

    solenoid_dv > 0 (E35, a solenoid kicker; simulation model): no run-up - the car dribbles under the ball-held profile
    to s_release and the plunger adds dv (the best of 1/4 .. 4/4 of solenoid_dv: a variable pulse) to the ball; the car
    does not brake to let it go (release_loss 0).  v_release is then the CAR speed and 'dv' the kick."""
    if solenoid_dv > 0:
        t_r, v_c = travel_time(path, s_from, s_release, v_from, path.v_ref, accel, return_v=True)
        xy, yaw = path.at(s_release)[:2]
        best = None
        for f in (0.25, 0.5, 0.75, 1.0):
            vb = v_c + f * solenoid_dv
            d = kick_decision(path, xy, (vb * math.cos(yaw), vb * math.sin(yaw)), (s_release - 0.5) % path.length, v_c,
                              walls=walls, obstacles=obstacles, prm=prm, e_walls=e_walls, accel=accel, margin=0.0,
                              release_loss=0.0, **kw)
            d.update(t_to_release=t_r, v_release=v_c, dv=f * solenoid_dv)
            if not math.isfinite(d['J_kick']):
                d['kick'] = False
                if best is None:
                    best = d
                continue
            d['J_kick_total'] = t_r + d['J_kick']
            d['J_dribble_total'] = travel_time(path, s_from, d['s_cmp'], v_from, path.v_ref, accel)
            d['kick'] = bool(d['J_kick_total'] + margin < d['J_dribble_total'])
            d['reason'] = 'ok' if d['kick'] else 'dribbling is faster'
            if best is None or 'J_kick_total' not in best or \
                    d['J_dribble_total'] - d['J_kick_total'] > best['J_dribble_total'] - best['J_kick_total']:
                best = d
        return best
    t_r, v_r = _runup(path, s_from, s_release, v_from, accel, max_speed)
    xy, yaw = path.at(s_release)[:2]
    d = kick_decision(path, xy, (v_r * math.cos(yaw), v_r * math.sin(yaw)), (s_release - 0.5) % path.length, v_r,
                      walls=walls, obstacles=obstacles, prm=prm, e_walls=e_walls, accel=accel, margin=0.0, **kw)
    d.update(t_to_release=t_r, v_release=v_r)
    if not math.isfinite(d['J_kick']):
        d['kick'] = False
        return d
    d['J_kick_total'] = t_r + d['J_kick']
    d['J_dribble_total'] = travel_time(path, s_from, d['s_cmp'], v_from, path.v_ref, accel)
    d['kick'] = bool(d['J_kick_total'] + margin < d['J_dribble_total'])
    d['reason'] = 'ok' if d['kick'] else 'dribbling is faster'
    return d
