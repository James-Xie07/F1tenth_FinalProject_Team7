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


def predict_roll_batch(p0, v0, walls=None, obstacles=(), prm=None, e_wall=None, roll_decel=None, t0=0.0, dt=0.01,
                       t_max=20.0, target=None, path=None):
    """predict_roll for K released balls at once (E46): p0, v0 (K, 2); e_wall / roll_decel: per-ball arrays (default
    prm's).  The wall model is physics.ball_step's, vectorised (same operations, same results); obstacles, which are
    rare on a kick, are resolved ball by ball with ball_obstacle_contact.  Returns a list of predict_roll dicts."""
    prm = prm or BallParams()
    P, V = np.array(p0, float).reshape(-1, 2), np.array(v0, float).reshape(-1, 2)
    K = len(P)
    ew = np.full(K, prm.e_wall) if e_wall is None else np.broadcast_to(np.asarray(e_wall, float), (K,)).copy()
    rd = np.full(K, prm.roll_decel) if roll_decel is None else np.broadcast_to(np.asarray(roll_decel, float), (K,)).copy()
    trajs = [[P[k].copy()] for k in range(K)]
    alive = np.ones(K, bool)
    t_rest = np.zeros(K)
    wall_hits, obs_hits = np.zeros(K, int), np.zeros(K, int)
    max_impact, min_wall = np.zeros(K), np.full(K, math.inf)
    in_wall, in_obs = np.zeros(K, bool), np.zeros(K, bool)
    t_target = [None] * K
    r = prm.radius
    tgt = None if target is None else (np.asarray(target[0], float), float(target[1]))
    t = 0.0
    for _ in range(int(t_max / dt)):
        idx = np.flatnonzero(alive)
        if not len(idx):
            break
        p, v = P[idx], V[idx]
        v_before = v.copy()
        sp = np.hypot(v[:, 0], v[:, 1])
        moving = sp > prm.stop_speed
        dec = np.minimum(rd[idx] * dt, sp)
        v = np.where(moving[:, None], v * (1.0 - dec / np.maximum(sp, 1e-12))[:, None], 0.0)
        p = p + v * dt
        if walls is not None:
            w = walls.dist(p[:, 0], p[:, 1])
            inside = w < r
            if inside.any():
                j = np.flatnonzero(inside)
                gx, gy = walls.grad(p[j, 0], p[j, 1])
                g = np.hypot(gx, gy)
                ok = g > 1e-6
                j, gx, gy, g = j[ok], gx[ok], gy[ok], g[ok]
                n = np.column_stack([gx / g, gy / g])
                p[j] = p[j] + n * (r - w[j])[:, None]
                vn = np.sum(v[j] * n, axis=1)
                neg = vn < 0.0
                j, n, vn = j[neg], n[neg], vn[neg]
                impact = -vn > prm.e_speed
                e = np.where(impact, ew[idx[j]], 0.0)
                v[j] = v[j] - ((1.0 + e) * vn)[:, None] * n
                if prm.wall_tangential != 1.0 and impact.any():
                    q = j[impact]
                    nq = n[impact]
                    vt = v[q] - np.sum(v[q] * nq, axis=1)[:, None] * nq
                    v[q] = v[q] - (1.0 - prm.wall_tangential) * vt
            w2 = walls.dist(p[:, 0], p[:, 1])
            min_wall[idx] = np.minimum(min_wall[idx], w2)
            dv = v - v_before
            hit = (w2 < r + 0.002) & (np.sum(dv * dv, axis=1) > 1e-6)
            new = hit & ~in_wall[idx]
            wall_hits[idx[new]] += 1
            if new.any():
                max_impact[idx[new]] = np.maximum(max_impact[idx[new]], np.hypot(dv[new, 0], dv[new, 1]))
            in_wall[idx] = hit
        if obstacles:
            for m, k in enumerate(idx):
                pk, vk, touching, imp = ball_obstacle_contact(p[m], v[m], prm, obstacles, t0 + t + dt)
                p[m], v[m] = pk, vk
                if touching and not in_obs[k]:
                    obs_hits[k] += 1
                in_obs[k] = touching
                max_impact[k] = max(max_impact[k], imp)
        t += dt
        P[idx], V[idx] = p, v
        for m, k in enumerate(idx):
            trajs[k].append(p[m].copy())
        if tgt is not None:
            dd = np.hypot(*(p - tgt[0]).T)
            for m, k in enumerate(idx):
                if t_target[k] is None and dd[m] <= tgt[1]:
                    t_target[k] = t
        stopped = ~np.any(v != 0.0, axis=1)
        t_rest[idx] = t
        alive[idx[stopped]] = False
    out = []
    for k in range(K):
        o = dict(traj=np.array(trajs[k]), t_rest=float(t_rest[k]), rest=P[k].copy(), wall_hits=int(wall_hits[k]),
                 obstacle_hits=int(obs_hits[k]), max_impact=float(max_impact[k]), t_target=t_target[k],
                 min_wall_dist=float(min_wall[k]), rest_in_target=False, rest_e=float('nan'))
        if tgt is not None:
            o['rest_in_target'] = bool(math.hypot(*(P[k] - tgt[0])) <= tgt[1])
        if path is not None:
            o['rest_e'] = float(path.project(P[k])[1])
        out.append(o)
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
                  pos_tol=0.0, lat_tol=0.0, catch_wall=0.0, catch_angle=0.4, catch_e=0.6, fail_cost=0.0, min_success=1.0,
                  no_bounce=False, catch_clear=0.0, curve_kappa=0.125):
    """Should the ball be released now?

    path: PathRef of the current (planned) ball path, with v_ref (ball-held profile) and v_free (car-only profile).
    ball_p, ball_v: ball position / velocity if released now (world).  car_s, car_v: car progress on the path and speed.
    Returns dict(kick, J_dribble, J_kick, reason, preds) - J are times to bring the ball to s_cmp = rest point + `beyond`
    (or into the target if the predicted roll ends in it).  The worst case over `e_walls` is used.

    Re-acquisition model: after the release (the car slows by `release_loss` to let the ball go) the car follows the path
    with its car-only profile (v_free) and re-catches the ball - rolling or at rest - when it has caught up with it, but
    not before `t_catch_min`; then `reacquire_overhead` for the final alignment and touch, then dribbling (v_ref) from the
    ball's speed at that moment.  kick = eligible and J_kick + margin < J_dribble.

    catch_wall > 0 (E46): eligibility is judged where the ball is CAUGHT, not where it would come to rest if nobody caught
    it: up to the catch it must not roll back, and at the catch it must be at least catch_wall from a wall (the car has to
    get in behind it).  Without it a rolling ball the car takes back after 3 s was refused because, uncaught, it would
    have stopped by a wall 20 s later; the rest point of a 40-60 m multi-bounce roll is close to random.  A rolling ball
    is catchable only while it moves along the path (heading within catch_angle of the path's) no more than catch_e off
    it and catch_wall clear of the walls: a ball zig-zagging across a corner at 2 m/s is not (Sepang, E46); the car waits
    behind it until it is."""
    prm = prm or BallParams()
    s_b = float(path.project(np.asarray(ball_p, float))[0])
    preds, worst = [], None
    sp, hd = float(np.hypot(*ball_v)), math.atan2(ball_v[1], ball_v[0])
    headings = (0.0,) if heading_tol <= 0 else (-heading_tol, 0.0, heading_tol)   # robust to the release direction
    shifts = (0.0,) if pos_tol <= 0 else (-pos_tol, 0.0, pos_tol)                  # ... and to where it happens
    lats = (0.0,) if lat_tol <= 0 else (-lat_tol, 0.0, lat_tol)                    # ... and to the ball's offset in the scoop (E46)
    combos = [(ew, dh, ds, dl) for ew in e_walls for dh in headings for ds in shifts for dl in lats]
    u_h, n_h = np.array([math.cos(hd), math.sin(hd)]), np.array([-math.sin(hd), math.cos(hd)])
    P0 = [np.asarray(ball_p, float) + ds * u_h + dl * n_h for _, _, ds, dl in combos]
    V0 = [(sp * math.cos(hd + dh), sp * math.sin(hd + dh)) for _, dh, _, _ in combos]
    rolls = predict_roll_batch(P0, V0, walls, obstacles, prm, e_wall=[c[0] for c in combos], t0=t0, target=target, dt=0.01,
                               t_max=15.0)
    for r in rolls:
        s_traj = np.array([path.project(q)[0] for q in r['traj'][::10]] + [path.project(r['rest'])[0]])
        prog = np.array([_progress(path, s_b, s) for s in s_traj])
        r['gain'] = float(prog[-1])
        r['backwards'] = bool(np.max(prog) - prog[-1] > 0.5 or np.min(prog) < -0.3)
        r['rest_wall'] = float(walls.dist(*r['rest'])) if walls is not None else math.inf
        preds.append(r)
        if worst is None or r['gain'] < worst['gain']:
            worst = r
    out = dict(kick=False, J_dribble=math.nan, J_kick=math.nan, reason='', preds=preds)
    if catch_wall > 0:
        return _decide_at_catch(out, path, preds, s_b, car_s, car_v, walls, prm, target, target_s, accel,
                                reacquire_overhead, stage_dist, min_gain_dist, beyond, margin, release_loss, t_catch_min,
                                catch_wall, catch_angle, catch_e, fail_cost, min_success, no_bounce, catch_clear,
                                curve_kappa)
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


def _decide_at_catch(out, path, preds, s_b, car_s, car_v, walls, prm, target, target_s, accel, overhead, stage_dist,
                     min_gain_dist, beyond, margin, release_loss, t_catch_min, catch_wall, catch_angle=0.4, catch_e=0.6,
                     fail_cost=0.0, min_success=1.0, no_bounce=False, catch_clear=0.0, curve_kappa=0.125):
    """kick_decision with catch_wall > 0: every prediction is judged at its catch (see kick_decision).

    fail_cost = 0: every prediction must be caught (hard veto) and J_kick is the worst case.  fail_cost > 0 (E46): the
    predictions are samples of the release; one that is not caught costs dribbling time + fail_cost (the measured price of
    finding a lost ball again), J_kick is the mean, and at least min_success of them must be caught."""
    L = path.length
    catches, fails = [], []
    for r in preds:
        if r['obstacle_hits']:
            out['reason'] = 'ball would hit an obstacle'                  # always a hard veto
            return out
        c = _catch(path, r, s_b, car_s, car_v, accel, stage_dist, release_loss, t_catch_min, walls=walls,
                   catch_wall=catch_wall, catch_angle=catch_angle, catch_e=catch_e, catch_clear=catch_clear,
                   curve_kappa=curve_kappa)
        why = None
        if c is None:
            why = 'not catchable'
        else:
            t_c, k, prog_c, v_c = c
            traj = r['traj'][:k + 1]
            prog = np.array([_progress(path, s_b, float(path.project(q)[0])) for q in traj[::10]] + [prog_c])
            if np.max(prog) - prog[-1] > 0.5 or np.min(prog) < -0.3:
                why = 'ball would roll back'
            elif walls is not None and float(walls.dist(*traj[-1])) < catch_wall:
                why = 'caught against a wall'
            elif no_bounce and walls is not None and float(np.min(walls.dist(traj[:, 0], traj[:, 1]))) < prm.radius + 0.01:
                why = 'bounces before the catch'          # E46: a wall bounce makes the free ball's course chaotic
        r['catch'] = None if why else c
        if why:
            if fail_cost <= 0:
                out['reason'] = why
                return out
            fails.append(why)
        else:
            catches.append((t_c, prog_c, v_c))
    n = len(preds)
    out['success'] = len(catches) / max(n, 1)
    if not catches or len(catches) < min_success * n - 1e-9:
        out['reason'] = '%s (%d of %d caught)' % (fails[0] if fails else 'not catchable', len(catches), n)
        return out
    gain = min(c[1] for c in catches)
    if gain < min_gain_dist:
        out['reason'] = 'gain %.1f m too small' % gain
        return out
    s_cmp = (s_b + max(c[1] for c in catches) + beyond) % L
    if target_s is not None:
        d_target = _progress(path, s_b, target_s)
        if 0 < d_target < max(c[1] for c in catches) + beyond:
            out['reason'] = 'would roll past the target'
            return out
    J_dribble = travel_time(path, s_b, s_cmp, car_v, path.v_ref, accel)
    Js = [t_c + overhead + travel_time(path, (s_b + p_c) % L, s_cmp, v_c, path.v_ref, accel) for t_c, p_c, v_c in catches]
    if fail_cost > 0:
        J_kick = (sum(Js) + len(fails) * (J_dribble + fail_cost)) / n
    else:
        J_kick = max(Js)
    out.update(J_dribble=J_dribble, J_kick=J_kick, s_cmp=s_cmp, finishes=False, gain=gain,
               t_catch=max(c[0] for c in catches), J_kick_worst_caught=max(Js))
    out['kick'] = bool(J_kick + margin < J_dribble)
    out['reason'] = 'ok' if out['kick'] else 'dribbling is faster'
    return out


def _catch(path, r, s_b, car_s, car_v, accel, stage_dist, release_loss, t_catch_min, dt=0.05, walls=None, catch_wall=0.0,
           catch_angle=None, catch_e=None, catch_clear=0.0, curve_kappa=0.125):
    """The car's chase after the release (kick_decision's model): (t, trajectory index, ball progress from s_b, ball speed)
    at the catch, or None within 30 s.  With catch_angle / catch_e / catch_wall the ball must also be catchable from
    behind there (moving along the path, near it, clear of the walls); a ball at rest that is not is never caught.
    catch_clear > 0 (E46): the ball must be taken back at least this far before the next curve (|kappa| > curve_kappa) of
    the path: re-seated at the corner entry, a ball still a little faster than the held-ball profile runs out of the
    scoop in the corner (the scoop cannot slow it); one that reaches that point uncaught is a failed sample."""
    traj, dt_traj = r['traj'], 0.01
    t_rest = r['t_rest']
    v, s_car, t = max(car_v - release_loss, 0.1), 0.0, 0.0
    gap0 = _progress(path, car_s, s_b)
    L = path.length
    while t < 30.0:
        t += dt
        vp = float(np.interp((car_s + s_car) % L, path.s, path.v_free, period=L))
        v = min(vp, v + accel * dt) if v < vp else vp
        s_car += v * dt
        k = min(len(traj) - 1, int(round(t / dt_traj)))
        pj = path.project(traj[k])
        prog_ball = gap0 + _progress(path, s_b, float(pj[0]))
        if s_car + stage_dist > prog_ball:
            s_car = prog_ball - stage_dist
            v = min(v, max(prog_ball - s_car, 0.0) / dt)
        if t < t_catch_min or s_car + stage_dist < prog_ball - 0.05:
            continue
        dv_ = traj[min(k + 1, len(traj) - 1)] - traj[k]
        v_ball = 0.0 if t >= t_rest else float(np.linalg.norm(dv_) / dt_traj)
        s_catch = (s_b + prog_ball - gap0) % L
        v_ref_here = float(np.interp(s_catch, path.s, path.v_ref, period=L))
        if catch_clear > 0:
            ks = np.abs(np.interp((s_catch + np.arange(0.0, catch_clear + 1e-9, 0.5)) % L, path.s, path.kappa, period=L))
            if float(np.max(ks)) > curve_kappa and not (v_ball <= v_ref_here and t >= t_catch_min):
                return None                                        # reaches the curve before it can be taken back
        if catch_angle is not None:
            ok = abs(float(pj[1])) <= catch_e and (walls is None or float(walls.dist(*traj[k])) >= catch_wall)
            if v_ball > 0.3:
                ok = ok and abs(math.remainder(math.atan2(dv_[1], dv_[0]) - float(pj[2]), math.tau)) <= catch_angle
            if not ok:
                if t >= t_rest:
                    return None                                    # at rest where the car cannot get in behind it
                continue
        # E46 (catch_angle given): the scoop cannot slow a ball down, so it is taken back only once it rolls no faster than
        # the held-ball profile there (a ball caught 0.2 m/s faster ran away from the profile and was knocked on)
        if v_ball <= v_ref_here + (0.15 if catch_angle is None else 0.05) or t >= t_rest:
            return t, k, prog_ball - gap0, v_ball
    return None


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


def _runup(path, s_from, s_release, v_from, accel, max_speed=None, ds=0.1, v_release_cap=None, release_mu=None,
           return_profile=False):
    """Time and speed at s_release when the ball stays held until there: the ball-hold limits (steady-turn yaw rate,
    braking within the budget) apply to every curve BEFORE the release, the braking for what comes after does not.
    v_release_cap (E46): the release speed is chosen: the car may go faster before and brakes (held ball, release_mu)
    down to it by the release point.  Returns (time, release speed, feasible: the held ball can be slowed in time).
    With release_mu the curve limits keep the dribbling profile's reserves (profile_turn_scale / profile_brake_scale of the
    path's Config): at speed a gentle bend alone uses the whole hold budget and the MPC then cannot brake at all (E46).
    return_profile: also (distances from s_from, speed limits) - the run-up the controller follows."""
    d = (s_release - s_from) % path.length
    if d <= 1e-6:
        return (0.0, v_from, True, np.zeros(1), np.array([v_from])) if return_profile else (0.0, v_from, True)
    n = max(1, int(math.ceil(d / ds)))
    h = d / n
    s = (s_from + h * np.arange(n + 1)) % path.length
    kap = np.interp(s, path.s, path.kappa, period=path.length)
    kr = np.abs(path.rear_curvature(kap))
    mu = path.budget()
    mu_t = mu_b = mu
    if release_mu is not None and getattr(path, 'cfg', None) is not None:
        mu_t = mu * float(getattr(path.cfg, 'profile_turn_scale', 1.0))
        mu_b = mu * float(getattr(path.cfg, 'profile_brake_scale', 1.0))
    vmax = np.minimum(np.interp(s, path.s, path.v_free, period=path.length),
                      np.sqrt(mu_t / path.x_b) / np.maximum(kr, 1e-6))
    if max_speed is not None:
        vmax = np.minimum(vmax, max_speed)
    v = vmax.copy()
    if v_release_cap is not None:
        v[-1] = min(v[-1], v_release_cap)
    mu_r = mu if release_mu is None else release_mu
    for i in range(n - 1, -1, -1):                                  # braking with the ball held, up to the release
        v[i] = min(v[i], math.sqrt((v[i + 1] ** 2 + 2 * h * mu_b) / (1 + 2 * h * kr[i] ** 2 * path.x_b)))
        if v_release_cap is not None:
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * h * mu_r))
    feasible = v_from <= v[0] + 0.05                                # the held ball can be braked to the release speed in time
    v_lim = v.copy()
    v[0] = min(v[0], max(v_from, 0.05)) if v_from < v[0] else v[0]
    t = 0.0
    for i in range(n):                                              # forward: acceleration
        v[i + 1] = min(v[i + 1], math.sqrt(v[i] ** 2 + 2 * accel * h))
        t += 2 * h / max(v[i] + v[i + 1], 1e-3)
    if return_profile:
        return t, float(v[-1]), feasible, h * np.arange(n + 1), v_lim
    return t, float(v[-1]), feasible


def plan_release(path, s_from, v_from, s_release, walls=None, obstacles=(), prm=None, e_walls=(0.45, 0.85), accel=1.0,
                 max_speed=None, margin=0.5, solenoid_dv=0.0, v_release_cap=None, release_mu=None, **kw):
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
    t_r, v_r, feasible, rd, rv = _runup(path, s_from, s_release, v_from, accel, max_speed, v_release_cap=v_release_cap,
                                        release_mu=release_mu, return_profile=True)
    if not feasible:                                                # cannot slow the held ball to this release speed in time
        return dict(kick=False, reason='release speed too low to reach', J_kick=math.inf, t_to_release=t_r, v_release=v_r)
    xy, yaw = path.at(s_release)[:2]
    d = kick_decision(path, xy, (v_r * math.cos(yaw), v_r * math.sin(yaw)), (s_release - 0.5) % path.length, v_r,
                      walls=walls, obstacles=obstacles, prm=prm, e_walls=e_walls, accel=accel, margin=0.0, **kw)
    d.update(t_to_release=t_r, v_release=v_r)
    if release_mu is not None:
        d['runup_profile'] = (rd, rv)                               # distances from s_from, speed limits of the run-up
    if not math.isfinite(d['J_kick']):
        d['kick'] = False
        return d
    d['J_kick_total'] = t_r + d['J_kick']
    d['J_dribble_total'] = travel_time(path, s_from, d['s_cmp'], v_from, path.v_ref, accel)
    d['kick'] = bool(d['J_kick_total'] + margin < d['J_dribble_total'])
    d['reason'] = 'ok' if d['kick'] else 'dribbling is faster'
    return d
