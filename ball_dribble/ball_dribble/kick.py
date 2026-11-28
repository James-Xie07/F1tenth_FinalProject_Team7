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
