"""Rear-axle tracking MPC for Frank's PUSH mode.

The midpoint bicycle model, quadratic cost and actuator limits are adapted
from main's frenet_mpc.py. Ball perception and recovery live in ball_control.

Optional extensions (all off in the default MPCConfig, which builds exactly the
original QP):
  * obstacle clearance: the car footprint is covered by discs along its centre
    line; each disc must stay `obs_margin` clear of the nearest obstacles at
    every step.  The distance is linearised around the nominal trajectory
    (a supporting half-plane of the obstacle), soft with an L1 + L2 slack so the
    QP is always feasible; a non-zero slack is reported as a soft violation.
  * ball hold: the scoop cannot pull the ball back, so the scoop point (x_b
    ahead of the rear axle) may decelerate by at most what rolling resistance
    gives the ball: accel - x_b * w^2 >= -hold_decel, with the yaw rate w taken
    from the nominal trajectory, plus a soft limit |w| <= sqrt(hold_decel/x_b).
  * terminal cost, acceleration-rate penalty, first-step timing.
"""
import math
import time
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class MPCConfig:
    dt: float = 0.10
    horizon: int = 10
    wheelbase: float = 0.46
    max_speed: float = 0.50
    max_steer: float = 0.4189
    max_steer_rate: float = 2.0
    max_accel: float = 0.45
    max_brake: float = 0.55
    q_xy: float = 14.0
    q_yaw: float = 10.0
    q_speed: float = 6.0
    q_ball_lateral: float = 28.0
    r_accel: float = 0.10
    r_steer: float = 0.60
    rd_steer: float = 5.0
    # ---- extensions (defaults = original problem) ----
    rd_accel: float = 0.0          # penalty on the change of acceleration between steps
    q_terminal: float = 0.0        # extra weight (multiple of q_xy/q_yaw/q_speed) on the last predicted state
    first_step: float = 0.0        # time until the first command acts [s]; 0 = dt (rate limit of the first steering step)
    n_obs: int = 0                 # obstacles constrained per solve (0 = no obstacle constraints)
    disc_x: tuple = ()             # footprint disc centres ahead of the rear axle [m]
    disc_r: tuple = ()             # footprint disc radii [m] (same length as disc_x)
    obs_margin: float = 0.03       # clearance between a disc and an obstacle [m]
    w_slack: float = 400.0         # L1 weight of the clearance slack
    w_slack2: float = 4000.0       # L2 weight of the clearance slack
    ball_hold: bool = False        # contact (scoop deceleration) and yaw-rate limits
    x_b: float = 0.5081            # ball centre ahead of the rear axle [m]
    hold_decel: float = 0.2625     # deceleration budget of the scoop point [m/s^2]
    yaw_rate_max: float = 0.0      # > 0: soft yaw-rate limit with the ball held [rad/s] instead of sqrt(hold_decel/x_b)
    lat_tan: float = 0.0           # > 0: V-notch pusher (walls at angle a, this = tan a): holding the ball SIDEWAYS costs
                                   # tan(a) |v w| of the hold budget, like the turn's w^2 x_b; per step the yaw-rate limit
                                   # becomes the w that fits the budget at the nominal speed, and the braking floor shrinks
                                   # by the same term (E41).  0 = the original problem.
    w_yaw_slack: float = 200.0     # weight of the yaw-rate limit slack
    brake_soft: float = 0.0        # > 0: the ball-hold braking floor is soft, a slack below it costs this per m/s^2 and step
                                   # (L1, plus 10x squared): the car may brake harder than the held ball can follow when
                                   # that is worth it (e.g. a corner reached too fast, where the hard floor is 0).  0 = hard
    solver: str = 'OSQP'           # 'OSQP' (original) or 'CLARABEL' (interior point: robust on the slack-weighted QP)
    relinearize: bool = False      # re-solve around the reference's steering when the shifted plan's nominal is poor
    walls: bool = False            # footprint discs vs. the map walls (signed distance field), same form as obstacles
    wall_margin: float = 0.03      # clearance between a disc and a wall [m]


def push_reference(path, cfg, progress, yaw, speed_target, stop_s=None, stop_decel=None, rear0=None, ease=0.0):
    """Sample the loaded ball path and convert it to a rear-axle reference.

    stop_s (optional): path position where the ball must stop; the speed reference then falls as
    sqrt(2 * stop_decel * distance to go) along the horizon.
    rear0 (optional, Config.mpc_ref_trailer, E45): the car's rear axle (x, y) now.  The rear axle then trails the ball
    path like a trailer towed at the ball point (x_b ahead): each step it moves toward the ball's next path point and
    stays x_b behind it, so the reference starts at the car's own pose and converges to the steady-turn lag within
    ~x_b.  Without it every path point gets the steady-turn offset, which in a transient (the car not yet at the steady
    heading, a plan re-anchored at the ball) puts the first reference points beside the car pointing the other way.
    ease (with rear0, Config.mpc_ref_ease) [m]: the towing point starts at the car's own ball point (x_b ahead on its centre
    line) and eases onto the path, its sideways offset decaying as exp(-distance / ease) along the path; 0 = it is on the
    path from the first step (a ball a few cm off the plan then asks for a heading change of atan(e / x_b) at once)."""
    reference = np.empty((4, cfg.horizon + 1))
    rear = None if rear0 is None else np.asarray(rear0, dtype=float)[:2].copy()
    s_prev = progress
    s_0, e_0 = progress, 0.0
    if rear is not None and ease > 0:
        b0, y0 = path.at(progress)[:2]
        own = rear + path.x_b * np.array([math.cos(yaw), math.sin(yaw)])
        e_0 = float(np.dot(own - b0, [-math.sin(y0), math.cos(y0)]))

    def tow(s_q, xy=None):
        """The towing point at path position s_q: the path point, plus the decaying offset with ease."""
        if xy is None or e_0 != 0.0:
            p_xy, p_yaw = path.at(s_q)[:2]
        if e_0 == 0.0:
            return xy if xy is not None else p_xy
        return p_xy + e_0 * math.exp(-(s_q - s_0) / ease) * np.array([-math.sin(p_yaw), math.cos(p_yaw)])
    for k in range(cfg.horizon + 1):
        ball_xy, ball_yaw, ball_curvature, speed = path.at(progress)
        rear_curvature = float(path.rear_curvature(ball_curvature))
        # The ball at the scoop follows the velocity of a point ahead of the
        # axle. In a steady turn its tangent leads the vehicle heading.
        turn = path.x_b * rear_curvature
        rear_yaw = ball_yaw - math.atan(turn)
        if rear is None:
            reference[:2, k] = ball_xy - path.x_b * np.array([math.cos(rear_yaw), math.sin(rear_yaw)])
        else:
            if k > 0:                                                         # k = 0: the car itself
                n_sub = max(1, int(math.ceil((progress - s_prev) / 0.01)))   # trailer step <= 1 cm of ball travel
                for j in range(1, n_sub + 1):
                    b = tow(progress, ball_xy) if j == n_sub else tow(s_prev + (progress - s_prev) * j / n_sub)
                    d = b - rear
                    dist = math.hypot(d[0], d[1])
                    if dist > 1e-9:
                        rear = b - path.x_b * d / dist
            reference[:2, k] = rear
            d = tow(progress, ball_xy) - rear
            if math.hypot(d[0], d[1]) > 1e-9:
                rear_yaw = math.atan2(d[1], d[0])
        s_prev = progress
        cap = min(speed, speed_target)
        if stop_s is not None:
            cap = min(cap, math.sqrt(2.0 * stop_decel * max(0.0, stop_s - progress)))
        reference[2, k] = float(np.clip(cap, 0.0, cfg.max_speed))
        reference[3, k] = rear_yaw
        progress += cfg.dt * reference[2, k] * math.hypot(1.0, turn)
    reference[3] = np.unwrap(reference[3])
    reference[3] += math.tau * round((yaw - reference[3, 0]) / math.tau)
    return reference


def bicycle_step(state, control, dt, wheelbase):
    x, y, v, yaw = state
    accel, steer = control
    mid_speed = v + 0.5 * dt * accel
    yaw_step = dt * mid_speed * math.tan(steer) / wheelbase
    mid_yaw = yaw + 0.5 * yaw_step
    return np.array([
        x + dt * mid_speed * math.cos(mid_yaw),
        y + dt * mid_speed * math.sin(mid_yaw),
        v + dt * accel,
        yaw + yaw_step,
    ])


def _set(param, val):
    """param.value = val without CVXPY's attribute validation (projection + allclose per assignment, ~4 ms per solve
    over the ~75 assignments).  Only for plain Parameters (no sign / PSD attributes), which all of ours are."""
    arr = np.asarray(val, dtype=float)
    if arr.shape != param.shape:
        raise ValueError('Invalid dimensions %s for Parameter value %s' % (arr.shape, param.shape))
    param._value = arr


def linearize(state, control, dt, wheelbase):
    h = 1e-5
    A = np.column_stack([
        (bicycle_step(state + dx, control, dt, wheelbase)
         - bicycle_step(state - dx, control, dt, wheelbase)) / (2 * h)
        for dx in h * np.eye(4)
    ])
    B = np.column_stack([
        (bicycle_step(state, control + du, dt, wheelbase)
         - bicycle_step(state, control - du, dt, wheelbase)) / (2 * h)
        for du in h * np.eye(2)
    ])
    C = bicycle_step(state, control, dt, wheelbase) - A @ state - B @ control
    return A, B, C


def obstacle_rows(nominal, obstacles, t0, cfg):
    """Linearised clearance rows for the nominal trajectory (4, N+1).

    For step k (1..N), disc j and obstacle o (the cfg.n_obs closest to the nominal footprint over the horizon):
        g = sdf_o(c_kj) - r_j - obs_margin,  n = grad sdf_o(c_kj),  c_kj = p_k + d_j (cos yaw_k, sin yaw_k)
        n . (p - p_bar) + d_j (n . (-sin, cos)) (yaw - yaw_bar) + g + slack_k >= 0
    Moving obstacles are evaluated at the time of each step.  Returns Gx, Gy, Gpsi, H of shape (n_obs * n_disc, N)
    (unused rows are 0 >= -1) and the smallest nominal clearance."""
    n, N = cfg.n_obs * len(cfg.disc_x), nominal.shape[1] - 1
    Gx, Gy, Gp, H = np.zeros((n, N)), np.zeros((n, N)), np.zeros((n, N)), -np.ones((n, N))
    if not obstacles or n == 0:
        return Gx, Gy, Gp, H, math.inf
    dx = np.asarray(cfg.disc_x, float)
    nd = len(dx)
    dr = np.broadcast_to(np.asarray(cfg.disc_r, float), dx.shape)
    ts = t0 + cfg.dt * np.arange(1, N + 1)
    xs, ys, yaws = nominal[0, 1:], nominal[1, 1:], nominal[3, 1:]
    cx = (xs[None, :] + dx[:, None] * np.cos(yaws)[None, :]).ravel()     # (n_disc * N,), disc-major
    cy = (ys[None, :] + dx[:, None] * np.sin(yaws)[None, :]).ravel()
    tt = np.tile(ts, nd)
    evals = [o.sdf_grad_vec(cx, cy, tt) for o in obstacles]
    dmin = [float(np.min(d.reshape(nd, N) - dr[:, None])) for d, _, _ in evals]
    order = np.argsort(dmin)[:cfg.n_obs]
    closest = min(dmin)
    sin_y, cos_y = np.sin(yaws)[None, :], np.cos(yaws)[None, :]
    for slot, oi in enumerate(order):
        if dmin[oi] > 1.5:                                              # far away: leave the rows inactive
            continue
        d, gx, gy = (a.reshape(nd, N) for a in evals[oi])
        gp = dx[:, None] * (-gx * sin_y + gy * cos_y)
        g = d - dr[:, None] - cfg.obs_margin
        rows = slice(slot * nd, (slot + 1) * nd)
        Gx[rows], Gy[rows], Gp[rows] = gx, gy, gp
        H[rows] = gx * xs[None, :] + gy * ys[None, :] + gp * yaws[None, :] - g
    return Gx, Gy, Gp, H, closest


def wall_rows(nominal, walls, cfg, h=0.03):
    """Linearised wall-clearance rows (one per disc), like obstacle_rows but against the map's signed distance field.
    Rows whose disc is more than 0.3 m clear of every wall stay inactive."""
    dx = np.asarray(cfg.disc_x, float)
    nd, N = len(dx), nominal.shape[1] - 1
    dr = np.broadcast_to(np.asarray(cfg.disc_r, float), dx.shape)
    Gx, Gy, Gp, H = np.zeros((nd, N)), np.zeros((nd, N)), np.zeros((nd, N)), -np.ones((nd, N))
    xs, ys, yaws = nominal[0, 1:], nominal[1, 1:], nominal[3, 1:]
    cx = (xs[None, :] + dx[:, None] * np.cos(yaws)[None, :]).ravel()
    cy = (ys[None, :] + dx[:, None] * np.sin(yaws)[None, :]).ravel()
    f = walls.sdist if hasattr(walls, 'sdist') else walls.dist
    d = f(cx, cy).reshape(nd, N)
    gx = ((f(cx + h, cy) - f(cx - h, cy)) / (2 * h)).reshape(nd, N)
    gy = ((f(cx, cy + h) - f(cx, cy - h)) / (2 * h)).reshape(nd, N)
    nrm = np.hypot(gx, gy)
    active = (d - dr[:, None] < 0.3) & (nrm > 1e-6)
    gx, gy = np.where(active, gx / np.maximum(nrm, 1e-9), 0.0), np.where(active, gy / np.maximum(nrm, 1e-9), 0.0)
    gp = dx[:, None] * (-gx * np.sin(yaws)[None, :] + gy * np.cos(yaws)[None, :])
    g = d - dr[:, None] - cfg.wall_margin
    Gx, Gy, Gp = gx, gy, gp
    H = np.where(active, gx * xs[None, :] + gy * ys[None, :] + gp * yaws[None, :] - g, -1.0)
    return Gx, Gy, Gp, H, float(np.min(d - dr[:, None]))


class TrackingMPC:
    def __init__(self, cfg):
        # The standalone Stanley baseline can run without solver dependencies.
        import cvxpy as cp

        if cp.OSQP not in cp.installed_solvers():
            raise RuntimeError('PUSH MPC requires the OSQP solver')
        self.cp = cp
        self.cfg = cfg
        n = cfg.horizon
        self.X = cp.Variable((4, n + 1))
        self.U = cp.Variable((2, n))
        self.initial = cp.Parameter(4)
        self.reference = cp.Parameter((4, n + 1))
        self.ball_normal = cp.Parameter((2, n + 1))
        self.ball_goal = cp.Parameter(n + 1)
        self.last_steer = cp.Parameter()
        self.A = [cp.Parameter((4, 4)) for _ in range(n)]
        self.B = [cp.Parameter((4, 2)) for _ in range(n)]
        self.C = [cp.Parameter(4) for _ in range(n)]
        accel, steer = self.U[0], self.U[1]
        delta_steer = steer[1:] - steer[:-1]
        steer_step = cfg.max_steer_rate * cfg.dt
        first_step = cfg.max_steer_rate * (cfg.first_step if cfg.first_step > 0 else cfg.dt)
        self.amin = None
        if cfg.ball_hold:
            self.amin = cp.Parameter(n)                    # per-step deceleration limit (ball hold)
            if cfg.brake_soft > 0:
                self.brake_slack = cp.Variable(n, nonneg=True)
                accel_lower = accel >= self.amin - self.brake_slack
            else:
                accel_lower = accel >= self.amin
        else:
            accel_lower = accel >= -cfg.max_brake
        constraints = [] if not (cfg.ball_hold and cfg.brake_soft > 0) else [accel >= -cfg.max_brake]
        constraints += [
            self.X[:, 0] == self.initial,
            self.X[2] >= 0.0,
            self.X[2] <= cfg.max_speed,
            accel_lower,
            accel <= cfg.max_accel,
            cp.abs(steer) <= cfg.max_steer,
            cp.abs(steer[0] - self.last_steer) <= first_step,
            cp.abs(delta_steer) <= steer_step,
        ]
        constraints.extend(
            self.X[:, k + 1] == self.A[k] @ self.X[:, k] + self.B[k] @ self.U[:, k] + self.C[k]
            for k in range(n)
        )
        error = self.X - self.reference
        lateral = cp.sum(cp.multiply(self.ball_normal, self.X[:2]), axis=0) - self.ball_goal
        cost = (
            cfg.q_xy * cp.sum_squares(error[:2])
            + cfg.q_yaw * cp.sum_squares(error[3])
            + cfg.q_speed * cp.sum_squares(error[2])
            + cfg.q_ball_lateral * cp.sum_squares(lateral)
            + cfg.r_accel * cp.sum_squares(accel)
            + cfg.r_steer * cp.sum_squares(steer)
            + cfg.rd_steer * cp.sum_squares(delta_steer)
        )
        if cfg.rd_accel > 0:
            cost = cost + cfg.rd_accel * cp.sum_squares(accel[1:] - accel[:-1])
        if cfg.q_terminal > 0:
            cost = cost + cfg.q_terminal * (cfg.q_xy * cp.sum_squares(error[:2, n]) + cfg.q_yaw * cp.square(error[3, n])
                                            + cfg.q_speed * cp.square(error[2, n]))
        self.n_obs_rows = cfg.n_obs * len(cfg.disc_x)
        self.n_rows = self.n_obs_rows + (len(cfg.disc_x) if cfg.walls else 0)
        self.slack = None
        if self.n_rows > 0:
            self.Gx, self.Gy, self.Gp, self.H = (cp.Parameter((self.n_rows, n)) for _ in range(4))
            # one slack per step for the obstacle rows and one for the wall rows (a wall that has to be grazed must not
            # relax the obstacle constraints of that step); keeps the QP small
            n_groups = 1 + (1 if (cfg.walls and self.n_obs_rows > 0) else 0)
            self.slack = cp.Variable((n_groups, n), nonneg=True)
            assign = np.zeros((self.n_rows, n_groups))
            assign[:self.n_obs_rows, 0] = 1.0
            assign[self.n_obs_rows:, n_groups - 1] = 1.0
            ones = np.ones((self.n_rows, 1))
            constraints.append(cp.multiply(self.Gx, ones @ self.X[0:1, 1:]) + cp.multiply(self.Gy, ones @ self.X[1:2, 1:])
                               + cp.multiply(self.Gp, ones @ self.X[3:4, 1:]) + assign @ self.slack >= self.H)
            cost = cost + cfg.w_slack * cp.sum(self.slack) + cfg.w_slack2 * cp.sum_squares(self.slack)
        self.yaw_slack = None
        if cfg.ball_hold:
            # yaw rate w_k = v_k tan(steer_k) / L, linearised: Wv v + Wd steer + W0, soft |w| <= w_max
            self.Wv, self.Wd, self.W0 = cp.Parameter(n), cp.Parameter(n), cp.Parameter(n)
            self.yaw_slack = cp.Variable(n, nonneg=True)
            w = cp.multiply(self.Wv, self.X[2, :n]) + cp.multiply(self.Wd, steer) + self.W0
            w_max = math.sqrt(cfg.hold_decel / max(cfg.x_b, 1e-6))
            if cfg.yaw_rate_max > 0:
                w_max = min(w_max, cfg.yaw_rate_max)
            self.w_max0 = w_max
            if cfg.lat_tan > 0:
                self.w_lim = cp.Parameter(n, nonneg=True)              # per step, from the nominal speed (_linearize)
                self.w_lim.value = np.full(n, w_max)
                w_max = self.w_lim
            constraints += [w <= w_max + self.yaw_slack, w >= -w_max - self.yaw_slack]
            cost = cost + cfg.w_yaw_slack * cp.sum(self.yaw_slack)
            if cfg.brake_soft > 0:
                cost = cost + cfg.brake_soft * (cp.sum(self.brake_slack) + 10.0 * cp.sum_squares(self.brake_slack))
        self.problem = cp.Problem(cp.Minimize(cost), constraints)
        self.last_plan = None
        self.last_stats = {}
        self.predicted = None
        # Compile the QP while the node starts, before its first PUSH tick.
        self.solve(np.zeros(4), np.zeros((4, n + 1)), 0.0, 0.0)
        self.reset()

    def solve(self, state, reference, steer_previous, ball_lateral, obstacles=None, t=0.0, out_time=None, walls=None):
        """obstacles: list of obstacles.Obstacle (world frame, times relative to t) for the clearance rows (if enabled).
        out_time: time after which the returned speed command applies (default dt)."""
        cfg, cp = self.cfg, self.cp
        t_start = time.perf_counter()
        nominal = np.asarray(state, dtype=float).copy()
        if not np.isfinite(nominal).all() or not np.isfinite(reference).all() or not math.isfinite(ball_lateral):
            raise ValueError('nonfinite PUSH MPC input')
        nominal[2] = np.clip(nominal[2], 0.0, cfg.max_speed)
        _set(self.initial, nominal)
        _set(self.reference, reference)
        _set(self.last_steer, float(np.clip(steer_previous, -cfg.max_steer, cfg.max_steer)))
        headings = reference[3]
        normal = np.vstack((-np.sin(headings), np.cos(headings)))
        _set(self.ball_normal, normal)
        _set(self.ball_goal, np.sum(normal * reference[:2], axis=0) + np.clip(ball_lateral, -0.06, 0.06))

        if self.last_plan is None:
            controls = np.vstack((np.zeros(cfg.horizon), np.full(cfg.horizon, self.last_steer.value)))
        else:
            controls = np.column_stack((self.last_plan[:, 1:], self.last_plan[:, -1]))
        closest, wall_closest = self._linearize(self.initial.value, controls, obstacles, t, walls)
        t_qp, t_end = self._solve_qp()
        status = self.problem.status
        if cfg.relinearize and self.U.value is not None and status in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
            slack0 = max([float(np.max(v.value)) for v in (self.slack, self.yaw_slack) if v is not None and v.value is not None]
                         + [0.0])
            if wall_closest < 0.0 or closest < 0.0 or slack0 > 0.05:
                # the shifted previous plan was a poor nominal (e.g. full-lock steering into a wall from standstill at
                # high speed caps): solve again around the reference's own steering and keep the cheaper solution
                first = (self.problem.value, self.U.value.copy(), self.X.value.copy(), closest, wall_closest)
                ref = np.asarray(self.reference.value)
                ds = np.maximum(np.hypot(np.diff(ref[0]), np.diff(ref[1])), 1e-3)
                steer_ref = np.clip(np.arctan(cfg.wheelbase * np.diff(ref[3]) / ds), -cfg.max_steer, cfg.max_steer)
                accel_ref = np.clip(np.diff(ref[2]) / cfg.dt, -cfg.max_brake, cfg.max_accel)
                alt = np.vstack((accel_ref, steer_ref))
                closest, wall_closest = self._linearize(self.initial.value, alt, obstacles, t, walls)
                self._solve_qp()
                ok = self.problem.status in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) and self.U.value is not None
                if not ok or self.problem.value > first[0]:
                    closest, wall_closest = first[3], first[4]
                    self.U.value, self.X.value = first[1], first[2]
                else:
                    self.relinearized = getattr(self, 'relinearized', 0) + 1      # the alternative nominal won
        t_end = time.perf_counter()
        slack = float(np.max(self.slack.value)) if (self.slack is not None and self.slack.value is not None) else 0.0
        self.last_stats = dict(status=status, qp_ms=1e3 * (t_end - t_qp), total_ms=1e3 * (t_end - t_start), slack_max=slack,
                               closest_nominal=closest, wall_closest_nominal=wall_closest)
        if status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or self.U.value is None:
            raise RuntimeError(f'PUSH MPC solve failed: {status}')
        if not np.isfinite(self.U.value).all():
            raise RuntimeError('nonfinite PUSH MPC solution')
        self.last_plan = self.U.value.copy()
        self.predicted = self.X.value.copy()
        dt_out = cfg.dt if out_time is None else out_time
        velocity = float(np.clip(self.initial.value[2] + dt_out * self.last_plan[0, 0], 0.0, cfg.max_speed))
        steering = float(np.clip(self.last_plan[1, 0], -cfg.max_steer, cfg.max_steer))
        return velocity, steering

    def _linearize(self, state, controls, obstacles, t, walls):
        """Set the QP's linearisation around the nominal trajectory of `controls` from `state`."""
        cfg = self.cfg
        nominal = np.asarray(state, dtype=float).copy()
        traj = np.empty((4, cfg.horizon + 1))
        traj[:, 0] = nominal
        for k, control in enumerate(controls.T):
            lin_state = nominal.copy()
            lin_state[2] = max(0.12, lin_state[2])
            Ak, Bk, Ck = linearize(lin_state, control, cfg.dt, cfg.wheelbase)
            _set(self.A[k], Ak)
            _set(self.B[k], Bk)
            _set(self.C[k], Ck)
            nominal = bicycle_step(nominal, control, cfg.dt, cfg.wheelbase)
            traj[:, k + 1] = nominal
        if cfg.ball_hold:
            v_nom = np.maximum(traj[2, :-1], 0.0)
            tan_d = np.tan(controls[1])
            w_nom = v_nom * tan_d / cfg.wheelbase
            if cfg.lat_tan > 0:
                lt, xb, hd = cfg.lat_tan, max(cfg.x_b, 1e-6), cfg.hold_decel
                # the yaw rate whose w^2 x_b + tan(a) v w uses the whole budget at this speed
                w_fit = (-lt * v_nom + np.sqrt((lt * v_nom) ** 2 + 4.0 * xb * hd)) / (2.0 * xb)
                _set(self.w_lim, np.minimum(self.w_max0, w_fit))
                _set(self.amin, np.maximum(-cfg.max_brake, np.minimum(
                    0.0, -hd + xb * w_nom ** 2 + lt * np.abs(v_nom * w_nom))))
            else:
                _set(self.amin, np.maximum(-cfg.max_brake, np.minimum(0.0, -cfg.hold_decel + cfg.x_b * w_nom ** 2)))
            _set(self.Wv, tan_d / cfg.wheelbase)
            _set(self.Wd, v_nom / (cfg.wheelbase * np.cos(controls[1]) ** 2))
            _set(self.W0, w_nom - self.Wv.value * v_nom - self.Wd.value * controls[1])
            k0 = getattr(self, 'free_from', None)
            if k0 is not None and k0 < cfg.horizon:
                # E46 (kick_launch): the ball is released at step k0, from there on the car brakes / turns at its own limits
                for par, val in ((self.amin, -cfg.max_brake), (self.Wv, 0.0), (self.Wd, 0.0), (self.W0, 0.0)):
                    a = np.array(par.value, dtype=float)
                    a[max(k0, 0):] = val
                    _set(par, a)
        closest = math.inf
        wall_closest = math.inf
        if self.n_rows > 0:
            Gx, Gy, Gp, H, closest = obstacle_rows(traj, list(obstacles or ()), t, cfg)
            if cfg.walls:
                if walls is not None:
                    W = wall_rows(traj, walls, cfg)
                    wall_closest = W[4]
                else:
                    nd = len(cfg.disc_x)
                    W = (np.zeros((nd, cfg.horizon)),) * 3 + (-np.ones((nd, cfg.horizon)),)
                Gx, Gy, Gp, H = (np.vstack([a, b]) for a, b in zip((Gx, Gy, Gp, H), W[:4]))
            for par, val in ((self.Gx, Gx), (self.Gy, Gy), (self.Gp, Gp), (self.H, H)):
                _set(par, val)

        return closest, wall_closest

    def _solve_qp(self):
        cfg, cp = self.cfg, self.cp
        # Match main's simulator setting. The numeric Jacobian can change the
        # sparsity of the QP, so rebuild OSQP's workspace every cycle.
        t_qp = time.perf_counter()
        if cfg.solver == 'OSQP':
            self.problem.solve(solver=cp.OSQP, warm_start=False, eps_abs=1e-3, eps_rel=1e-3, max_iter=2500)
        else:
            self.problem.solve(solver=cfg.solver)
        t_end = time.perf_counter()
        return t_qp, t_end

    def reset(self):
        self.last_plan = None
