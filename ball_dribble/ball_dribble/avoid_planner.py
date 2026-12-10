"""Obstacle-aware replanning of the ball path (ROS-free).

The map's ball path stays the backbone.  Around obstacles the planner moves it sideways: it finds a lateral offset e(s) of
the BALL path over a window ahead (Frenet frame of the base path) so that the whole car — not just the ball — passes every
obstacle with a margin, then hands BallPusher a full closed path with that stretch replaced.  Every mode (PUSH via MPC,
APPROACH, CHASE, SEARCH) follows the replanned path.

Two stages, as in lattice + QP planners:
  1. dynamic programming over stations (every `ds` m) x lateral samples picks which side to pass each obstacle on, cheapest
     in offset, slope and proximity;
  2. a QP smooths the offsets inside the corridor that DP chose, with the ball-path curvature limited to `kappa_max`
     (soft), anchored at the ball's current lateral offset and heading, and pulled to the target if it is in the window.

Car extent.  When the ball is at station s, the car occupies the path stretch from s - (x_b - BODY_REAR) (rear bumper) to
s + (scoop front - x_b), laterally +-car_half around roughly the same offset.  So an obstacle spanning [s_min, s_max] x
[e_min, e_max] blocks ball offsets e in [e_min - c, e_max + c] (c = car_half + margin) at stations
[s_min - front_ext, s_max + rear_ext].  Moving obstacles are predicted at the time the car gets to each station
(constant velocity), with their sweep over `dyn_time_pad` seconds added.

If DP cannot get through (every lateral sample blocked at some station ahead) the plan is "blocked": the path goes up to
the block and `blocked_s` tells BallPusher where the ball has to stop.
"""
import math

import numpy as np

from .physics import BODY_REAR
from .scenarios import BasePath

BIG = 1e6


def corridor_bounds(walls, xy, normal, clearance, reach=1.6, step=0.02):
    """Lateral offset range [lo, hi] along each normal where the wall distance stays >= clearance (the connected stretch
    around offset 0, or around the nearest clear sample)."""
    a = np.arange(-reach, reach + step / 2, step)
    P = xy[:, None, :] + a[None, :, None] * normal[:, None, :]
    d = walls.dist(P[..., 0].ravel(), P[..., 1].ravel()).reshape(len(xy), len(a))
    ok = d >= clearance
    lo, hi = np.zeros(len(xy)), np.zeros(len(xy))
    mid = len(a) // 2
    for i in range(len(xy)):
        idx = np.flatnonzero(ok[i])
        if not len(idx):
            continue
        c = idx[np.argmin(np.abs(idx - mid))]
        left = right = c
        while left > 0 and ok[i, left - 1]:
            left -= 1
        while right < len(a) - 1 and ok[i, right + 1]:
            right += 1
        lo[i], hi[i] = a[left], a[right]
    return lo, hi


class AvoidPlanner:
    def __init__(self, path, walls, x_b, scoop_front, car_half=0.17, margin=0.06, wall_margin=0.06, window=7.0, back=0.6,
                 ds=0.1, de=0.04, kappa_max=0.75, slope_max=0.85, w_offset=1.0, w_slope=4.0, w_prox=40.0, prox_buffer=0.10,
                 w_curv=0.5, w_dcurv=0.05, w_kcap=200.0, w_anchor=400.0, w_target=200.0, dyn_time_pad=0.6, v_floor=0.25,
                 discs=None, w_cons=2.0, tight_scale=0.4, dp_order=1, dp2_ds=0.3, kappa_dp=0.9, w_curv_dp=0.3,
                 dyn_horizon=8.0, wall_heading=False, obs_heading=False, yaw_rate_max=0.0, speed_window=2.5,
                 lat_tan=0.0, hold_decel=0.0):
        self.path = path                                   # PathRef of the BASE ball path
        self.discs = discs                                 # (x offsets ahead of the rear axle, radii) of the car footprint
        self.wall_margin = wall_margin
        self.walls = walls
        self.x_b = x_b
        self.front_ext = max(0.0, scoop_front - x_b)
        self.rear_ext = x_b - BODY_REAR
        self.c = car_half + margin
        self.margin = margin
        self.window, self.back, self.ds, self.de = window, back, ds, de
        self.kappa_max, self.slope_max = kappa_max, slope_max
        self.w = dict(offset=w_offset, slope=w_slope, prox=w_prox, curv=w_curv, dcurv=w_dcurv, kcap=w_kcap, anchor=w_anchor,
                      target=w_target)
        self.prox_buffer = prox_buffer
        self.dyn_time_pad, self.v_floor = dyn_time_pad, v_floor
        self.dyn_horizon = dyn_horizon                     # moving obstacles are not predicted further ahead than this [s]
        data = np.column_stack([path.xy, path.yaw, path.kappa])
        self.base = BasePath(data=data)
        self.L = self.base.length
        self.lo_w, self.hi_w = corridor_bounds(walls, self.base.xy, self.base.normal, car_half + wall_margin) if walls is not None \
            else (np.full(len(data), -0.5), np.full(len(data), 0.5))
        self.n = int(round((back + window) / ds)) + 1
        self.i_anchor = int(round(back / ds))
        self.e_grid = np.arange(-1.2, 1.2 + de / 2, de)
        dE = self.e_grid[None, :] - self.e_grid[:, None]
        self.edge = np.where(np.abs(dE) <= slope_max * ds + 1e-9, self.w['slope'] * (dE / ds) ** 2, np.inf)
        self._qp = None
        self.prev = None
        self.w_cons = w_cons
        self.tight_scale = tight_scale
        self.dp_order, self.dp2_ds, self.kappa_dp, self.w_curv_dp = dp_order, dp2_ds, kappa_dp, w_curv_dp
        # dp_order 2 only: check the footprint against the walls with the heading of the planned path (slope of the
        # offset) instead of the base path's, so a dodge across a junction is not rejected for the base heading
        self.wall_heading = bool(wall_heading) and dp_order == 2
        self.h_bins = np.linspace(-0.6, 0.6, 9)
        self.obs_heading = bool(obs_heading) and self.wall_heading   # static obstacles checked the same way (E11e)
        self.yaw_rate_max, self.speed_window = float(yaw_rate_max), float(speed_window)   # speed-dependent curvature cap
        self.lat_tan, self.hold_decel = float(lat_tan), float(hold_decel)   # V notch: yaw limit falls with speed (E41)

    # ------------------------------------------------------------------ helpers
    def _wall_clearance(self, s_st, wall_margin=None, dpsi=None, obstacles=(), obs_margin=0.0, t=0.0):
        """Wall clearance of the whole car footprint for every (station, lateral offset) node: (n, len(e_grid)).

        The car is placed as a rigid body with the ball at the node and the steady-turn heading of push_reference
        (ball heading - atan(x_b * rear curvature)), so the body's rear cutting inside a corner is accounted for."""
        xs, rs = self.discs
        P, yaw, nrm = self.base.at(s_st)
        E = self.e_grid
        k = self._interp_base(self.base.kappa, s_st)[:, None]
        k = k / np.maximum(1.0 - k * E[None, :], 0.3)                                # offset-path curvature (n, m)
        kr = k / np.sqrt(np.maximum(1.0 - (k * self.x_b) ** 2, 0.25))
        yc = yaw[:, None] - np.arctan(self.x_b * kr)
        if dpsi is not None:                                                          # heading of the offset path itself
            yc = yc + dpsi
        hd = np.stack([np.cos(yc), np.sin(yc)], -1)                                   # (n, m, 2)
        pts = (P[:, None, None, :] + E[None, :, None, None] * nrm[:, None, None, :]
               - (self.x_b - xs)[None, None, :, None] * hd[:, :, None, :])             # (n, m, discs, 2)
        f = self.walls.sdist if hasattr(self.walls, 'sdist') else self.walls.dist
        px, py = pts[..., 0].ravel(), pts[..., 1].ravel()
        d = f(px, py).reshape(pts.shape[:3]) - rs[None, None, :]
        out = d.min(axis=2) - (self.wall_margin if wall_margin is None else wall_margin)
        for o in obstacles:                                    # static obstacles with the exact footprint (heading mode)
            do = o.sdf(px, py, t).reshape(pts.shape[:3]) - rs[None, None, :]
            out = np.minimum(out, do.min(axis=2) - obs_margin)
        return out

    def _dp2(self, node, invalid, s_st, kref, ia, heading_err, wall_h=None, it=None):
        """Second-order DP on coarse stations (every dp2_ds): the state is (offset here, offset at the previous station),
        so every transition knows the path curvature kappa/(1 - kappa e) + e''/(1 - kappa e)^2 and transitions sharper
        than kappa_dp are excluded.  A coarse node is invalid if any fine station it covers is.  Returns the fine-station
        grid indices of the chosen path and the blocked position (or None)."""
        n, ds, E = self.n, self.ds, self.e_grid
        r = max(1, int(round(self.dp2_ds / ds)))
        dsc = r * ds
        ck = np.arange(0, n, r)                                       # coarse -> fine station index
        M = len(ck)
        ka = int(round(ia / r))
        free = ~invalid if wall_h is None else (~invalid & (~wall_h).any(axis=2))
        cols = np.flatnonzero(free.any(axis=0))                       # lateral samples that are free somewhere
        if len(cols) == 0:
            return np.full(n, len(E) // 2), float(s_st[min(ia + 1, n - 1)])
        jlo, jhi = max(0, cols.min() - 1), min(len(E), cols.max() + 2)
        Ej = E[jlo:jhi]
        m = len(Ej)
        Nc = np.empty((M, m))
        for k, i in enumerate(ck):
            lo, hi = max(0, i - r // 2), min(n, i + r // 2 + 1)
            Nc[k] = r * node[i, jlo:jhi] + BIG * invalid[lo:hi, jlo:jhi].any(axis=0)
        if it is not None:                                            # the target pull sits on a fine station: move it to
            kt = min(M - 1, int(round(it / r)))                       # the nearest coarse one (else it is lost)
            Nc[kt] += r * self.w['target'] * Ej ** 2
        D1 = Ej[None, :] - Ej[:, None]                                 # [j_cur, j_new]
        slope_ok = np.abs(D1) <= self.slope_max * dsc + 1e-9
        slope_cost = np.where(slope_ok, r * self.w['slope'] * (D1 / dsc) ** 2, np.inf)
        D2 = Ej[None, None, :] - 2.0 * Ej[None, :, None] + Ej[:, None, None]   # [j_prev, j_cur, j_new]
        if wall_h is not None:
            # heading bin of every (j_prev, j_new) pair (central slope at the current station), and per coarse station
            # the wall-bad table [j_cur, bin] (bad if bad at any fine station it covers)
            # the car's heading lags the ball path: the rear axle sits on ground the ball has passed, so the heading is the
            # chord from the previous coarse station to this one (not the forward tangent, which swings the modelled
            # rear into the wall whenever the path turns back from it)
            hb = np.abs(np.arctan((Ej[None, :] - Ej[:, None]) / dsc)[:, :, None] - self.h_bins[None, None, :]).argmin(2)
            WB = np.zeros((M, m, len(self.h_bins)), bool)
            for k, i in enumerate(ck):
                lo, hi = max(0, i - r // 2), min(n, i + r // 2 + 1)
                WB[k] = wall_h[lo:hi, jlo:jhi].any(axis=0)
            Nc = Nc + BIG * WB.all(axis=2)                              # no heading fits: the node itself is invalid
        kc = np.interp(np.asarray(s_st)[ck] % self.L, self.base.s, self.base.kappa, period=self.L)
        tan_h = math.tan(float(np.clip(heading_err, -0.6, 0.6)))
        C = Nc[0][None, :] + slope_cost.T + Nc[1][:, None]             # [j1, j0]
        args = []
        for k in range(1, M - 1):
            den = np.maximum(1.0 - kc[k] * Ej, 0.3)
            kap = (kc[k] / den)[None, :, None] + D2 / dsc ** 2 / den[None, :, None] ** 2
            T = slope_cost[None, :, :] + r * self.w_curv_dp * kap ** 2
            if k >= ka:
                T = T + np.where(np.abs(kap) > self.kappa_dp, BIG, 0.0)
            if k == ka:
                T = T + r * self.w['anchor'] * 0.2 * ((D1 / dsc - tan_h) ** 2)[None, :, :]
            if wall_h is not None and k >= ka:
                # transition prev -> cur -> new: the car at the current station has the heading of slope (new - prev)
                T = T + BIG * WB[k][np.arange(m)[None, :], hb][:, :, None]   # [j_prev, j_cur] (chord prev -> cur), any new
            tot = C.T[:, :, None] + T                                  # [j_prev, j_cur, j_new]
            a = np.argmin(tot, axis=0)                                 # [j_cur, j_new]
            C = np.take_along_axis(tot, a[None], axis=0)[0].T + Nc[k + 1][:, None]   # [j_new, j_cur]
            args.append(a.T)                                           # [j_new, j_cur] -> j_prev
        jn, jc = np.unravel_index(int(np.argmin(C)), C.shape)
        best = float(C[jn, jc])
        path = [jn, jc]
        for a in reversed(args):
            jp = a[path[-2], path[-1]]
            path.append(jp)
        path = np.array(path[::-1])                                    # coarse lateral indices (in Ej)
        e_c = Ej[path]
        blocked_s = None
        if best >= BIG / 2:                                            # first coarse station that is invalid or too sharp
            for k in range(ka + 1, M):
                bad_node = Nc[k][path[k]] >= BIG / 2
                bad_turn = False
                if 1 <= k - 1 < M - 1 and k - 1 >= ka:
                    den = max(1.0 - kc[k - 1] * e_c[k - 1], 0.3)
                    kap = kc[k - 1] / den + (e_c[k] - 2 * e_c[k - 1] + e_c[k - 2]) / dsc ** 2 / den ** 2
                    bad_turn = abs(kap) > self.kappa_dp
                if bad_node or bad_turn:
                    blocked_s = float(s_st[ck[k]] - (dsc if bad_turn else 0.0))
                    break
        e_f = np.interp(np.arange(n), ck, e_c)
        idx = np.clip(np.round((e_f - E[0]) / self.de).astype(int), 0, len(E) - 1)
        for i in range(n):                                             # snap to a free node next to the coarse path
            if invalid[i, idx[i]]:
                for d in (1, -1, 2, -2, 3, -3):
                    j = idx[i] + d
                    if 0 <= j < len(E) and not invalid[i, j]:
                        idx[i] = j
                        break
        if blocked_s is not None:
            i_b = int(np.clip(round((blocked_s - s_st[0]) / ds), ia + 1, n - 1))
            idx[i_b:] = idx[i_b - 1]
        return idx, blocked_s

    def _previous(self, s_st, e_anchor):
        """The previous plan's offsets at these stations (and where it covers them).  Ignored when the anchor has moved
        more than 0.3 m sideways from it (ball lost / re-acquired: a new situation)."""
        n = len(s_st)
        if self.prev is None:
            return np.zeros(n), np.zeros(n, bool)
        ps, pe = self.prev
        rel = (s_st - ps[0]) % self.L
        has = rel <= ps[-1] - ps[0]
        e_prev = np.interp(rel, ps - ps[0], pe)
        if not has[self.i_anchor] or abs(e_prev[self.i_anchor] - e_anchor) > 0.3:
            return np.zeros(n), np.zeros(n, bool)
        return e_prev, has

    def _interp_base(self, arr, s):
        return np.interp(np.asarray(s) % self.L, self.base.s, arr, period=self.L)

    def _blocked_intervals(self, s_st, obstacles, t, s_anchor, v, margin=None):
        """Per station: list of (e_lo, e_hi) lateral intervals the ball path must avoid."""
        margin = self.margin if margin is None else margin
        c = self.c - self.margin + margin
        n = len(s_st)
        out = [[] for _ in range(n)]
        v_eff = max(v, self.v_floor)
        rel = (s_st - s_anchor)
        t_st = t + np.maximum(rel, 0.0) / v_eff
        ang = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        dwell = (self.front_ext + self.rear_ext) / v_eff                  # how long the car body takes to pass a point
        for o in obstacles:
            if o.dynamic:
                # occupied while the car body is alongside: from dyn_time_pad before the ball arrives until the rear has
                # passed; positions from a wall-reflecting prediction (a patrolling obstacle turns round at a wall)
                times = np.unique(np.round(t_st, 1))
                times = times[times <= t + self.dyn_horizon]
                if not len(times):
                    continue
                grid = np.arange(t, times.max() + dwell + 0.2, 0.2)
                cen = self._predict_centers(o, t, grid)
                base_out = self._outline(o, t) - o.center(t)
                samples = []
                for tt in times:
                    win = (grid >= tt - self.dyn_time_pad) & (grid <= tt + dwell)
                    if not win.any():
                        continue
                    samples.append((tt, (cen[win][:, None, :] + base_out[None]).reshape(-1, 2)))
            else:
                samples = [(None, self._outline(o, t))]
            for tt, pts in samples:
                s_o, e_o = self.base.to_frenet(pts)
                ds_o = (s_o - s_st[0]) % self.L
                if ds_o.max() - ds_o.min() > self.L / 2:            # straddles the loop seam: unlikely in a 7 m window
                    continue
                smin, smax = ds_o.min() + s_st[0], ds_o.max() + s_st[0]
                emin, emax = e_o.min() - c, e_o.max() + c
                sel = (s_st >= smin - self.front_ext - margin) & (s_st <= smax + self.rear_ext + margin)
                if tt is not None:
                    sel &= np.abs(np.round(t_st, 1) - tt) < 0.051
                for i in np.flatnonzero(sel):
                    out[i].append((emin, emax))
        return out

    def _predict_centers(self, o, t, times, dt=0.1):
        """Centre of a moving obstacle at `times` (>= t): constant velocity from its state at t, reflected off the walls."""
        c, v = o.center(t).astype(float), o.velocity(t).astype(float)
        r = o.bound_radius
        T = np.arange(t, max(float(np.max(times)), t) + dt, dt)
        out = np.empty((len(T), 2))
        for k in range(len(T)):
            out[k] = c
            nxt = c + v * dt
            if self.walls is not None and float(self.walls.dist(nxt[0], nxt[1])) < r + 0.02:
                gx, gy = self.walls.grad(nxt[0], nxt[1])
                g = np.array([float(gx), float(gy)])
                gn = np.hypot(*g)
                if gn > 1e-9:
                    g /= gn
                    if v @ g < 0.0:
                        v = v - 2.0 * (v @ g) * g
                        nxt = c + v * dt
            c = nxt
        idx = np.clip(np.round((np.asarray(times) - t) / dt).astype(int), 0, len(T) - 1)
        return out[idx]

    @staticmethod
    def _outline(o, t):
        if o.kind == 'circle':
            c = o.center(t)
            a = np.linspace(0, 2 * math.pi, 12, endpoint=False)
            return np.column_stack([c[0] + o.radius * np.cos(a), c[1] + o.radius * np.sin(a)])
        return o.corners(t)[:-1]

    # ------------------------------------------------------------------ QP
    def _build_qp(self):
        import cvxpy as cp
        n, ds = self.n, self.ds
        e = cp.Variable(n)
        sk = cp.Variable(n - 2, nonneg=True)
        self.p_lo, self.p_hi = cp.Parameter(n), cp.Parameter(n)
        # curvature of the offset path: kappa/(1 - kappa e) + e''/(1 - kappa e)^2, linearised around the DP solution:
        # c0 + c1 e + a e''  (c0, c1, a are parameters)
        self.p_kc0, self.p_kc1 = cp.Parameter(n - 2), cp.Parameter(n - 2)
        self.p_ka = cp.Parameter(n - 2, nonneg=True)
        # anchor cost sum_i w_i (e_i - a_i)^2 written as ||sqrt(w) e - sqrt(w) a||^2 so the problem is DPP (compiled once)
        self.p_anchor_sw = cp.Parameter(n, nonneg=True)            # sqrt(w)
        self.p_anchor_swe = cp.Parameter(n)                         # sqrt(w) * a
        self.p_kcap = cp.Parameter(n - 2, nonneg=True)
        kap = self.p_kc0 + cp.multiply(self.p_kc1, e[1:-1]) + cp.multiply(self.p_ka, e[2:] - 2 * e[1:-1] + e[:-2]) / ds ** 2
        w = self.w
        cost = (w['offset'] * cp.sum_squares(e) * ds + w['curv'] * cp.sum_squares(kap) * ds
                + w['dcurv'] * cp.sum_squares(kap[1:] - kap[:-1]) / ds + w['kcap'] * cp.sum(sk)
                + cp.sum_squares(cp.multiply(self.p_anchor_sw, e) - self.p_anchor_swe))
        cons = [e >= self.p_lo, e <= self.p_hi, kap <= self.p_kcap + sk, kap >= -self.p_kcap - sk]
        prob = cp.Problem(cp.Minimize(cost), cons)
        assert prob.is_dpp()
        self._qp = (prob, e, sk)

    # ------------------------------------------------------------------ main
    def plan(self, s_anchor, e_anchor, heading_err, obstacles, t, v=0.5, s_target=None):
        """s_anchor/e_anchor: base-path Frenet position of the point the path must start from (the ball, or the car's
        scoop when the ball is far); heading_err: car heading minus path heading there.
        Returns dict(e, s, blocked_s, ok, kappa_max, tight, ...).

        First with the nominal margins; if that is blocked, again with the margins scaled by tight_scale (the plan is then
        'tight' and the controller slows down).  Only if that is blocked too is the passage reported as blocked."""
        out = self._plan_once(s_anchor, e_anchor, heading_err, obstacles, t, v, s_target, 1.0)
        out['tight'] = False
        if out['blocked_s'] is not None and self.tight_scale < 1.0:
            tight = self._plan_once(s_anchor, e_anchor, heading_err, obstacles, t, v, s_target, self.tight_scale)
            if tight['blocked_s'] is None or self._dist(s_anchor, tight['blocked_s']) > self._dist(s_anchor, out['blocked_s']) + 0.3:
                tight['tight'] = True
                out = tight
        return out

    def _dist(self, s_from, s_to):
        return (s_to - s_from) % self.L

    def _plan_once(self, s_anchor, e_anchor, heading_err, obstacles, t, v, s_target, scale):
        n, ds = self.n, self.ds
        s_st = s_anchor - self.back + ds * np.arange(n)
        lo = self._interp_base(self.lo_w, s_st)
        hi = self._interp_base(self.hi_w, s_st)
        # the car body spans the path from rear_ext behind the ball to front_ext ahead of it: its lateral room at a
        # station is the intersection of the wall bounds over that stretch
        nr, nf = int(math.ceil(self.rear_ext / ds)), int(math.ceil(self.front_ext / ds))
        s_ext = s_st[0] - nr * ds + ds * np.arange(n + nr + nf)
        lo_x, hi_x = self._interp_base(self.lo_w, s_ext), self._interp_base(self.hi_w, s_ext)
        win = nr + nf + 1
        lo = np.max(np.lib.stride_tricks.sliding_window_view(lo_x, win), axis=1)
        hi = np.min(np.lib.stride_tricks.sliding_window_view(hi_x, win), axis=1)
        kref = self._interp_base(self.base.kappa, s_st)
        blocked = self._blocked_intervals(s_st, obstacles, t, s_anchor, v, margin=self.margin * scale)
        heading_mode = self.wall_heading and self.discs is not None and self.walls is not None
        static = [o for o in obstacles if not o.dynamic] if (heading_mode and self.obs_heading) else []
        # heading mode: static obstacles are checked with the footprint per heading (like the walls); only the moving
        # ones stay as lateral intervals (their prox cost below still uses all intervals)
        blocked_hard = self._blocked_intervals(s_st, [o for o in obstacles if o.dynamic], t, s_anchor, v,
                                               margin=self.margin * scale) if (heading_mode and self.obs_heading) else blocked
        E = self.e_grid
        node = self.w['offset'] * E[None, :] ** 2 * np.ones((n, 1))
        if self.discs is not None and self.walls is not None:
            wall_bad = self._wall_clearance(s_st, self.wall_margin * scale) < 0.0
        else:
            wall_bad = (E[None, :] < lo[:, None]) | (E[None, :] > hi[:, None])
        node = node + np.where(wall_bad, BIG, 0.0)
        obs_bad = np.zeros((n, len(E)), bool)
        for i, iv in enumerate(blocked):
            for (a, b) in iv:
                gap = np.maximum(a - E, E - b)                      # > 0 outside the interval
                node[i] += self.w['prox'] * np.maximum(0.0, self.prox_buffer - np.where(gap > 0, gap, 0.0)) ** 2 * (gap > 0)
        for i, iv in enumerate(blocked_hard):
            for (a, b) in iv:
                obs_bad[i] |= (E >= a) & (E <= b)
        node = node + np.where(obs_bad, BIG, 0.0)
        ia = self.i_anchor
        node[ia] += self.w['anchor'] * (E - e_anchor) ** 2
        node[:ia] *= 0.05                                           # behind the anchor: hardly matters
        # stay with the previous plan's choice where the costs are close (no flip-flopping between sides)
        e_prev, has_prev = self._previous(s_st, e_anchor)
        node[ia:] += np.where(has_prev[ia:, None], self.w_cons * (E[None, :] - e_prev[ia:, None]) ** 2, 0.0)
        it = None
        if s_target is not None:
            d_t = (s_target - s_st[0]) % self.L
            if d_t <= (n - 1) * ds:
                it = int(round(d_t / ds))
                node[it] += self.w['target'] * E ** 2
        invalid = obs_bad | wall_bad
        if self.dp_order == 2:
            wall_h = None
            if heading_mode:
                wm, om = self.wall_margin * scale, self.margin * scale
                wall_h = np.stack([self._wall_clearance(s_st, wm, dpsi=h, obstacles=static, obs_margin=om, t=t) < 0.0
                                   for h in self.h_bins], axis=2)              # (n, m, H)
                node = node - np.where(wall_bad, BIG, 0.0)                    # walls are checked per transition instead
                invalid = obs_bad
            idx, blocked_s = self._dp2(node, invalid, s_st, kref, ia, heading_err, wall_h=wall_h, it=it)
            if wall_h is not None:
                # wall mask for the corridor / QP: every offset at a station with the chosen path's heading there
                e_c = E[idx]
                kk = np.interp(np.asarray(s_st) % self.L, self.base.s, self.base.kappa, period=self.L)
                nb = max(1, int(round(self.dp2_ds / ds)))
                chord = (e_c - np.concatenate([np.full(nb, e_c[0]), e_c[:-nb]])) / (nb * ds)
                dpsi = np.arctan(chord / np.maximum(1.0 - kk * e_c, 0.3))
                wall_bad = self._wall_clearance(s_st, self.wall_margin * scale, dpsi=dpsi[:, None], obstacles=static,
                                                obs_margin=self.margin * scale, t=t) < 0.0
                invalid = obs_bad | wall_bad
            e_dp = E[idx]
            bad = invalid[np.arange(n), idx]
        else:
            # forward DP
            cost = node[0].copy()
            arg = np.zeros((n, len(E)), int)
            for i in range(1, n):
                tot = cost[:, None] + self.edge
                arg[i] = np.argmin(tot, axis=0)
                cost = tot[arg[i], np.arange(len(E))] + node[i]
            j = int(np.argmin(cost))
            idx = np.zeros(n, int)
            idx[-1] = j
            for i in range(n - 1, 0, -1):
                idx[i - 1] = arg[i, idx[i]]
            e_dp = E[idx]
            bad = invalid[np.arange(n), idx]
            blocked_s = None
            hit = np.flatnonzero(bad[ia + 1:])
            if len(hit):
                i_block = ia + 1 + int(hit[0])
                blocked_s = float(s_st[i_block])
        # corridor around the DP path
        qlo, qhi = np.empty(n), np.empty(n)
        valid = ~(obs_bad | wall_bad)
        for i in range(n):
            if bad[i]:
                qlo[i], qhi[i] = e_dp[i] - 0.02, e_dp[i] + 0.02
                continue
            j0 = j1 = idx[i]                                       # the run of valid nodes around the DP choice
            while j0 > 0 and valid[i, j0 - 1]:
                j0 -= 1
            while j1 < len(E) - 1 and valid[i, j1 + 1]:
                j1 += 1
            a, b = E[j0], E[j1]
            for (u, w_) in blocked_hard[i]:                         # exact obstacle edges inside the grid cell
                if w_ < e_dp[i]:
                    a = max(a, w_)
                elif u > e_dp[i]:
                    b = min(b, u)
            qlo[i], qhi[i] = min(a, e_dp[i]), max(b, e_dp[i])
        if blocked_s is not None:                                   # beyond the block: hold the last free offset
            i_block = int(round((blocked_s - s_st[0]) / ds))
            qlo[i_block:], qhi[i_block:] = qlo[i_block - 1], qhi[i_block - 1]
            e_dp[i_block:] = e_dp[i_block - 1]
        if self._qp is None:
            self._build_qp()
        prob, e_var, sk = self._qp
        self.p_lo.value, self.p_hi.value = qlo, qhi
        k_in, e_in = kref[1:-1], e_dp[1:-1]
        den = np.maximum(1.0 - k_in * e_in, 0.3)
        self.p_kc0.value = k_in / den - (k_in / den) ** 2 * e_in
        self.p_kc1.value = (k_in / den) ** 2
        self.p_ka.value = 1.0 / den ** 2
        aw = np.full(n, 1e-6)                                      # strictly positive: constant QP sparsity
        ae = np.zeros(n)
        aw[ia] = self.w['anchor']
        ae[ia] = e_anchor
        # heading at the anchor: the offset slope there is tan(heading error)
        slope = math.tan(float(np.clip(heading_err, -0.6, 0.6)))
        if ia + 1 < n:
            aw[ia + 1] = self.w['anchor'] * 0.5
            ae[ia + 1] = e_anchor + slope * ds
        if it is not None:
            aw[it] += self.w['target']
        wc = np.where(has_prev, self.w_cons * ds, 0.0)
        wc[:ia + 2] = 0.0
        ae = (aw * ae + wc * e_prev) / (aw + wc)
        aw = aw + wc
        self.p_anchor_sw.value = np.sqrt(aw)
        self.p_anchor_swe.value = np.sqrt(aw) * ae
        kcap = np.full(n - 2, self.kappa_max)
        if self.yaw_rate_max > 0:
            # what the car can follow with the ball held at its current speed (yaw rate <= w_max): limit the curvature a
            # dodge ADDS to the base path over the stretch covered in the next `speed_window` seconds
            near = (s_st[1:-1] - s_anchor) < max(v, 0.3) * self.speed_window
            w_cap = self.yaw_rate_max
            if self.lat_tan > 0 and self.hold_decel > 0:                 # V notch: w^2 x_b + tan(a) v w <= hold budget
                vv, xb = max(v, 0.3), max(self.x_b, 1e-6)
                w_cap = min(w_cap, 0.9 * (-self.lat_tan * vv + math.sqrt((self.lat_tan * vv) ** 2
                                                                       + 4.0 * xb * self.hold_decel)) / (2.0 * xb))
            lim = np.maximum(w_cap / max(v, 0.3), np.abs(kref[1:-1]) + 0.1)
            kcap = np.where(near, np.minimum(kcap, lim), kcap)
        self.p_kcap.value = kcap
        ok = True
        try:
            prob.solve(solver='CLARABEL')         # OSQP needs ~7000 iterations on this ill-conditioned QP
            e_sol = e_var.value
            if prob.status not in ('optimal', 'optimal_inaccurate') or e_sol is None or not np.all(np.isfinite(e_sol)):
                raise RuntimeError(prob.status)
        except Exception:
            ok = False
            k = np.ones(5) / 5
            e_sol = np.convolve(np.r_[np.full(2, e_dp[0]), e_dp, np.full(2, e_dp[-1])], k, mode='valid')
        e_in = np.asarray(e_sol, float)[1:-1]
        den = np.maximum(1.0 - kref[1:-1] * e_in, 0.3)
        kap = kref[1:-1] / den + np.diff(e_sol, 2) / ds ** 2 / den ** 2
        if ok:
            self.prev = (s_st.copy(), np.asarray(e_sol, float).copy())
        return dict(s=s_st, e=np.asarray(e_sol, float), e_dp=e_dp, lo=qlo, hi=qhi, blocked_s=blocked_s, ok=ok,
                    kappa_max=float(np.max(np.abs(kap))), n_blocked_iv=sum(len(b) > 0 for b in blocked))

    def build_path(self, plan, taper=1.5):
        """Base path with the planned stretch offset sideways: array (N, 4) x, y, yaw, curvature for PathRef."""
        base = self.base
        s_st, e = plan['s'], plan['e']
        s0 = s_st[0]
        rel = (base.s - s0) % self.L
        span = s_st[-1] - s0
        off = np.zeros(len(base.s))
        inwin = rel <= span
        off[inwin] = np.interp(rel[inwin], s_st - s0, e)
        tail = (rel > span) & (rel <= span + taper)
        off[tail] = e[-1] * (1.0 - (rel[tail] - span) / taper)
        head = (rel > self.L - taper)                                   # blend in before the window too
        off[head] = e[0] * (1.0 - (self.L - rel[head]) / taper)
        xy = base.xy + off[:, None] * base.normal
        yaw, kappa = base.yaw.copy(), base.kappa.copy()
        mod = np.flatnonzero(np.abs(off) > 1e-9)
        if len(mod):
            nxt, prv = np.roll(xy, -1, 0), np.roll(xy, 1, 0)
            tng = nxt - prv
            yaw_new = np.arctan2(tng[:, 1], tng[:, 0])
            d1 = np.hypot(*(nxt - xy).T)
            d0 = np.hypot(*(xy - prv).T)
            yaw_n, yaw_p = np.arctan2(*(nxt - xy).T[::-1]), np.arctan2(*(xy - prv).T[::-1])
            k_new = np.angle(np.exp(1j * (yaw_n - yaw_p))) / np.maximum(0.5 * (d0 + d1), 1e-6)
            ring = np.unique(np.concatenate([(mod + d) % len(xy) for d in (-2, -1, 0, 1, 2)]))
            yaw[ring], kappa[ring] = yaw_new[ring], k_new[ring]
        return np.column_stack([xy, yaw, kappa])
