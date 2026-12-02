#!/usr/bin/env python3
"""Identify the car's command latency and actuator lags: cmd_delay, speed_tau, steer_tau (and the effective wheelbase).

How much they matter: the controller predicts the car over cmd_delay + lags (ActuatorModel, `lead`), and with the FAST
settings `mpc_lag_comp` leads the speed loop by speed_tau.  Errors of ~30 % change little at 0.5-1 m/s; at higher speed a
wrong speed_tau makes the car brake too late / too early with the ball (ball lost or slow).  So: worth one 2-minute run.

Live (on the car, ROS 2; the car base, VESC, joystick and particle filter running; ~8 m of clear straight floor ahead):
    python3 scripts/identify_actuators.py record --out act1.csv
  * the script publishes on /drive (the autonomous input of the ackermann mux);
  * HOLD THE DEADMAN for the whole run (~16 s).  Releasing it stops the car (and spoils that run: just repeat);
  * sequence: speed steps 0 -> 1.0 -> 0.5 m/s, then steering steps +-0.15 rad at 0.6 m/s, then a stop.
    --speed / --steer scale it (keep the steps moderate: the car drives ~8 m and swerves ~0.3 m);
  * records the commands, /odom (VESC speed) and /pf/pose/odom (pose -> yaw rate) to the CSV, then runs the fit.
  Run it 2-3 times and use the medians.

Offline:
    python3 scripts/identify_actuators.py fit act1.csv act2.csv ...      # fit recorded runs
    python3 scripts/identify_actuators.py selftest                       # simulated car with known values

Fit:
  speed     v' = (v_cmd(t - d_v) - v) / speed_tau   (first-order loop after a dead time d_v; VESC speed from /odom)
  steering  delta' = (steer_cmd(t - d_s) - delta) / steer_tau,  yaw rate r = v tan(delta) / L_eff  (yaw rate from the
            particle-filter heading; L_eff absorbs a servo gain error: if L_eff differs from the tape-measured wheelbase,
            the servo turns less/more than commanded -- fix the servo gain (VESC steering_angle_to_servo_gain) or use L_eff
            as `wheelbase`)
  cmd_delay = d_v; steer_tau is fitted with d_s = d_v (same /drive -> VESC path; a free d_s trades off against
  steer_tau).  Grid search over the delays/taus, least
  squares for 1/L_eff.
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np

COLS = ('t', 'v_cmd', 'steer_cmd', 'v_odom', 'x', 'y', 'yaw')


def sequence(speed=1.0, steer=0.15, v_steer=0.6):
    """(t_start, v_cmd, steer_cmd) segments."""
    return [(0.0, 0.0, 0.0), (1.0, speed, 0.0), (4.0, 0.5 * speed, 0.0), (6.5, v_steer, 0.0),
            (8.5, v_steer, steer), (9.7, v_steer, -steer), (10.9, v_steer, steer), (12.1, v_steer, 0.0),
            (13.5, 0.0, 0.0), (16.0, None, None)]


def command_at(seq, t):
    cur = seq[0]
    for seg in seq:
        if seg[0] <= t:
            cur = seg
    return cur[1], cur[2]


# ------------------------------------------------------------------ fitting
def first_order(t, u, delay, tau, x0):
    """x' = (u(t - delay) - x)/tau on the sample times t (u sampled at t, zero-order hold)."""
    x = np.empty_like(t)
    x[0] = x0
    td = t - delay
    idx = np.clip(np.searchsorted(t, td, side='right') - 1, 0, len(t) - 1)
    ud = np.where(td >= t[0], u[idx], u[0])
    for k in range(1, len(t)):
        h = t[k] - t[k - 1]
        x[k] = x[k - 1] + (1.0 - math.exp(-h / max(tau, 1e-4))) * (ud[k - 1] - x[k - 1])
    return x


def fit_speed(t, v_cmd, v):
    best = None
    for d in np.arange(0.0, 0.31, 0.01):
        for tau in np.arange(0.03, 1.0, 0.01):
            e = float(np.mean((first_order(t, v_cmd, d, tau, v[0]) - v) ** 2))
            if best is None or e < best[0]:
                best = (e, d, tau)
    return dict(delay=best[1], tau=best[2], rms=math.sqrt(best[0]))


def steer_window(t, s_cmd, v_cmd):
    """Indices of the steering part of the run: from 1.5 s before the first steering step (constant speed by then) to
    1.4 s after the last one, while a forward speed is commanded.  Only this part carries steering information; over
    the whole run a small steering trim integrates into a heading ramp during the straight speed steps that swamps
    the +-steer zigzag (the bug behind steer_tau = 0.49 / wheelbase = inf of E27)."""
    nz = np.flatnonzero(np.abs(s_cmd) > 1e-6)
    if len(nz) == 0:
        return np.arange(len(t))
    t0, t1 = t[nz[0]] - 1.5, t[nz[-1]] + 1.4
    w = np.flatnonzero((t >= t0) & (t <= t1) & (v_cmd > 1e-3))
    return w if len(w) > 20 else np.arange(len(t))


def fit_steer(t, s_cmd, v, yaw, delays=None, window=None):
    """Fit in the heading domain (no differentiation: a smoothed yaw rate biases the delay):
        yaw(t) - yaw(t0) = (1/L) * integral v tan(delta) + c * integral v + y0
    on the steering window.  c = trim / L absorbs a constant steering offset (servo centre / trim, a mis-aligned
    wheel, a pose heading drift), which the previous version did not model (one degree of trim made the fit return
    wheelbase = inf).  Least squares for (1/L, c, y0) at every (delay, tau) of the grid."""
    w = np.arange(len(t)) if window is None else window
    t, s_cmd, v, yaw = t[w], s_cmd[w], v[w], yaw[w]
    y = np.unwrap(yaw) - yaw[0]
    h = np.diff(t, prepend=t[0])
    psi = np.cumsum(v * h)
    best = None
    for d in (np.arange(0.0, 0.31, 0.01) if delays is None else delays):
        for tau in np.arange(0.01, 0.5, 0.01):
            delta = first_order(t, s_cmd, d, tau, 0.0)
            phi = np.cumsum(v * np.tan(delta) * h)
            A = np.column_stack([phi, psi, np.ones_like(phi)])
            coef, *_ = np.linalg.lstsq(A, y, rcond=None)
            e = float(np.mean((A @ coef - y) ** 2))
            if best is None or e < best[0]:
                best = (e, d, tau, coef)
    k, c = float(best[3][0]), float(best[3][1])
    # observed heading swing vs the one the nominal 0.33 m wheelbase predicts (a pose that does not follow the car,
    # or steering that does not reach the wheels, shows up here)
    delta = first_order(t, s_cmd, best[1], best[2], 0.0)
    phi = np.cumsum(v * np.tan(delta) * h)
    resid = y - c * psi
    swing_obs = float(np.ptp(resid)) if len(resid) else 0.0
    swing_nom = float(np.ptp(phi / 0.33)) if len(phi) else 0.0
    return dict(delay=best[1], tau=best[2], wheelbase_eff=1.0 / k if k > 1e-6 else math.inf,
                trim=(c / k) if k > 1e-6 else math.nan, rms=math.sqrt(best[0]),
                swing_ratio=swing_obs / swing_nom if swing_nom > 1e-6 else math.nan)


def load(fn):
    with open(fn) as f:
        rows = [r for r in csv.DictReader(f)]
    return {c: np.array([float(r[c]) for r in rows]) for c in COLS}


def fit(data, quiet=False):
    t = data['t'] - data['t'][0]
    # resample to 100 Hz (messages arrive at different rates)
    tg = np.arange(0.0, t[-1], 0.01)
    g = {c: np.interp(tg, t, data[c]) for c in ('v_odom', 'x', 'y')}
    i = np.clip(np.searchsorted(t, tg, side='right') - 1, 0, len(t) - 1)
    g.update(v_cmd=data['v_cmd'][i], steer_cmd=data['steer_cmd'][i])    # commands are steps: hold, do not interpolate
    g['yaw'] = np.interp(tg, t, np.unwrap(data['yaw']))
    sp = fit_speed(tg, g['v_cmd'], g['v_odom'])
    win = steer_window(tg, g['steer_cmd'], g['v_cmd'])
    free = fit_steer(tg, g['steer_cmd'], g['v_odom'], g['yaw'], window=win)
    # servo and motor get the same /drive message through the VESC: one delay.  The speed step identifies it better
    # (the heading fit trades delay against steer_tau), so steer_tau is fitted with the speed delay
    st = fit_steer(tg, g['steer_cmd'], g['v_odom'], g['yaw'], delays=[sp['delay']], window=win)
    # pose update rate in the steering window: a particle filter that publishes rarely (or a stale pose) makes the
    # heading look as if it did not respond
    tw = t[(t >= tg[win[0]]) & (t <= tg[win[-1]])]
    yw = data['yaw'][(t >= tg[win[0]]) & (t <= tg[win[-1]])]
    pose_rate = (np.count_nonzero(np.diff(yw) != 0) / max(tw[-1] - tw[0], 1e-6)) if len(tw) > 1 else 0.0
    out = dict(cmd_delay=sp['delay'], speed_delay=sp['delay'], steer_delay=free['delay'], steer_lag_total=free['delay'] + free['tau'],
               speed_tau=sp['tau'], steer_tau=st['tau'], wheelbase_eff=st['wheelbase_eff'],
               speed_rms=sp['rms'], yaw_rate_rms=st['rms'], steer_trim=st['trim'], swing_ratio=st['swing_ratio'],
               pose_rate=pose_rate)
    if not quiet:
        print('  speed: delay %.2f s, speed_tau %.2f s (fit rms %.3f m/s) | steering: delay %.2f s, steer_tau %.2f s, '
              'effective wheelbase %.3f m (heading fit rms %.3f rad), steering trim %+.3f rad (%+.1f deg)'
              % (sp['delay'], sp['tau'], sp['rms'], st['delay'], st['tau'], st['wheelbase_eff'], st['rms'], st['trim'],
                 math.degrees(st['trim']) if math.isfinite(st['trim']) else math.nan))
        print('          checks: heading swing %.0f %% of the 0.33 m prediction, pose updates %.0f Hz in the steering window'
              % (100 * st['swing_ratio'], pose_rate))
        if not (0.5 < st['swing_ratio'] < 2.0):
            print('          WARNING: the heading hardly followed the steering steps: is /pf/pose/odom updating (rate above)? '
                  'do the wheels turn when /drive steers (ackermann mux / deadman)? The steering values of this run are not valid.')
        if pose_rate < 15:
            print('          WARNING: the pose updated only %.0f times per second: the steering fit is unreliable' % pose_rate)
    return out


def report(results):
    med = {k: float(np.median([r[k] for r in results])) for k in results[0]}
    print('median of %d run(s):  cmd_delay %.2f   speed_tau %.2f   steer_tau %.2f   (effective wheelbase %.3f m)'
          % (len(results), med['cmd_delay'], med['speed_tau'], med['steer_tau'], med['wheelbase_eff']))
    print('-> config/ball.yaml (ball_push_node):  cmd_delay: %.2f   speed_tau: %.2f   steer_tau: %.2f   lead: %.2f'
          % (med['cmd_delay'], med['speed_tau'], med['steer_tau'], med['cmd_delay'] + med['steer_tau']))
    if abs(med['speed_delay'] - med['steer_delay']) > 0.05:
        print('   note: a free steering fit gives delay %.2f s (vs %.2f): check the servo; total steering lag %.2f s'
              % (med['steer_delay'], med['speed_delay'], med['steer_lag_total']))
    print('   steering trim (constant offset): %+.3f rad = %+.1f deg  (|trim| > ~0.5 deg: the car drifts sideways when '
          'commanded straight; recentre the servo: VESC steering_angle_to_servo_offset)' % (med['steer_trim'], math.degrees(med['steer_trim'])))
    print('   effective wheelbase vs the measured 0.33 m: %+.0f %%  (> ~10 %%: the servo turns less than commanded; '
          'recalibrate the servo gain or set wheelbase to the effective value)' % (100 * (med['wheelbase_eff'] / 0.33 - 1)))
    return med


# ------------------------------------------------------------------ selftest (no hardware)
def selftest():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from ball_dribble.physics import Car, CarParams
    rng = np.random.default_rng(0)
    ok = True
    cases = [(dict(cmd_latency=0.10, speed_tau=0.25, steer_tau=0.08, wheelbase=0.33), 0.0),
             (dict(cmd_latency=0.06, speed_tau=0.40, steer_tau=0.12, wheelbase=0.40), 0.0),
             # steering trim of +-1.1 deg: the E27 runs (the old whole-run fit gave steer_tau 0.49 / wheelbase inf here)
             (dict(cmd_latency=0.06, speed_tau=0.19, steer_tau=0.08, wheelbase=0.33), -0.02),
             (dict(cmd_latency=0.06, speed_tau=0.19, steer_tau=0.12, wheelbase=0.33), 0.02)]
    for true, trim in cases:
        car = Car((0.0, 0.0, 0.0), CarParams(steer_rate=20.0, **true))
        seq = sequence()
        rows, dt, k = [], 0.002, 0
        while k * dt < seq[-1][0]:
            t = k * dt
            if k % 10 == 0:                                       # 50 Hz commands
                vc, sc = command_at(seq, t)
                car.command(t, vc, sc + trim)
            car.step(t, dt)
            k += 1
            t = k * dt
            if k % 12 == 0:                                       # ~40 Hz odom, noisy
                rows.append((t, vc, sc, car.v + rng.normal(0, 0.01), car.x + rng.normal(0, 0.003), car.y + rng.normal(0, 0.003),
                             car.yaw + rng.normal(0, 0.003)))
        a = np.array(rows)
        res = fit({c: a[:, i] for i, c in enumerate(COLS)}, quiet=True)
        good = (abs(res['cmd_delay'] - true['cmd_latency']) < 0.03 and abs(res['speed_tau'] / true['speed_tau'] - 1) < 0.2
                and abs(res['steer_tau'] - true['steer_tau']) < 0.04 and abs(res['wheelbase_eff'] / true['wheelbase'] - 1) < 0.08
                and abs(res['steer_trim'] - trim) < 0.005)
        ok &= good
        print('true %s trim %+.2f -> fit delay %.2f speed_tau %.2f steer_tau %.2f wheelbase %.3f trim %+.3f  %s'
              % (true, trim, res['cmd_delay'], res['speed_tau'], res['steer_tau'], res['wheelbase_eff'], res['steer_trim'],
                 'OK' if good else 'BAD'))
    print('SELFTEST', 'PASSED' if ok else 'FAILED')
    return 0 if ok else 1


# ------------------------------------------------------------------ live recording (ROS 2)
def record(a):
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    seq = sequence(a.speed, a.steer, a.v_steer)

    class Rec(Node):
        def __init__(self):
            super().__init__('identify_actuators')
            self.pub = self.create_publisher(AckermannDriveStamped, a.drive_topic, 1)
            self.v, self.pose, self.rows = None, None, []
            self.create_subscription(Odometry, a.speed_topic, self.on_speed, qos_profile_sensor_data)
            self.create_subscription(Odometry, a.pose_topic, self.on_pose, qos_profile_sensor_data)
            self.cmd = (0.0, 0.0)

        def on_speed(self, m):
            self.v = float(m.twist.twist.linear.x)
            self.log()

        def on_pose(self, m):
            q = m.pose.pose.orientation
            self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            self.log()

        def log(self):
            if self.v is not None and self.pose is not None and getattr(self, 't0', None) is not None:
                self.rows.append((time.monotonic() - self.t0, *self.cmd, self.v, *self.pose))   # list.append: thread-safe

        def send(self, v, s):
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.drive.speed, msg.drive.steering_angle = float(v), float(s)
            self.pub.publish(msg)

    rclpy.init()
    n = Rec()
    # spin in a background thread: the old loop (spin_once + sleep in the command loop) handled at most one message
    # per ~20 ms, below the combined /odom + /pf/pose/odom rate, so samples arrived late or were dropped
    import threading
    from rclpy.executors import MultiThreadedExecutor
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    print('HOLD THE DEADMAN NOW. Starting in 3 s (zero commands until then)...')
    t_wait = time.monotonic() + 3.0
    while time.monotonic() < t_wait:
        n.send(0.0, 0.0)
        time.sleep(0.02)
    if n.v is None or n.pose is None:
        print('no %s or %s messages: is the car base / particle filter running?' % (a.speed_topic, a.pose_topic))
        return 1
    n.t0 = time.monotonic()
    t_next = n.t0
    while True:
        t = time.monotonic() - n.t0
        if t >= seq[-1][0]:
            break
        v, s = command_at(seq, t)
        n.cmd = (v, s)
        n.send(v, s)
        t_next += 0.02                                            # 50 Hz commands
        time.sleep(max(0.0, t_next - time.monotonic()))
    for _ in range(20):
        n.send(0.0, 0.0)
        time.sleep(0.02)
    ex.shutdown(timeout_sec=1.0)
    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(n.rows)
    print('wrote %s (%d samples)' % (a.out, len(n.rows)))
    n.destroy_node()
    rclpy.try_shutdown()
    d = load(a.out)
    if np.max(d['v_odom']) < 0.5 * a.speed:
        print('the car hardly moved (max speed %.2f m/s): deadman not held? Not fitting.' % np.max(d['v_odom']))
        return 1
    report([fit(d)])
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('--out', default='actuators.csv')
    r.add_argument('--drive-topic', default='/drive')
    r.add_argument('--speed-topic', default='/odom')
    r.add_argument('--pose-topic', default='/pf/pose/odom')
    r.add_argument('--speed', type=float, default=1.0, help='first speed step [m/s]')
    r.add_argument('--steer', type=float, default=0.15, help='steering step [rad]')
    r.add_argument('--v-steer', type=float, default=0.6, help='speed during the steering steps [m/s]')
    f = sub.add_parser('fit')
    f.add_argument('files', nargs='+')
    sub.add_parser('selftest')
    a = ap.parse_args()
    if a.cmd == 'selftest':
        return selftest()
    if a.cmd == 'record':
        return record(a)
    res = []
    for fn in a.files:
        print(fn)
        res.append(fit(load(fn)))
    report(res)
    return 0


if __name__ == '__main__':
    sys.exit(main())
