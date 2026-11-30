#!/usr/bin/env python3
"""Measure the wall restitution (e_wall) of the ball with the car's camera.

Setup (car parked, motors off - the car frame is then a fixed frame):
  * park the car SQUARE to a straight wall (camera looking straight at it), 1.2-2 m away, so the ball's path to the
    wall, the bounce and ~1 m of the way back are all inside the camera's view (+-43 deg, 0.3-4 m).  The wall normal is
    then (-1, 0) in the car frame (the default); if the car is at an angle, give --normal;
  * start the camera and the detector:   ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
                                          ros2 run ball_dribble ball_detector_node --ros-args --params-file config/ball.yaml
  * record:   ros2 topic echo --csv /ball/position > bounce1.csv
  * roll the ball by hand into the wall at 0.8-1.5 m/s, 20-45 deg from straight-on; one bounce per file
    (stop the recording after the ball has come back ~1 m), repeat 5-10 times.

Usage:
  python3 calibrate_wall.py bounce1.csv bounce2.csv ...            # car square to the wall: normal (-1, 0)
  python3 calibrate_wall.py --normal -0.87 0.5 bounce*.csv         # other angle: wall normal in the car frame
                                                                   # (pointing out of the wall, towards the car)
  python3 calibrate_wall.py --estimate-normal bounce*.csv          # guess the normal from each bounce (less reliable)
  python3 calibrate_wall.py --selftest                             # check the method on simulated bounces

For each bounce: fits the incoming and outgoing legs with a constant rolling deceleration (samples within --gap s of the
impact are skipped: the detector is unreliable while the ball touches the wall), takes the velocities at the impact time,
and reports
  e_normal   = -(v_out . n) / (v_in . n)      the restitution used by the simulator and the kick predictor (e_wall)
  k_tangent  =  (v_out . t) / (v_in . t)      how much of the speed along the wall survives (1 = no friction/spin loss)
Roll the ball in at 20-45 deg from the normal (grazing bounces carry little normal speed and are less accurate) and speeds; the bounce is taken where the ball came
closest to the wall.  With --estimate-normal the normal is the direction of (v_out - v_in) instead (exact for a wall
without friction, noisy otherwise).
Put the median e_normal into BallParams.e_wall (simulator) and the kick planner; plan with a range around it.
CSV format: as calibrate_ball.py (ros2 topic echo --csv, or 3 columns t,x,y).
"""
import argparse
import math
import sys

import numpy as np


def load(fn):
    rows = []
    with open(fn) as f:
        for line in f:
            parts = [p.strip().replace('"', '') for p in line.strip().split(',')]
            try:
                if len(parts) >= 6:
                    # ROS 2 CSV:
                    # sec, nanosec, frame_id, x, y, z
                    sec = float(parts[0])
                    nsec = float(parts[1])
                    x, y, z = map(float, parts[-3:])
                    rows.append((sec + nsec * 1e-9, x, y))
                elif len(parts) == 5:
                    # Legacy numeric format:
                    # sec, nanosec, x, y, z
                    sec = float(parts[0])
                    nsec = float(parts[1])
                    x, y, z = map(float, parts[-3:])
                    rows.append((sec + nsec * 1e-9, x, y))
                elif len(parts) == 3:
                    # Simple format: t, x, y
                    rows.append(tuple(map(float, parts)))
            except ValueError:
                continue
    d = np.array(rows, float)
    if len(d):
        d = d[np.argsort(d[:, 0])]
        d[:, 0] -= d[0, 0]
    return d


def _leg_fit(t, p, t_eval, decel):
    """Straight-line fit p(t) = p_m + v_m (t - t_m) over the leg; velocity carried to t_eval with the rolling
    deceleration (the speed changes by decel * |t_eval - t_m| along the direction of motion).  Returns (v, p_m, v_m, t_m)."""
    if len(t) < 5:
        return None
    t_m = float(np.mean(t))
    c = [np.polyfit(t - t_m, p[:, k], 1) for k in range(2)]
    v_m, p_m = np.array([c[0][0], c[1][0]]), np.array([c[0][1], c[1][1]])
    sp = float(np.linalg.norm(v_m))
    if sp < 1e-6:
        return None
    sp_e = max(0.0, sp + decel * (t_m - t_eval))         # earlier than the leg: faster; later: slower
    return v_m / sp * sp_e, p_m, v_m, t_m


def analyse(d, gap=0.08, normal=None, min_speed=0.15, decel=0.35, leg=0.5):
    """One bounce. Returns dict or None (with a reason)."""
    if len(d) < 15:
        return None, 'too few samples (%d)' % len(d)
    t, p = d[:, 0], d[:, 1:3]
    # smooth velocity estimate to locate the bounce: largest change of direction between the windows before and after
    best, i_b = -1.0, None
    w = 0.12
    for i in range(len(t)):
        a = (t >= t[i] - w) & (t < t[i])
        b = (t > t[i]) & (t <= t[i] + w)
        if a.sum() < 3 or b.sum() < 3:
            continue
        va = (p[a][-1] - p[a][0]) / max(t[a][-1] - t[a][0], 1e-3)
        vb = (p[b][-1] - p[b][0]) / max(t[b][-1] - t[b][0], 1e-3)
        jump = float(np.linalg.norm(vb - va))
        if jump > best:
            best, i_b = jump, i
    if i_b is None:
        return None, 'no bounce found'
    t_b = t[i_b]
    if normal is not None:                     # known wall: the bounce is the sample closest to the wall
        nn = np.asarray(normal, float) / np.linalg.norm(normal)
        t_b = t[int(np.argmin(p @ nn))]
    sp = np.linalg.norm(np.gradient(p, t, axis=0), axis=1)
    moving = np.convolve(sp, np.ones(5) / 5, mode='same') > 0.08          # drop samples once the ball has stopped
    for _ in range(2):                                    # refine the impact time from the fitted legs
        m_in = (t < t_b - gap) & (t > t_b - gap - leg) & moving
        m_out = (t > t_b + gap) & (t < t_b + gap + leg) & moving
        fin = _leg_fit(t[m_in], p[m_in], t_b, decel)
        fout = _leg_fit(t[m_out], p[m_out], t_b, decel)
        if fin is None or fout is None:
            return None, 'not enough samples before/after the bounce (keep the bounce well inside the camera view)'
        if normal is None:
            break
        nn = np.asarray(normal, float) / np.linalg.norm(normal)
        # the legs meet at the wall: normal coordinate of the in-leg = that of the out-leg
        (_, pa, va, ta), (_, pb, vb, tb) = fin, fout
        den = float(va @ nn - vb @ nn)
        if abs(den) > 1e-6:
            t_new = (float(pb @ nn - pa @ nn) + float(va @ nn) * ta - float(vb @ nn) * tb) / den
            if abs(t_new - t_b) < 0.2:
                t_b = t_new
    v_in, v_out = fin[0], fout[0]
    if np.linalg.norm(v_in) < min_speed:
        return None, 'incoming speed %.2f m/s too low' % np.linalg.norm(v_in)
    n = np.asarray(normal, float) if normal is not None else (v_out - v_in)
    n = n / max(np.linalg.norm(n), 1e-9)
    if float(v_in @ n) >= 0:
        return None, 'incoming velocity does not point into the wall (wrong --normal?)'
    tng = np.array([-n[1], n[0]])
    e = -float(v_out @ n) / float(v_in @ n)
    vt_in = float(v_in @ tng)
    k_t = float(v_out @ tng) / vt_in if abs(vt_in) > 0.05 else float('nan')
    inc = math.degrees(math.atan2(abs(vt_in), -float(v_in @ n)))
    return dict(t_bounce=float(t_b), v_in=v_in, v_out=v_out, normal=n, e_normal=e, k_tangent=k_t, incidence_deg=inc,
                speed_in=float(np.linalg.norm(v_in)), n_in=int(m_in.sum()), n_out=int(m_out.sum())), None


def selftest():
    """Simulated bounces (the simulator's own wall model, camera-like noise and 30 Hz) -> the method must recover e."""
    sys.path.insert(0, __file__.rsplit('/scripts/', 1)[0])
    from ball_dribble.physics import BallParams, ball_step

    class Wall:                                   # straight wall x = 1.6 ahead of the car (normal -x)
        def dist(self, x, y):
            return np.abs(1.6 - np.asarray(x, float))

        def grad(self, x, y):
            return -np.ones_like(np.asarray(x, float)), np.zeros_like(np.asarray(y, float))

    rng = np.random.default_rng(0)
    errs = []
    for e_true in (0.45, 0.65, 0.85):
        for ang in (20, 40, 60):
            prm = BallParams(e_wall=e_true)
            sp, a = 1.3, math.radians(ang)
            v = np.array([sp * math.cos(a), sp * math.sin(a)])
            p = np.array([0.9, -0.45])
            rows, t = [], 0.0
            for k in range(int(2.5 / 0.002)):
                p, v, _ = ball_step(p, v, 0.002, prm, None, None, Wall())
                t += 0.002
                if k % 17 == 0:                    # ~30 Hz camera, 1 cm noise
                    rows.append((t, p[0] + rng.normal(0, 0.01), p[1] + rng.normal(0, 0.01)))
            r, why = analyse(np.array(rows), normal=(-1.0, 0.0))
            if r is None:
                print('selftest e=%.2f angle %d: FAILED (%s)' % (e_true, ang, why))
                return 1
            errs.append(r['e_normal'] - e_true)
            print('selftest e_true %.2f, incidence %2d deg: measured e %.3f, tangential kept %.3f'
                  % (e_true, ang, r['e_normal'], r['k_tangent']))
    errs = np.array(errs).reshape(3, 3)
    med = np.abs(np.median(errs, axis=1))
    print('max |error| of one bounce %.3f; |error| of the median over 3 bounces %s' % (np.max(np.abs(errs)), np.round(med, 3)))
    ok = np.max(np.abs(errs)) < 0.12 and np.max(med) < 0.05
    print('SELFTEST', 'PASSED' if ok else 'FAILED')
    return 0 if ok else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('files', nargs='*')
    ap.add_argument('--normal', nargs=2, type=float, default=[-1.0, 0.0],
                    help='wall normal in the car frame, pointing out of the wall (default -1 0: car square to the wall)')
    ap.add_argument('--roll-decel', type=float, default=0.35, help='rolling deceleration (calibrate_ball.py) [m/s^2]')
    ap.add_argument('--estimate-normal', action='store_true', help='estimate the normal from each bounce instead')
    ap.add_argument('--gap', type=float, default=0.08, help='seconds skipped either side of the impact')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    es, ks = [], []
    for fn in a.files:
        r, why = analyse(load(fn), gap=a.gap, normal=None if a.estimate_normal else a.normal, decel=a.roll_decel)
        if r is None:
            print('%s: skipped - %s' % (fn, why))
            continue
        es.append(r['e_normal'])
        if math.isfinite(r['k_tangent']):
            ks.append(r['k_tangent'])
        print('%s: speed in %.2f m/s, incidence %4.1f deg, e_normal %.3f, k_tangent %s, normal %s (%d/%d samples)'
              % (fn, r['speed_in'], r['incidence_deg'], r['e_normal'],
                 '%.3f' % r['k_tangent'] if math.isfinite(r['k_tangent']) else 'n/a', np.round(r['normal'], 2),
                 r['n_in'], r['n_out']))
    if es:
        print('\n%d bounces: e_wall median %.3f (min %.3f, max %.3f)' % (len(es), np.median(es), min(es), max(es)))
        if ks:
            print('tangential speed kept: median %.3f' % np.median(ks))
        print('-> set e_wall to the median; the kick planner should be checked over [min, max].')
    return 0


if __name__ == '__main__':
    sys.exit(main())
