#!/usr/bin/env python3
"""Profile one control tick of BallPusher.update() (what ball_push_node runs every control_period).

Runs a scenario in the offline simulator and times, per tick: the whole update(), the planner replan (AvoidPlanner.plan
+ PathRef build), the MPC solve, the safety filter, the kick logic and set_obstacles (World build).  Prints mean / p95 /
max in ms and the share of ticks over the budget (default 50 ms).

  python3 scripts/profile_tick.py levine2nd_level4_s0 --controller improved
  python3 scripts/profile_tick.py levineclosed_lap5x2_s0 --controller fast --set max_speed=1.5 --set mpc_max_speed=1.5
"""
import argparse
import json
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ball_dribble import episode  # noqa: E402
from ball_dribble.ball_control import BallPusher  # noqa: E402
from ball_dribble.benchmark import controller_config, scenario_from_name  # noqa: E402

T = defaultdict(list)


def timed(obj, name, key):
    orig = getattr(obj, name)

    def w(*a, **k):
        t0 = time.perf_counter()
        try:
            return orig(*a, **k)
        finally:
            T[key].append(time.perf_counter() - t0)
    setattr(obj, name, w)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario')
    ap.add_argument('--controller', default='improved')
    ap.add_argument('--set', action='append', default=[])
    ap.add_argument('--perception', default='ideal')
    ap.add_argument('--t-max', type=float, default=40.0)
    ap.add_argument('--budget', type=float, default=50.0, help='ms')
    a = ap.parse_args()
    over = {}
    for it in a.set:
        k, v = it.split('=', 1)
        try:
            over[k] = json.loads(v)
        except json.JSONDecodeError:
            over[k] = v
    scn = scenario_from_name(a.scenario)
    scn.t_max = min(scn.t_max, a.t_max)
    cfg = controller_config(a.controller, scn, over)

    orig_init = BallPusher.__init__

    def init(self, *args, **kw):
        orig_init(self, *args, **kw)
        timed(self, 'update', 'update')
        timed(self, 'set_obstacles', 'set_obstacles')
        timed(self, '_safety_filter', 'safety_filter')
        timed(self, '_kick_consider', 'kick_consider')
        timed(self, '_kick_release_ok', 'kick_release_ok')
        if self.push_mpc is not None:
            timed(self.push_mpc, 'solve', 'mpc_solve')
        eo = self._ensure_planner

        def ensure():
            pl = eo()
            if not getattr(pl, '_timed', False):
                timed(pl, 'plan', 'planner_plan')
                timed(pl, 'build_path', 'planner_build_path')
                pl._timed = True
            return pl
        self._ensure_planner = ensure
        timed(self, '_replan', 'replan_total')
    BallPusher.__init__ = init
    t0 = time.perf_counter()
    m, _ = episode.run(scn, cfg, perception=a.perception)
    wall = time.perf_counter() - t0
    print('%s: %s, t_end %.1f s, wall %.1f s' % (a.scenario, m['failure'], m['t_end'], wall))
    print('%-20s %7s %8s %8s %8s %8s' % ('part', 'calls', 'mean ms', 'p95 ms', 'max ms', 'sum s'))
    for k in ('update', 'replan_total', 'planner_plan', 'planner_build_path', 'mpc_solve', 'safety_filter',
              'kick_consider', 'kick_release_ok', 'set_obstacles'):
        v = np.array(T.get(k, [])) * 1000
        if len(v):
            print('%-20s %7d %8.2f %8.2f %8.2f %8.2f' % (k, len(v), v.mean(), np.percentile(v, 95), v.max(), v.sum() / 1000))
    u = np.array(T['update']) * 1000
    print('ticks over %.0f ms: %d / %d (%.1f %%)' % (a.budget, (u > a.budget).sum(), len(u), 100 * (u > a.budget).mean()))


if __name__ == '__main__':
    main()
