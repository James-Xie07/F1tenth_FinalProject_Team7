"""Summary of scripts/sim_car_config.py output: one row per <variant>.jsonl in the given folder(s).
  python3 results/e42sum.py results/e40_speed [results/e42_abl ...] [--per-run]
Losses are split by loss_context's cause: obstacle (an obstacle within 1.5 m of the ball), corner (|kappa| > 0.3 within
1.5 m of the ball), other."""
import sys, json, glob, os, math
import numpy as np

per_run = '--per-run' in sys.argv
for d in [a for a in sys.argv[1:] if not a.startswith('--')]:
    files = sorted(glob.glob(os.path.join(d, '*.jsonl')), key=os.path.getmtime)
    print('\n%s' % d)
    print('| variant | runs | success | runs w/ obstacle coll. | runs w/ wall coll. | losses obstacle / corner / other | '
          'time, successes: median (min-max) [s] | mean progress | failures |')
    print('|---|---|---|---|---|---|---|---|---|')
    for f in files:
        R = [json.loads(l) for l in open(f) if l.strip().startswith('{')]
        if not R:
            continue
        succ = [r for r in R if r['success']]
        t = [r['time_to_target'] for r in succ]
        lc = {'obstacle': 0, 'corner': 0, 'other': 0}
        for r in R:
            for x in r.get('losses', []):
                lc[x['cause']] += 1
        fails = {}
        for r in R:
            if not r['success']:
                fails[r['failure']] = fails.get(r['failure'], 0) + 1
        print('| %s | %d | %d | %d | %d | %d / %d / %d | %s | %.2f | %s |' % (
            os.path.basename(f)[:-6], len(R), len(succ), sum(r['veh_obs_collisions'] > 0 for r in R),
            sum(r['veh_wall_collisions'] > 0 for r in R), lc['obstacle'], lc['corner'], lc['other'],
            '%.1f (%.1f-%.1f)' % (np.median(t), min(t), max(t)) if t else '-', np.mean([r['progress'] for r in R]),
            ', '.join('%s %d' % kv for kv in sorted(fails.items())) or '-'))
        if per_run:
            for r in sorted(R, key=lambda r: r['scenario']):
                print('    %-28s %-5s t %6s prog %.2f losses %s coll %d/%d' % (
                    r['scenario'], r['success'], '%.1f' % r['time_to_target'] if r['success'] else '-', r['progress'],
                    ' '.join('%.0fs:%s' % (x['t'], dict(obstacle='O', corner='c', other='-').get(x['cause'], '?')) for x in r.get('losses', [])) or '-',
                    r['veh_obs_collisions'], r['veh_wall_collisions']))
