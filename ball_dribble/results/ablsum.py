"""E36 ablation table: python3 results/ablsum.py results/e36_full results/e36_baseline ...

One line per folder: successes, runs with a car-obstacle / car-wall collision (and totals), ball-obstacle contacts,
ball losses (lost-contact events), median lap time of the successes, the closest obstacle pass, and the failure kinds.
"""
import collections, json, math, statistics, sys

print('| Variant | Success | Runs with obstacle collision (total) | Wall collisions | Ball-obstacle contacts | Ball losses '
      '| Median lap [s] | Closest obstacle pass [m] | Failures |')
print('|---|---|---|---|---|---|---|---|---|')
for d in sys.argv[1:]:
    try:
        rows = [json.loads(l) for l in open(d + '/runs.jsonl')]
    except FileNotFoundError:
        continue
    fin = lambda x: x is not None and math.isfinite(x)
    ok = [r for r in rows if r['success']]
    times = [r['time_to_target'] for r in ok if fin(r.get('time_to_target'))]
    obs = [r.get('veh_obs_collisions') or 0 for r in rows]
    wall = sum(r.get('veh_wall_collisions') or 0 for r in rows)
    bo = sum(r.get('ball_obs_contacts') or 0 for r in rows)
    loss = sum(r.get('lost_contact_events') or 0 for r in rows)
    clr = [r['min_obs_clearance'] for r in rows if fin(r.get('min_obs_clearance'))]
    fails = collections.Counter(r['failure'] for r in rows if not r['success'])
    print('| %s | %d/%d | %d (%d) | %d | %d | %d | %s | %s | %s |' % (
        d.rstrip('/').split('/')[-1], len(ok), len(rows), sum(o > 0 for o in obs), sum(obs), wall, bo, loss,
        '%.1f' % statistics.median(times) if times else '-', '%.2f' % min(clr) if clr else '-',
        ', '.join('%s %d' % kv for kv in sorted(fails.items())) or '-'))
