"""Per-run lines of benchmark folders: python3 results/lapsum.py results/e31_lap_v1.0 ..."""
import json, sys
for d in sys.argv[1:]:
    print(d)
    try:
        rows = [json.loads(l) for l in open(d + '/runs.jsonl')]
    except FileNotFoundError:
        continue
    for r in sorted(rows, key=lambda r: r['scenario']):
        f = lambda k, fmt='%.3f': (fmt % r[k]) if r.get(k) is not None else '-'
        print('  %-28s %-12s t %6s  veh-obs %s wall %s losses %s kicks %s (evals %s plans %s best saving %s) min-obs %s min-wall %s' % (
            r['scenario'], r['failure'], f('time_to_target', '%.1f'), r.get('veh_obs_collisions'), r.get('veh_wall_collisions'),
            r.get('lost_contact_events'), r.get('kicks', '-'), r.get('kick_evals', '-'), r.get('kick_plans', '-'), f('kick_saving_max', '%.1f'), f('min_obs_clearance'), f('min_wall_clearance')))
