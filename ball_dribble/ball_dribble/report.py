"""Tables and figures from benchmark output directories (runs.jsonl + traces/).

    python3 -m ball_dribble.report table results/baseline                      # detailed per-group metrics
    python3 -m ball_dribble.report compare results/baseline results/final      # Baseline | Improved | Change
    python3 -m ball_dribble.report plot results/baseline results/final --scenarios levine2nd_level4_s0 --out fig.png
"""
import argparse
import json
import math
import os

import numpy as np

DETAIL = (  # key, label, aggregate, format
    ('success', 'success rate', 'mean', '{:.0%}'),
    ('reached', 'target reached', 'mean', '{:.0%}'),
    ('contact_pct', 'ball contact (time share)', 'mean', '{:.1%}'),
    ('lost_contact_events', 'lost-contact events / run', 'mean', '{:.2f}'),
    ('veh_obs_collisions', 'vehicle-obstacle collisions (total)', 'sum', '{:.0f}'),
    ('veh_wall_collisions', 'vehicle-wall collisions (total)', 'sum', '{:.0f}'),
    ('ball_obs_contacts', 'ball-obstacle contacts (total)', 'sum', '{:.0f}'),
    ('ball_obs_impacts', 'ball-obstacle impacts > 0.1 m/s (total)', 'sum', '{:.0f}'),
    ('time_to_target', 'time to target [s] (reached runs)', 'mean', '{:.1f}'),
    ('progress', 'progress toward target', 'mean', '{:.0%}'),
    ('ball_car_dist_mean', 'ball-to-scoop distance, mean [m]', 'mean', '{:.3f}'),
    ('ball_track_err_rms', 'ball tracking error RMS [m]', 'mean', '{:.3f}'),
    ('ball_speed_err_rms', 'ball speed tracking error RMS [m/s]', 'mean', '{:.3f}'),
    ('car_track_err_rms', 'vehicle tracking error RMS [m]', 'mean', '{:.3f}'),
    ('ball_base_dev_max', 'max ball deviation from base path [m]', 'mean', '{:.2f}'),
    ('effort_accel', 'control effort: integral of accel_cmd^2', 'mean', '{:.2f}'),
    ('effort_steer_rate', 'control effort: integral of steer_rate_cmd^2', 'mean', '{:.1f}'),
    ('max_abs_steer', 'max |steering| [rad]', 'max', '{:.3f}'),
    ('max_abs_accel', 'max |acceleration| [m/s^2]', 'max', '{:.2f}'),
    ('min_obs_clearance', 'min vehicle-obstacle clearance [m]', 'min', '{:+.3f}'),
    ('min_wall_clearance', 'min vehicle-wall clearance [m]', 'min', '{:+.3f}'),
    ('mpc_ms_mean', 'MPC time, mean [ms]', 'mean', '{:.1f}'),
    ('mpc_ms_p95', 'MPC time, p95 [ms]', 'mean', '{:.1f}'),
    ('mpc_ms_max', 'MPC time, max [ms]', 'max', '{:.1f}'),
    ('mpc_solves', 'MPC solves (total)', 'sum', '{:.0f}'),
    ('mpc_failures', 'MPC solver failures (total)', 'sum', '{:.0f}'),
    ('mpc_infeasible', 'MPC infeasible problems (total)', 'sum', '{:.0f}'),
    ('mpc_soft_violations', 'MPC solves with clearance slack > 2 cm', 'sum', '{:.0f}'),
)


def load(d):
    rows = []
    with open(os.path.join(d, 'runs.jsonl')) as f:
        for line in f:
            rows.append(json.loads(line))
    return rows


def _agg(rows, key, how):
    vals = []
    for r in rows:
        v = r.get(key)
        if v is None or (isinstance(v, float) and math.isnan(v)):
            continue
        vals.append(float(v))
    if not vals:
        return None
    return dict(mean=np.mean, sum=np.sum, max=np.max, min=np.min)[how](vals)


def _fmt(v, fmt):
    return '—' if v is None else fmt.format(v)


def detail_table(rows, groups=None, key='family'):
    groups = groups or sorted({r[key] for r in rows}, key=lambda g: (not g.startswith('level'), g))
    head = '| metric | ' + ' | '.join(groups) + ' | all |\n|---|' + '---|' * (len(groups) + 1)
    lines = [head]
    for k, label, how, fmt in DETAIL:
        cells = [_fmt(_agg([r for r in rows if r[key] == g], k, how), fmt) for g in groups]
        lines.append('| %s | %s | %s |' % (label, ' | '.join(cells), _fmt(_agg(rows, k, how), fmt)))
    lines.append('| runs | %s | %d |' % (' | '.join(str(sum(r[key] == g for r in rows)) for g in groups), len(rows)))
    return '\n'.join(lines)


def failure_table(rows, key='family'):
    groups = sorted({r[key] for r in rows}, key=lambda g: (not g.startswith('level'), g))
    modes = sorted({r.get('failure') for r in rows})
    lines = ['| group | ' + ' | '.join(modes) + ' |', '|---|' + '---|' * len(modes)]
    for g in groups:
        rs = [r for r in rows if r[key] == g]
        lines.append('| %s | %s |' % (g, ' | '.join(str(sum(r.get('failure') == m for r in rs)) for m in modes)))
    return '\n'.join(lines)


def compare_table(a, b, labels=('Baseline', 'Improved'), only=None):
    """Metric | A | B | Change, over the scenarios present in both."""
    names = {r['scenario'] for r in a} & {r['scenario'] for r in b}
    a = [r for r in a if r['scenario'] in names]
    b = [r for r in b if r['scenario'] in names]
    lines = ['| Metric | %s | %s | Change |' % labels, '|---|---|---|---|']
    for k, label, how, fmt in DETAIL:
        if only and k not in only:
            continue
        va, vb = _agg(a, k, how), _agg(b, k, how)
        if va is None or vb is None:
            ch = '—'
        elif fmt.endswith('%}'):
            ch = '%+.0f pp' % (100 * (vb - va))
        elif abs(va) > 1e-9:
            ch = '%+.0f%%' % (100 * (vb - va) / abs(va))
        else:
            ch = '%+g' % (vb - va)
        lines.append('| %s | %s | %s | %s |' % (label, _fmt(va, fmt), _fmt(vb, fmt), ch))
    lines.append('| runs compared | %d | %d | |' % (len(a), len(b)))
    return '\n'.join(lines)


def per_group_compare(a, b, key='family', labels=('base', 'impr')):
    groups = sorted({r[key] for r in a} & {r[key] for r in b}, key=lambda g: (not g.startswith('level'), g))
    cols = (('success', '{:.0%}', 'mean'), ('contact_pct', '{:.0%}', 'mean'), ('veh_obs_collisions', '{:.0f}', 'sum'),
            ('ball_obs_contacts', '{:.0f}', 'sum'), ('lost_contact_events', '{:.1f}', 'mean'),
            ('time_to_target', '{:.1f}', 'mean'), ('mpc_ms_mean', '{:.1f}', 'mean'))
    names = ('success', 'contact', 'car-obs coll.', 'ball-obs contacts', 'losses/run', 't_target [s]', 'MPC ms')
    hdr = '| group | n | ' + ' | '.join('%s %s→%s' % (n, labels[0], labels[1]) for n in names) + ' |'
    lines = [hdr, '|---|---|' + '---|' * len(cols)]
    for g in groups:
        ra, rb = [r for r in a if r[key] == g], [r for r in b if r[key] == g]
        cells = ['%s → %s' % (_fmt(_agg(ra, k, h), f), _fmt(_agg(rb, k, h), f)) for k, f, h in cols]
        lines.append('| %s | %d | %s |' % (g, len(rb), ' | '.join(cells)))
    return '\n'.join(lines)


def load_trace(d, name):
    z = np.load(os.path.join(d, 'traces', name + '.npz'), allow_pickle=False)
    tr = {k: z[k] for k in z.files if k != 'events'}
    tr['events'] = json.loads(str(z['events']))
    return tr


def plot(dirs, labels, scenarios, out, ncols=2):
    from . import plotting as P
    from .scenarios import Scenario, base_path, load_walls
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    n = len(scenarios)
    nrow = int(math.ceil(n / ncols))
    fig, axs = plt.subplots(nrow, ncols, figsize=(9 * ncols, 7.5 * nrow), squeeze=False)
    for ax, name in zip(axs.ravel(), scenarios):
        sc = Scenario.load(os.path.join(dirs[0], 'scenarios', name + '.json'))
        traces = {}
        for d, lab in zip(dirs, labels):
            try:
                traces[lab] = load_trace(d, name)
            except FileNotFoundError:
                pass
        rows = {lab: next((r for r in load(d) if r['scenario'] == name), {}) for d, lab in zip(dirs, labels)}
        title = name + '\n' + '  |  '.join('%s: %s' % (lab, rows[lab].get('failure', '?')) for lab in labels)
        P.plot_scenario(sc, load_walls(sc.map), base_path(sc.map), ax=ax, traces=traces, title=title)
    for ax in axs.ravel()[n:]:
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(out, dpi=80)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=('table', 'compare', 'plot'))
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--labels', nargs='*')
    ap.add_argument('--scenarios', nargs='*', default=[])
    ap.add_argument('--out')
    a = ap.parse_args(argv)
    if a.cmd == 'table':
        rows = load(a.dirs[0])
        print(detail_table(rows))
        print()
        print(failure_table(rows))
    elif a.cmd == 'compare':
        ra, rb = load(a.dirs[0]), load(a.dirs[1])
        labels = tuple(a.labels or ('Baseline', 'Improved'))
        print(compare_table(ra, rb, labels))
        print()
        print(compare_table([r for r in ra if r['feasible']], [r for r in rb if r['feasible']], labels))
        print()
        print(per_group_compare(ra, rb))
    else:
        plot(a.dirs, a.labels or [os.path.basename(d.rstrip('/')) for d in a.dirs], a.scenarios, a.out)


if __name__ == '__main__':
    main()
