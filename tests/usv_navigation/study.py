"""Score paired ArduRover lab runs using hull truth and a common route metric."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
from statistics import median

import numpy as np

from run import GRID, LENGTH, CASES, MODES, OPTIONS
from score import write_csv, check

PRIMARY = 'calm slow v20 v30 v50 reverse abeam offset offset_l grid current drift wind slow_wind slow_step gust motor ' \
          'mirror dead loss scatter noisy gnss mag mag_dir mag_clear mag_repeat reset jam jam_long blocked speed compound'
ABLATION = 'slow slow_wind slow_step noisy wind motor current gust reverse scatter'
REPEAT = 'slow_wind slow_step wind gust noisy current jam mag_clear'
GROUPS = {
    'stock': (PRIMARY, 'field', 1),
    'previous': (PRIMARY, 'previous', 1),
    'main': (PRIMARY, 'base no_i pid track survey', 1),
    'ablation': (ABLATION, 'guard damped los3 short long trim learn', 1),
    'repeat': (REPEAT, 'base pid survey', 3),
}
FAULTS = dict.fromkeys('mag mag_dir mag_clear mag_repeat reset compound'.split(), 20)
FAULTS.update(jam=8, jam_long=8, loss=0, blocked=8, gnss=12, drift=4)


def project(n, e, route):
    """Nearest finite segment. Distances to a vertex include along-track overshoot."""
    points = np.column_stack((n, e))
    origin = np.asarray(route, dtype=float)
    leg = np.diff(origin, axis=0)
    lengths = np.linalg.norm(leg, axis=1)
    directions = leg / lengths[:, None]
    rel = points[:, None, :] - origin[:-1]
    along = np.clip(np.sum(rel * directions, axis=-1), 0, lengths)
    err = np.linalg.norm(rel - along[:, :, None] * directions, axis=-1)
    j = np.argmin(err, axis=1)
    i = np.arange(len(j))
    distance = (np.cumsum(lengths) - lengths)[j] + along[i, j]
    return distance, err[i, j], directions[j], sum(lengths)


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def first(times, mask):
    hit = times[mask]
    return float(hit[0]) if len(hit) else None


def assess(path, meta, target):
    case = meta['case']
    variant = meta['variant']
    trace = np.genfromtxt(path / 'truth.csv', delimiter=',', names=True)
    nav = np.genfromtxt(path / 'nav.csv', delimiter=',', names=True)
    events = json.loads((path / 'events.json').read_text())
    check(len(trace) > 40 and np.max(np.diff(trace['sim_s'])) < 0.25, f'truth gap {path}')
    check(np.all(np.diff(nav['sim_s']) > 0), f'nav clock {path}')
    start = trace['sim_s'][0]
    active = trace[trace['sim_s'] <= nav['sim_s'][-1] + 0.001]
    t = active['t']
    nav_t = nav['sim_s'] - start
    sel = np.maximum(0, np.searchsorted(nav_t, t, side='right') - 1)
    q = nav[sel]
    route = GRID if case == 'grid' else [(0, 0), (LENGTH, 0)]
    pos, err, direction, length = project(active['n'], active['e'], route)
    along = active['vn'] * direction[:, 0] + active['ve'] * direction[:, 1]
    track = np.degrees(np.arctan2(direction[:, 1], direction[:, 0]))
    angle = (active['yaw'] - track + 180) % 360 - 180
    rate = active['rate']
    dt = np.diff(t, prepend=0)
    left, right = active['left'], active['right']
    full = np.maximum(abs(left - 1500), abs(right - 1500)) >= 499
    demand = np.full_like(t, float(meta['inputs'][0]))
    if case == 'speed':
        transitions = [(s-start, k, v) for s, k, v in events if k == 'INJECT' or 'speed: 0.2' in str(v)]
        check(len(transitions) == 2, f'missing speed event {path}')
        for (when, _, _), speed in zip(transitions, [0.5, 0.2]):
            demand[t >= when] = speed
        if variant not in ('field', 'previous'):
            check(np.array_equal(nav['limit'][np.r_[True, np.diff(nav['limit']) != 0]], [0.3, 0.5, 0.2]),
                  f'speed precedence {path}')
    # Distance bins are unique even if the hull reverses or crosses a line twice.
    flags = (err > 0.5).astype(int) + 2 * (abs(along - demand) > 0.3*demand) + 4 * (abs(rate) > 10)
    flags += 8 * ((q['waiting'] > 0) | (q['recovery'] > 0) | (q['action'] > 0))
    if 'trust' in nav.dtype.names:
        flags += 16 * ((q['trust'] != 0) | (q['verify'] > 0))
    flags += 32 * ((active['fault'] != 0) | (active['jam'] != 0))
    bins = np.minimum((pos / 0.5).astype(int), int(length * 2) - 1)
    good_bins = len(np.unique(bins[flags == 0]))
    if target is not None:
        with target.open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['boot_s', 'along_m', 'line_error_m', 'along_mps', 'flags', 'sample_bin'])
            last = -1
            for i, b in enumerate(bins):
                emit = b > last and flags[i] == 0
                if emit:
                    last = b
                w.writerow([active['sim_s'][i], round(pos[i], 4), round(err[i], 4), round(along[i], 4),
                            flags[i], int(b) if emit else ''])
    distance = np.hypot(active['n'][-1] - route[-1][0], active['e'][-1] - route[-1][1])
    success = meta['outcome'] == 'reached' and distance <= 3
    waypoints = route[1:] if case != 'speed' else [(9, 0), (27, 0)]
    visited = sum(np.min(np.hypot(active['n'] - n, active['e'] - e)) <= 3 for n, e in waypoints)
    pause = first(nav_t, nav['waiting'] != 0)
    detection = first(nav_t, (nav['action'] != 0) | (nav['waiting'] != 0))
    resume = first(nav_t, nav['resumed'] != 0)
    verify = next((s - start for s, k, v in events if 'progress verified' in str(v)), None)
    if pause is not None:
        end = resume if resume is not None else nav_t[-1]
        neutral = trace[(trace['t'] > pause + 0.3) & (trace['t'] < end - 0.15)]
        check(len(neutral) > 0 and np.all((neutral['left'] == 1500) & (neutral['right'] == 1500)),
              f'non-neutral pause {path}')
    if meta['outcome'] == 'hold':
        check(np.all((trace['left'][-10:] == 1500) & (trace['right'][-10:] == 1500)), f'non-neutral HOLD {path}')
    trigger = FAULTS.get(case)
    if case == 'gnss':
        trigger = next(s - start for s, k, v in events if k == 'INJECT')
    path_length = np.sum(np.hypot(np.diff(active['e']), np.diff(active['n'])))
    moving = np.r_[0, np.cumsum(abs(rate[1:] + rate[:-1]) * dt[1:] / 2)]
    net = np.cumsum(rate * dt)
    prev = np.searchsorted(t, t - 12)
    spin = (t >= 12) & (abs(net - net[prev]) >= 300) & (pos - pos[prev] < np.maximum(1, 4.8*demand))
    stall = (abs(along) < 0.3*demand) & (abs(rate) > 15)
    row = dict(group=path.parent.name, case=case, variant=variant, repeat=meta['repeat'], outcome=meta['outcome'],
               completed=int(success), arrival_m=distance, wp_rate=visited/len(waypoints), duration_s=t[-1],
               rmse_m=rms(err), mae_m=err.mean(), p95_m=np.percentile(err, 95), max_m=err.max(),
               heading_path_deg=rms(angle), yaw_rate_error_dps=rms(q['command']-rate), yaw_rms_dps=rms(rate),
               speed_rmse_mps=rms(along-demand), speed_sd_mps=np.std(along-demand),
               efficiency=(pos[-1]-pos[0])/max(path_length, 0.001), yaw_deg=moving[-1],
               stalled_turn_deg=np.sum(abs(rate[stall])*dt[stall]), spin_window_s=sum(dt[spin]),
               saturation_pct=100*sum(dt[full])/t[-1], differential_tv_us_s=sum(abs(np.diff(left-right)))/t[-1],
               valid_coverage_pct=100*good_bins/(length*2), valid_time_pct=100*sum(dt[flags == 0])/t[-1],
               detected_s=detection, delay_s=detection-trigger if trigger is not None and detection is not None else None,
               pause_s=pause, resume_s=resume, verified_s=verify,
               recovery_s=verify-pause if verify is not None and pause is not None else None,
               reason=int(max(nav['action'].max(), nav['waiting'].max())), sha256=meta['sha256'])
    return {k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v for k, v in row.items()}


def score(root, out):
    out.mkdir(parents=True, exist_ok=True)
    quality = out / 'quality'
    quality.mkdir(exist_ok=True)
    rows, hashes, pairs, groups = [], defaultdict(set), {}, defaultdict(list)
    for batch, (cases, variants, count) in GROUPS.items():
        for case in cases.split():
            for rep in range(count):
                for variant in variants.split():
                    path = root / batch / f'{case}-{variant}-{rep}'
                    meta = json.loads((path / 'run.json').read_text())
                    check([case, rep, variant] == [meta['case'], meta['repeat'], meta['variant']], str(path))
                    hashes[variant if variant in ('field', 'previous') else 'candidate'].add(meta['sha256'])
                    params = dict(line.split() for line in (path / 'boat.parm').read_text().splitlines())
                    check(params['ARMING_SKIPCHK'] == '0' and tuple(meta['inputs']) == CASES[case], str(path))
                    check(int(params.get('USV_NAV_MODE', 0)) == (MODES[variant] or 0), str(path))
                    if variant == 'no_i':
                        check(params['PSC_VEL_I'] == '0', str(path))
                        params['PSC_VEL_I'] = '0.1'
                    if variant in OPTIONS:
                        check(int(params['USV_NAV_OPT']) == OPTIONS[variant], str(path))
                        expected = {'short': 0.6, 'long': 2.4}.get(variant, 1.6)
                        check(float(params['USV_NAV_LOOK']) == expected, str(path))
                        trim = tuple(float(params.get('USV_FF_' + k, 0)) for k in ('LOW', 'HIGH'))
                        check(trim == ((-0.15, -0.22) if variant == 'trim' else (0, 0)), str(path))
                    standard = {k: v for k, v in params.items() if not k.startswith('USV_')}
                    match = [standard] + [meta[k] for k in ('phase', 'speedup', 'length', 'heading', 'limit')]
                    check(pairs.setdefault((case, rep), match) == match, f'unpaired {path}')
                    target = quality / f'{case}.csv' if batch == 'main' and variant == 'survey' else None
                    row = assess(path, meta, target)
                    rows.append(row)
                    groups[batch, case, variant].append(row)
    check(len(hashes) == 3 and all(len(h) == 1 for h in hashes.values()), 'mixed executables')
    check(len(set.union(*hashes.values())) == 3, 'duplicate baseline executable')
    for r in rows:
        if r['group'] == 'repeat' and r['variant'] == 'survey':
            check(r['completed'] and (r['verified_s'] is not None) == (r['case'] in FAULTS), str(r))
    write_csv(out/'runs.csv', rows)
    comparison = []
    for variant in sorted(hashes.keys() - {'candidate'} | set(OPTIONS) | {'base', 'no_i', 'pid'}):
        subset = [r for r in rows if r['variant'] == variant and r['group'] != 'repeat' and r['case'] in ABLATION.split()]
        check(len(subset) == len(ABLATION.split()), variant)
        complete = sum(r['completed'] for r in subset)
        row = dict(variant=variant, cases=len(subset), completed=complete)
        for k in list(subset[0])[6:]:
            if k == 'detected_s':
                break
            row[k] = round(float(np.mean([r[k] for r in subset])), 6) if complete == len(subset) else None
        comparison.append(row)
    write_csv(out/'comparison.csv', comparison)
    summary = []
    for (batch, case, variant), group in groups.items():
        row = dict(group=batch, case=case, variant=variant, runs=len(group), reached=sum(r['completed'] for r in group),
                   holds=sum(r['outcome'] == 'hold' for r in group))
        for k in list(group[0])[6:-1]:
            values = [r[k] for r in group if r[k] is not None]
            row[k] = round(median(values), 6) if values else None
        summary.append(row)
    write_csv(out/'summary.csv', summary)
    print(f'{len(rows)} runs matched, {len(summary)} groups')
    for v in ('field', 'previous', 'base', 'no_i', 'pid', 'track', 'survey'):
        series = [r for r in rows if r['variant'] == v and r['group'] in ('stock', 'previous', 'main')]
        normal = [r for r in series if r['case'] not in FAULTS]
        faults = [r for r in series if r['case'] in FAULTS]
        print(v, 'normal complete', sum(r['completed'] for r in normal), '/', len(normal), 'alerts',
              sum(r['detected_s'] is not None for r in normal), 'fault alerts',
              sum(r['detected_s'] is not None for r in faults), '/', len(faults))
        if v in ('track', 'survey'):
            check(all(r['completed'] and r['detected_s'] is None for r in normal), 'normal regression')
            check(all(r['detected_s'] is not None and r['delay_s'] >= -0.5 for r in faults), 'missed fault')
            for r in faults:
                if v == 'survey' and r['case'] in ('jam', 'mag_clear'):
                    check(r['completed'] and r['verified_s'] is not None, r['case'])
                else:
                    check(r['outcome'] == 'hold', r['case'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    score(args.root, args.out)
