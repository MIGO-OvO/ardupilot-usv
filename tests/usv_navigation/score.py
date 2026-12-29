"""AP_FLAKE8_CLEAN: assess matched SITL runs on hull truth, separately from the navigation solution."""
import argparse
import csv
import json
import math
import pathlib
from collections import defaultdict
from statistics import median


def read(path):
    with path.open() as f:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(f)]


def check(ok, message):
    if not ok:
        raise ValueError(message)


def evaluate(directory):
    meta = json.loads((directory / 'run.json').read_text())
    truth = read(directory / 'truth.csv')
    nav = read(directory / 'nav.csv')
    events = json.loads((directory / 'events.json').read_text())
    case = meta['case']
    mode = meta['outcome']
    speed, wind, left, right, heel, fault = meta['inputs']
    start = truth[0]['sim_s']
    end = nav[-1]['sim_s']
    check(all(0 < b['t'] - a['t'] < 0.12 for a, b in zip(truth, truth[1:])), 'hull log gap')
    check(all(0 < b['sim_s'] - a['sim_s'] < 0.15 for a, b in zip(nav, nav[1:])), 'nav log gap')
    check(abs(start - nav[0]['sim_s']) < 2 and end <= truth[-1]['sim_s'] + 0.2, 'clock mismatch')
    check(any(e[1:] == ['MODE', 10] for e in events), 'AUTO never observed')
    check(all(abs(r['roll'] - heel) < 0.1 for r in truth), 'heel missing')
    check(not wind or max(abs(r['wind']) for r in truth) > 0.9*abs(wind), 'wind missing')
    check(not fault or any(r['fault'] and 20 <= r['t'] < 20.2 for r in truth), 'fault missing')
    if fault == 1:
        check(max(r['mag'] for r in nav) > 2000, 'magnetic strength did not reach controller')
    if fault == 3:
        check(any('injected yaw reset' in str(e[2]) for e in events), 'no EKF injection')
        check(max(abs((b['yaw']-a['yaw']+180) % 360-180) for a, b in zip(nav, nav[1:])) > 150, 'no AHRS jump')
    assisted = meta['variant'] == 'los'
    check(any(r['enabled'] for r in nav) == assisted, 'incorrect controller path')
    if assisted and case in ('transient', 'jam'):
        check(any(r['recovery'] for r in nav), 'no spin recovery')
    if assisted and case == 'jam':
        check(mode == 'hold' and nav[-1]['action'] == 3, 'missed spin exit')
    if meta['variant'] == 'no_i':
        check(all(r['lat_i'] == 0 and r['weight'] == 0 and r['bias'] == 0 for r in nav), 'unexpected I or assistance')
    if case == 'loss':
        check(all(r['force_r'] == 0 for r in truth), 'failed motor produced thrust')
    if case in ('transient', 'jam'):
        check(any(r['jam'] for r in truth), 'no differential fault')
    active = [r for r in truth if r['sim_s'] <= end]
    check(len(active) > 80, 'short active trace')
    distance = math.hypot(meta['length'] - active[-1]['n'], active[-1]['e'])
    if assisted and not fault and case not in ('loss', 'jam'):
        check(mode == 'reached' and distance <= 3.0, 'assisted mission did not reach its target')
    elapsed = active[-1]['t']
    integral = 0
    absolute = 0
    peak_turn = 0
    window = [(0.0, 0.0)]
    first = 0
    length = 0
    for a, b in zip(active, active[1:]):
        dt = b['t'] - a['t']
        integral += (a['rate']+b['rate'])*dt/2
        absolute += (abs(a['rate'])+abs(b['rate']))*dt/2
        length += math.hypot(b['n']-a['n'], b['e']-a['e'])
        window.append((b['t'], integral))
        while window[first][0] < b['t'] - 12:
            first += 1
        peak_turn = max(peak_turn, abs(integral-window[first][1]))
    action = int(nav[-1]['action']) if meta['variant'] == 'los' else 0
    hold_time = None
    neutral = None
    drift = None
    if mode == 'hold':
        check(any(e[1:] == ['MODE', 4] for e in events), 'HOLD not observed')
        hold_time = end - start
        after = [r for r in truth if r['sim_s'] >= end]
        check(after and after[-1]['sim_s'] - end >= 3.5, 'short HOLD trace')
        moving = [i for i, r in enumerate(after) if r['left'] != 1500 or r['right'] != 1500]
        idx = moving[-1]+1 if moving else 0
        check(idx < len(after) and after[idx]['sim_s'] - end <= 0.35, 'no sustained neutral PWM')
        neutral = after[idx]['t']
        drift = math.hypot(after[-1]['n']-after[0]['n'], after[-1]['e']-after[0]['e'])
    if mode == 'reached':
        check(any(e[1:] == ['REACHED', 1] or e[2] == 'Reached waypoint #1' for e in events), 'missing WP event')
    if mode == 'timeout':
        check(elapsed >= meta['limit']-2, 'premature timeout')
    if meta['variant'] == 'los' and (fault or case == 'loss'):
        check(mode == 'hold' and action == (1 if fault == 3 else 2 if fault else 4), 'missed fault')
    attempts = [r['sim_s'] - start for r in nav if r['recovery']]
    result = dict(case=case, variant=meta['variant'], repeat=meta['repeat'], outcome=mode,
                  success=int(mode == 'reached' and distance <= 3.0), speed=speed, duration_s=elapsed,
                  end_error_m=distance, north_m=active[-1]['n'], path_m=length,
                  rms_m=math.sqrt(sum(r['e']**2 for r in active)/len(active)), peak_m=max(abs(r['e']) for r in active),
                  yaw_abs_deg=absolute, yaw_deg_s=absolute/elapsed, turn12_deg=peak_turn, net_deg=integral,
                  saturation_pct=100*sum(max(abs(r['left']-1500), abs(r['right']-1500)) >= 499 for r in active)/len(active),
                  wind_peak=max(abs(r['wind']) for r in active), max_trim=max(abs(r['bias']) for r in nav),
                  recovery_s=attempts[0] if attempts else None, action=action, hold_s=hold_time,
                  neutral_s=neutral, drift_m=drift, neutral_delay_s=neutral-20 if fault and neutral else None)
    return {k: round(v, 5) if isinstance(v, float) else v for k, v in result.items()}


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf8') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def score(root, expected, baseline=None):
    rows = []
    pairs = defaultdict(dict)
    groups = defaultdict(list)
    for directory in sorted(d for d in root.iterdir() if d.is_dir()):
        meta = json.loads((directory / 'run.json').read_text())
        trial = meta['case'], meta['repeat']
        check(meta['variant'] not in pairs[trial], f'duplicate {trial}')
        pairs[trial][meta['variant']] = meta, (directory / 'boat.parm').read_bytes()
        try:
            row = evaluate(directory)
        except (ValueError, IndexError) as exc:
            raise ValueError(f'{directory}: {exc}') from exc
        rows.append(row)
        groups[(row['case'], row['variant'])].append(row)
    check(rows and len(rows) == expected, 'unexpected run count')
    for key, pair in pairs.items():
        if baseline is None:
            check(set(pair) == {'base', 'los'}, f'unpaired {key}')
            ref, params = pair['base']
            test, actual = pair['los']
            params += b'USV_NAV_MODE 1\n'
        else:
            check(set(pair) == {'no_i'}, f'expected only no_i {key}')
            base = baseline / f'{key[0]}-base-{key[1]}'
            ref = json.loads((base / 'run.json').read_text())
            test, actual = pair['no_i']
            original = (base / 'boat.parm').read_bytes()
            params = original.replace(b'PSC_VEL_I 0.1\n', b'PSC_VEL_I 0\n')
            check(params != original and ref['variant'] == 'base', f'invalid baseline {key}')
        check(params == actual, f'parameters differ {key}')
        for attr in ('case', 'repeat', 'sha256', 'phase', 'inputs', 'heading', 'speedup', 'limit', 'length'):
            check(ref[attr] == test[attr], f'{key}: different {attr}')
    summary = []
    for (case, variant), group in sorted(groups.items()):
        row = dict(case=case, variant=variant, runs=len(group), completed=sum(r['success'] for r in group),
                   holds=sum(r['outcome'] == 'hold' for r in group))
        for k in list(group[0])[6:]:
            valid = [r[k] for r in group if r[k] is not None]
            row[k] = round(median(valid), 5) if valid else None
        summary.append(row)
    write_csv(root / 'runs.csv', rows)
    write_csv(root / 'summary.csv', summary)
    print(f'{len(pairs)} matched pairs, {len(rows)} verified runs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=pathlib.Path)
    parser.add_argument('--expected', type=int, default=108)
    parser.add_argument('--baseline', type=pathlib.Path, help='reference directory for separate no_i trials')
    args = parser.parse_args()
    score(args.directory, args.expected, args.baseline)
