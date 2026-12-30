"""Fit separate thrust tables from a fixed-voltage bench sweep. Offline only."""
import argparse
from collections import defaultdict
import csv
import json
from math import isfinite
from pathlib import Path
from statistics import median

import numpy as np


def fit(rows, threshold):
    """Command is the normalized mixer demand before motor shaping, force is signed N."""
    if not isfinite(threshold) or threshold <= 0:
        raise ValueError('positive measurement threshold required')
    samples = defaultdict(list)
    for row in rows:
        side = row['side']
        cmd, force = float(row['command']), float(row['force_N'])
        if side not in ('left', 'right') or not -1 <= cmd <= 1 or not isfinite(force):
            raise ValueError('invalid bench sample')
        if abs(force) > threshold and force * cmd <= 0:
            raise ValueError('check neutral, load cell tare and thrust direction')
        samples[side, cmd].append(force)
    result = {}
    for side in ('left', 'right'):
        if (side, 0) not in samples:
            raise ValueError('missing neutral sample')
        for sign, name in ((1, 'forward'), (-1, 'reverse')):
            points = sorted((sign * cmd, max(0, sign * median(ys)), len(ys))
                            for (which, cmd), ys in samples.items() if which == side and sign * cmd >= 0)
            x, y, count = np.asarray(points).T
            if len(points) < 3 or min(count) < 3:
                raise ValueError('need repeated neutral and at least two steps per direction')
            y[y <= threshold] = 0
            if np.any(np.diff(y)[y[:-1] > 0] <= 0) or y[-1] == 0:
                raise ValueError('repeat non-monotone or unresponsive sweep')
            i = int(np.argmax(y > 0))
            result[side + '_' + name] = dict(command_abs=x.tolist(), thrust_abs_N=y.tolist(),
                                             onset_interval=[x[i-1], x[i]])
    return result


def balanced(tables, throttle):
    """Solve F_left(u+d) = F_right(u-d) only within the supported forward range."""
    a, b = (tables[s + '_forward'] for s in ('left', 'right'))
    lo = max(-0.30 * throttle, throttle - b['command_abs'][-1])
    hi = min(0.30 * throttle, a['command_abs'][-1] - throttle)

    def thrust(table, cmd):
        return np.interp(cmd, table['command_abs'], table['thrust_abs_N'])

    def difference(d):
        return thrust(a, throttle+d) - thrust(b, throttle-d)

    if lo > hi or difference(lo) > 0 or difference(hi) < 0:
        return None
    for _ in range(40):
        d = (lo + hi) / 2
        if difference(d) > 0:
            hi = d
        else:
            lo = d
    if min(thrust(a, throttle+d), thrust(b, throttle-d)) <= 0:
        return None
    return round(float(d / throttle), 6)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('measurements', type=Path)
    parser.add_argument('--threshold-N', type=float, required=True)
    args = parser.parse_args()
    with args.measurements.open(encoding='utf-8-sig', newline='') as f:
        curves = fit(csv.DictReader(f), args.threshold_N)
    print(json.dumps(dict(curves=curves, low=balanced(curves, 0.05), high=balanced(curves, 0.25)), indent=2))
