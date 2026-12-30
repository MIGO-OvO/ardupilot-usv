"""Join monotonic, identity-matched detection windows to offline navigation quality samples."""
import argparse
from bisect import bisect_right
import csv
import math
from pathlib import Path

from score import write_csv

KEYS = ('mission_id', 'sample_id', 'clock_id')


def identity(row):
    key = tuple(row[k].strip() for k in KEYS)
    if not all(key):
        raise ValueError('missing mission, sample or clock identity')
    return key


def join(track, detections, tau1_ms, tau2_ms, max_gap_ms):
    if not track or not detections:
        raise ValueError('empty track or detection list')
    if min(tau1_ms, tau2_ms) < 0 or max_gap_ms <= 0:
        raise ValueError('invalid fluid delay or time gap')
    times = [int(r['received_at_ms']) for r in track]
    key = identity(track[0])
    if any(identity(r) != key for r in track) or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('mixed identity or non-monotonic track')
    for event in detections:
        if identity(event) != key:
            raise ValueError('mismatched detection window')
        start, end = int(event['start_ms']), int(event['end_ms'])
        if start > end:
            raise ValueError('reversed window')
        inlet = (start + end) / 2 - tau1_ms - tau2_ms
        i = bisect_right(times, inlet) - 1
        row = dict(event, inlet_ms=inlet, along_m='', quality_flags='', valid=0, status='outside')
        if 0 <= i < len(times):
            j = i if times[i] == inlet else i + 1
            if j < len(times):
                gap = times[j] - times[i]
                a, b = track[i], track[j]
                if gap > max_gap_ms or a['leg'] != b['leg']:
                    row['status'] = 'gap_or_leg_change'
                elif any(r['valid'].lower() not in ('1', 'true') for r in (a, b)):
                    row['status'] = 'position_invalid'
                else:
                    flags = int(a['flags']) | int(b['flags'])
                    fraction = (inlet-times[i])/gap if gap else 0
                    position = float(a['along_m']) + fraction*(float(b['along_m'])-float(a['along_m']))
                    if not math.isfinite(position):
                        raise ValueError('invalid along-track distance')
                    row.update(along_m=round(position, 4), quality_flags=flags, valid=int(flags == 0),
                               status='flagged' if flags else 'valid')
        yield row


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('track', 'windows', 'output'):
        parser.add_argument(name, type=Path)
    for name in ('tau1-ms', 'tau2-ms', 'max-gap-ms'):
        parser.add_argument('--' + name, required=True, type=int)
    args = parser.parse_args()
    rows = list(join(read(args.track), read(args.windows), args.tau1_ms, args.tau2_ms, args.max_gap_ms))
    write_csv(args.output, rows)
    print(sum(r['valid'] for r in rows), 'valid of', len(rows))
