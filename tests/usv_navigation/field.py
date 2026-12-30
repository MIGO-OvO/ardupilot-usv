"""Extract relative movement from DataFlash. No coordinates leave the original BIN."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct
from collections import deque

import numpy as np
from pymavlink import DFReader


def stream(log, name, fields):
    key = log.name_to_id[name]
    fmt = log.formats[key]
    unpack = struct.Struct(fmt.msg_struct).unpack_from
    indexes = [fmt.columns.index(f) for f in fields.split()]
    # A power-off or SITL termination can leave the final record incomplete.
    values = np.array([unpack(log.data_map, pos + 3) for pos in log.offsets[key] if pos + fmt.len <= log.data_len])
    return values[:, indexes] * [fmt.msg_mults[i] or 1 for i in indexes]


def prior(times, rows):
    indices = np.searchsorted(rows[:, 0], times, side='right') - 1
    return rows[indices], indices >= 0


def monitor(data):
    """Shadow the motion predicates independently of the magnetic stop on the recorded trajectory."""
    history = deque(maxlen=181)
    hits = []
    last = point = next_sample = 0
    net = swept = stalled = 0
    seen = set()
    legs = set()
    for r in zip(*(data[k] for k in ('us', 'eligible', 'wp', 'WpDist', 'WpBrg', 'rate', 'request',
                                     'C1', 'C3', 'Spd', 'speed_limit', 'field', 'SM'))):
        us, ok, wp, dist, brg, rate, request, left, right, ground, speed, strength, sm = r
        dt = (us - last) / 1e6
        ok = ok and 0 < speed <= 0.6
        if not ok or wp != point or not 0 < dt < 0.25:
            history.clear()
            net = swept = stalled = next_sample = 0
            seen.clear()
            dt = 0
        last, point = us, wp
        if not ok:
            continue
        legs.add(int(wp))

        def emit(label):
            if label not in seen:
                seen.add(label)
                hits.append(dict(time_us=int(us), wp=int(wp), event=label))

        if not 185 <= strength <= 875:
            emit('field_outside')
        if sm >= 1:
            emit('innovation')
        net += rate * dt
        swept += abs(rate) * dt
        peak = max(abs(left - 1500), abs(right - 1500)) / 500
        if peak > 0.9 and abs(rate) < 5 and abs(request) > 12 and ground < 0.15 and dist > 5:
            stalled += dt
        else:
            stalled = max(0, stalled - 2 * dt)
        if stalled >= 5:
            emit('blocked')
        if us < next_sample:
            continue
        next_sample = us + 190000
        history.append((net, swept, dist, brg))
        for n in (60, 180):
            if len(history) <= n:
                continue
            old, total, start, bearing = history[-1-n]
            angle = abs(net - old)
            if angle < 300 or angle < 0.85 * (swept - total) or start - dist >= max(1, 0.08 * n * speed):
                continue
            section = list(history)[-1-n:]
            directions = [(a - bearing + 180) % 360 - 180 for _, _, _, a in section]
            if max(directions) - min(directions) < 30 and min(row[2] for row in section) > 5:
                emit('spin_right' if net > old else 'spin_left')
    return dict(wps=sorted(legs), events=hits)


def replay(path, out):
    log = DFReader.DFReader_binary(str(path))
    day = path.stem.split()[0]
    result = dict(date=day, sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    log.offset = log.offsets[log.name_to_id['VER']][0]
    result['firmware'] = '%08x' % log._parse_next().GH
    modes = stream(log, 'MODE', 'TimeUS ModeNum')
    cmds = stream(log, 'MISE', 'TimeUS CId CNum Prm2')
    arms = stream(log, 'ARM', 'TimeUS ArmState') if log.counts[log.name_to_id['ARM']] else None
    result['arm_events'] = len(arms) if arms is not None else 0
    t, req, actual, acc = stream(log, 'STER', 'TimeUS DesTurnRate TurnRate DesLatAcc').T
    data = dict(us=t, request=req, rate=actual, lat_acc=acc)
    valid = np.ones(len(t), dtype=bool)
    for name, fields in (('MAG', 'MagX MagY MagZ Health'), ('GPS', 'Status Spd'), ('GPA', 'HAcc SAcc'),
                         ('NTUN', 'WpDist WpBrg XTrack'), ('RCOU', 'C1 C3'), ('THR', 'DesSpeed Speed'),
                         ('XKF4', 'C SM SV SP PI'), ('ATT', 'Yaw Roll Pitch')):
        rows = stream(log, name, 'TimeUS ' + fields)
        if name == 'XKF4':
            rows = rows[rows[:, 1] == rows[:, -1]]
        matched, ok = prior(t, rows)
        valid &= ok & (t - matched[:, 0] <= (500000 if name in ('GPS', 'GPA') else 250000))
        data.update(zip(fields.split(), matched[:, 1:].T))
    for series, key, col in ((modes, 'mode', 1), (cmds[cmds[:, 1] == 16], 'wp', 2),
                             (cmds[cmds[:, 1] == 178], 'mission_speed', 3)):
        row, ok = prior(t, series)
        data[key] = np.where(ok, row[:, col], 0)
    data['speed_limit'] = data['mission_speed'].copy()
    if 'MAVC' in log.name_to_id:
        key = log.name_to_id['MAVC']
        for pos in log.offsets[key]:
            log.offset = pos
            m = log._parse_next()
            if m.Cmd == 178 and m.Res == 0:
                later = cmds[(cmds[:, 0] > m.TimeUS) & (cmds[:, 1] == 178), 0]
                data['speed_limit'][(t >= m.TimeUS) & (t < (later[0] if len(later) else np.inf))] = m.P2
    if arms is not None:
        arm, ok = prior(t, arms)
        valid &= ok & (arm[:, 1] == 1)
    data['eligible'] = valid & (data['mode'] == 10) & (data['wp'] > 0) & (data['Status'] >= 3)
    data['field'] = np.linalg.norm([data[k] for k in ('MagX', 'MagY', 'MagZ')], axis=0)
    result['motion_shadow'] = monitor(data)
    result['samples'] = len(t)
    result['eligible'] = int(data['eligible'].sum())
    result['field_p0_p50_p100'] = np.percentile(data['field'][valid], [0, 50, 100]).tolist()
    neutral = valid & (data['C1'] == 1500) & (data['C3'] == 1500)
    result['neutral_field'] = float(np.median(data['field'][neutral])) if neutral.any() else None
    result['sacc_median_auto'] = float(np.median(data['SAcc'][data['eligible']]))
    result['mag_healthy_fraction'] = float(data['Health'][valid].mean())
    result['innovation_over_gate_fraction'] = float((data['SM'][valid] >= 1).mean())
    a, yaw, roll, pitch = stream(log, 'ATT', 'TimeUS Yaw Roll Pitch').T
    imu = stream(log, 'IMU', 'TimeUS I GyrY GyrZ')
    gyro, ok = prior(a, imu[imu[:, 1] == 0])
    dt = np.diff(a) / 1e6
    rate = (gyro[:, 2] * np.sin(np.radians(roll)) + gyro[:, 3] * np.cos(np.radians(roll))) / np.cos(np.radians(pitch))
    delta = (np.diff(yaw) + 180) % 360 - 180
    predicted = np.degrees(rate[1:] * dt)
    error = (delta - predicted + 180) % 360 - 180
    jumps = (np.abs(error) > 30) & (dt > 0) & (dt < 0.04) & ok[1:] & (a[1:] - gyro[1:, 0] < 40000)
    result['jumps_auto'] = [[int(a[i+1]), float(delta[i]), float(predicted[i])] for i in np.flatnonzero(jumps)
                            if prior(a[i+1], modes)[0][1] == 10]
    with (out / (day + '.csv')).open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(data)
        writer.writerows(zip(*[v.astype(float) for v in data.values()]))
    print(json.dumps(result), flush=True)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('bins', type=Path, nargs='+')
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    results = [replay(path, args.out) for path in args.bins]
    (args.out / 'field.json').write_text(json.dumps(results, indent=2))
