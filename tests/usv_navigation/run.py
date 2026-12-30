"""AP_FLAKE8_CLEAN: paired AUTO missions against self-launched Rover SITL processes only."""
import argparse
import concurrent.futures
import csv
import hashlib
import json
import math
import os
import pathlib
import socket
import subprocess
import time

HOME = (-35.362938, 149.165085)
LENGTH = 27.0
# m/s northward task, east wind m/s, left and right gain, heel deg, magnetic fault
CASES = {
    'calm': (0.36, 0, 1, 1, 0, 0),
    'wind': (0.36, 8, 1, 1, 0, 0),
    'motor': (0.36, 0, 1, 0.60, 0, 0),
    'heel': (0.36, 0, 1, 1, 7, 0),
    'mixed': (0.36, 8, 1, 0.60, 7, 0),
    'mirror': (0.36, -8, 0.60, 1, -7, 0),
    'slow': (0.10, 0, 1, 1, 0, 0),
    'slow_wind': (0.10, 8, 1, 0.60, 7, 0),
    'transient': (0.36, 0, 1, 1, 0, 0),
    'jam': (0.36, 0, 1, 1, 0, 0),
    'loss': (0.36, 0, 1, 0, 0, 0),
    'squall': (0.36, 12, 1, 0.60, 7, 0),
    'mag': (0.36, 0, 1, 1, 0, 1),
    'all': (0.36, 8, 1, 0.60, 7, 1),
    'reset': (0.36, 0, 1, 1, 0, 3),
    'turn': (0.36, 8, 1, 0.60, 7, 0),
    'noisy': (0.10, 8, 1, 0.60, 7, 0),
    'mag_dir': (0.36, 0, 1, 1, 0, 2),
    'mag_clear': (0.36, 0, 1, 1, 0, 1),
    'dir_clear': (0.36, 0, 1, 1, 0, 2),
    'all_clear': (0.36, 8, 1, 0.60, 7, 1),
    'mag_repeat': (0.36, 0, 1, 1, 0, 1),
    'mag_flicker': (0.36, 0, 1, 1, 0, 1),
    'mag_late': (0.36, 0, 1, 1, 0, 1),
    'jam_long': (0.36, 0, 1, 1, 0, 0),
    'wind_step': (0.36, 8, 1, 0.60, 7, 0),
    'slow_step': (0.10, 8, 1, 0.60, 7, 0),
}
EXTRA = {
    'v20': (0.20, 0, 1, 1, 0, 0), 'v30': (0.30, 0, 1, 1, 0, 0), 'v50': (0.50, 0, 1, 1, 0, 0),
    'reverse': (0.1, 0, 1, 1, 0, 0), 'abeam': (0.20, 0, 1, 1, 0, 0),
    'offset': (0.3, 0, 1, 1, 0, 0), 'offset_l': (0.3, 0, 1, 1, 0, 0),
    'current': (0.2, 0, 1, 1, 0, 0), 'drift': (0.1, 0, 1, 1, 0, 0),
    'blocked': (0.10, 0, 1, 1, 0, 0), 'dead': (0.2, 0, 1, 0.7, 0, 0),
    'gust': (0.3, 6, 1, 0.7, 0, 0), 'gnss': (0.3, 0, 1, 1, 0, 0),
    'scatter': (0.2, 0, 1, 1, 0, 0), 'grid': (0.5, 2, 1, 1, 0, 0),
    'speed': (0.3, 0, 1, 1, 0, 0), 'compound': (0.2, 6, 1, 0.55, 5, 1),
}
STANDARD = list(CASES)
CASES.update(EXTRA)
GRID = [(0, 0), (18, 0), (18, 7), (0, 7), (0, 14), (18, 14)]
OPTIONS = {'guard': 0, 'damped': 2, 'track': 10, 'survey': 11, 'learn': 15, 'trim': 27,
           'short': 11, 'long': 11, 'los3': 8}
MODES = {'base': 0, 'los': 1, 'pid': 2, 'no_i': 0, 'field': None, 'previous': 2, **dict.fromkeys(OPTIONS, 3)}
JAM_END = {'jam': 21, 'transient': 18, 'jam_long': 60}
MAG_END = {'mag_clear': 23, 'dir_clear': 23, 'all_clear': 23, 'mag_repeat': 23, 'mag_flicker': 22, 'mag_late': 30}
MAG_AGAIN = {'mag_repeat': 31, 'mag_flicker': 23}
PARAMS = """FRAME_CLASS 2
INS_ACCOFFS_X 0.001
INS_ACCOFFS_Y 0.001
INS_ACCOFFS_Z 0.001
INS_ACCSCAL_X 1.001
INS_ACCSCAL_Y 1.001
INS_ACCSCAL_Z 1.001
INS_ACC2OFFS_X 0.001
INS_ACC2OFFS_Y 0.001
INS_ACC2OFFS_Z 0.001
INS_ACC2SCAL_X 1.001
INS_ACC2SCAL_Y 1.001
INS_ACC2SCAL_Z 1.001
SERVO1_FUNCTION 73
SERVO3_FUNCTION 74
SERVO1_MIN 1000
SERVO1_TRIM 1500
SERVO1_MAX 2000
SERVO3_MIN 1000
SERVO3_TRIM 1500
SERVO3_MAX 2000
ARMING_SKIPCHK 0
WP_RADIUS 3
WP_PIVOT_ANGLE 0
TURN_RADIUS 3
PSC_POS_P 0.4
PSC_VEL_P 2
PSC_VEL_I 0.1
PSC_VEL_D 0.02
PSC_VEL_IMAX 1
ATC_STR_ANG_P 5
ATC_STR_RAT_MAX 60
ATC_STR_ACC_MAX 120
ATC_STR_RAT_P 0.2
ATC_STR_RAT_I 0.2
ATC_STR_RAT_FF 0.2
ATC_STR_RAT_D 0
ATC_SPEED_P 0.2
ATC_SPEED_I 0.2
ATC_ACCEL_MAX 1
ATC_BRAKE 1
ATC_STOP_SPEED 0.5
ATC_TURN_MAX_G 0.3
MOT_SLEWRATE 0
MOT_STR_THR_MIX 0.5
CRUISE_THROTTLE 50
CRUISE_SPEED 2
FS_EKF_THRESH 0.8
EK3_SRC1_YAW 1
LOG_DISARMED 1
"""


class Link:
    def __init__(self, conn, proc, speedup):
        self.conn = conn
        self.proc = proc
        self.interval = 0.45 / speedup
        self.send_at = 0
        self.clock = 0
        self.mode = -1
        self.events = []

    def wait(self, accept, timeout=35):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and self.proc.poll() is None:
            now = time.monotonic()
            if now >= self.send_at:
                self.conn.mav.heartbeat_send(6, 8, 0, 0, 4)
                self.send_at = now + self.interval
            m = self.conn.recv_match(blocking=True, timeout=self.interval)
            if m is None or m.get_srcComponent() != 1:
                continue
            typ = m.get_type()
            if typ in ('GLOBAL_POSITION_INT', 'ATTITUDE', 'SYSTEM_TIME'):
                self.clock = max(self.clock, m.time_boot_ms * 0.001)
            if typ == 'HEARTBEAT' and m.custom_mode != self.mode:
                self.mode = m.custom_mode
                self.events.append([self.clock, 'MODE', self.mode])
            if typ == 'STATUSTEXT':
                self.events.append([self.clock, 'TEXT', m.text])
            if typ == 'MISSION_ITEM_REACHED':
                self.events.append([self.clock, 'REACHED', m.seq])
            if accept(m):
                return m
        raise RuntimeError(f'SITL timeout or exit {self.proc.poll()}: {self.events[-10:]}')

    def upload(self, case, length=LENGTH):
        mav = self.conn.mav
        route = GRID if case == 'grid' else [(0, 0), (length, 0)]
        if case == 'speed':
            route = [(0, 0), (9, 0), None, (LENGTH, 0)]
        self.last_wp = len(route) - 1
        mav.mission_count_send(1, 1, len(route))
        while True:
            msg = self.wait(lambda m: m.get_type() in ('MISSION_REQUEST', 'MISSION_REQUEST_INT', 'MISSION_ACK'))
            if msg.get_type() == 'MISSION_ACK':
                if msg.type != 0:
                    raise RuntimeError(f'upload rejected {msg.type}')
                return
            if route[msg.seq] is None:
                mav.mission_item_int_send(1, 1, msg.seq, 2, 178, 0, 1, 1, 0.2, -1, 0, 0, 0, 0)
                continue
            n, e = route[msg.seq]
            lat = HOME[0] + math.degrees(n / 6378137.0)
            lon = HOME[1] + math.degrees(e / (6378137.0 * math.cos(math.radians(HOME[0]))))
            mav.mission_item_int_send(1, 1, msg.seq, 6, 16, 0, 1, 0, 0, 0, 0, round(lat * 1e7), round(lon * 1e7), 0)

    def start(self, case, speed, velocity_i, enabled, settings):
        mav = self.conn.mav
        self.wait(lambda m: m.get_type() == 'HEARTBEAT')
        mav.request_data_stream_send(1, 1, 0, 3, 1)
        self.wait(lambda m: m.get_type() == 'GPS_RAW_INT' and m.fix_type >= 3)
        self.wait(lambda m: m.get_type() == 'EKF_STATUS_REPORT' and m.flags & 16 and self.clock >= 20)
        for key, expected in [('ARMING_SKIPCHK', 0), ('WP_SPEED', speed), ('PSC_VEL_I', velocity_i),
                              ('USV_NAV_MODE', enabled), ('SERVO1_FUNCTION', 73), ('SERVO3_FUNCTION', 74),
                              *settings.items()]:
            if expected is None:
                continue
            for _ in range(4):
                mav.param_request_read_send(1, 1, key.encode(), -1)
                until = self.clock + 3
                val = self.wait(lambda m: (m.get_type() == 'PARAM_VALUE' and m.param_id == key) or self.clock >= until)
                if val.get_type() == 'PARAM_VALUE' and val.param_id == key:
                    break
            else:
                raise RuntimeError('no readback for ' + key)
            if abs(val.param_value - expected) > 0.0001:
                raise ValueError((key, expected, val.param_value))
        self.upload(case)
        for _ in range(8):
            mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            ack = self.wait(lambda m: m.get_type() == 'COMMAND_ACK' and m.command == 400)
            if ack.result == 0:
                break
            until = self.clock + 3
            self.wait(lambda m: self.clock >= until)
        else:
            raise RuntimeError(f'arming denied: {self.events[-10:]}')
        self.wait(lambda m: m.get_type() == 'HEARTBEAT' and m.base_mode & 128, timeout=6)
        mav.set_mode_send(1, 1, 10)
        self.wait(lambda m: self.mode == 10)


def read_csv(path):
    with path.open() as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def one(binary, root, case, variant, repeat, speedup, instance, takeover=None, interrupt=None):
    os.environ['MAVLINK20'] = '1'
    from pymavlink import mavutil

    speed, wind, left, right, heel, fault = CASES[case]
    duration = 145 if speed > 0.2 else 405
    if fault:
        duration = 100
    if case in ('grid', 'speed'):
        duration = 250
    path = root / f'{case}-{variant}-{repeat}'
    path.mkdir(parents=True)
    phase = repeat * 2.0 * math.pi / 3
    env = dict(os.environ, USV_LAB='1', USV_WIND=str(wind), USV_LEFT=str(left),
               USV_RIGHT=str(right), USV_HEEL=str(heel), USV_MAG=str(fault), USV_PHASE=str(phase),
               USV_JAM=str(JAM_END.get(case, 0)), USV_MAG_END=str(MAG_END.get(case, 0)),
               USV_MAG_AGAIN=str(MAG_AGAIN.get(case, 0)), USV_STEP=str(int(case in ('wind_step', 'slow_step'))))
    env.update(USV_CURRENT=str({'current': 0.08, 'drift': 0.75, 'compound': 0.08}.get(case, 0)),
               USV_DEAD=str(0.12 if case == 'dead' else 0.032), USV_BLOCK=str(int(case == 'blocked')),
               USV_OFFSET=str({'offset': 1.5, 'offset_l': -0.75}.get(case, 0)),
               USV_GUST=str(int(case in ('gust', 'compound'))))
    env.pop('USV_RESET_DUE', None)
    env.pop('USV_SCATTER', None)
    if case == 'scatter':
        env['USV_SCATTER'] = '1'
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    conn = mavutil.mavlink_connection('udpin:127.0.0.1:%d' % port, source_system=255, source_component=190)
    extra = 'SIM_GPS1_VERR_X 0.28\nSIM_GPS1_VERR_Y 0.28\n' if case == 'noisy' else ''
    if case == 'scatter':
        extra += 'SIM_GPS1_NOISE 0.8\nSIM_GPS1_ACC 1.5\nSIM_GPS1_VERR_X 0.10\nSIM_GPS1_VERR_Y 0.10\n'
    settings = {}
    if variant in OPTIONS:
        settings['USV_NAV_OPT'] = OPTIONS[variant]
        if variant == 'trim':
            settings.update(USV_FF_LOW=-0.15, USV_FF_HIGH=-0.22)
        settings['USV_NAV_LOOK'] = {'short': 0.6, 'long': 2.4}.get(variant, 1.6)
        extra += ''.join(f'{key} {value}\n' for key, value in settings.items())
    velocity_i = 0 if variant == 'no_i' else 0.1
    params = PARAMS.replace('PSC_VEL_I 0.1\n', f'PSC_VEL_I {velocity_i}\n')
    if MODES[variant]:
        extra += f'USV_NAV_MODE {MODES[variant]}\n'
    (path / 'boat.parm').write_text(params + f'WP_SPEED {speed}\n' + extra)
    heading = {'turn': 160, 'reverse': 180, 'abeam': 90}.get(case, 0)
    args = [str(binary), '--model', 'motorboat-skid', '--speedup', str(min(10, speedup)), '--instance', str(instance),
            '--defaults', 'boat.parm', '--home', f'{HOME[0]},{HOME[1]},584,{heading}',
            '--serial0', f'udpclient:127.0.0.1:{port}']
    with (path / 'sitl.log').open('w') as log:
        proc = subprocess.Popen(args, cwd=path, env=env, stdout=log, stderr=subprocess.STDOUT)
        peer = Link(conn, proc, speedup)
        try:
            peer.start(case, speed, velocity_i, MODES[variant], settings)
            start = peer.clock
            if speedup > 10:
                # Keep the first AUTO update and the simulator timebase change on separate cycles.
                peer.wait(lambda m: peer.clock >= start + 1)
                conn.mav.param_set_send(1, 1, b'SIM_SPEEDUP', speedup, 9)
                peer.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == 'SIM_SPEEDUP'
                          and abs(m.param_value - speedup) < 0.01, timeout=5)
            deadline = start + duration
            outcome = 'timeout'
            if case in ('speed', 'gnss'):
                peer.wait(lambda m: peer.clock >= start + 12)
                if case == 'speed':
                    conn.mav.command_long_send(1, 1, 178, 0, 1, 0.5, -1, 0, 0, 0, 0)
                    ack = peer.wait(lambda m: m.get_type() == 'COMMAND_ACK' and m.command == 178)
                    if ack.result:
                        raise ValueError('speed command rejected')
                else:
                    conn.mav.param_set_send(1, 1, b'SIM_GPS1_ENABLE', 0, 9)
                    peer.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == 'SIM_GPS1_ENABLE'
                              and m.param_value == 0)
                peer.events.append([peer.clock, 'INJECT', case])
            if takeover is not None:
                peer.wait(lambda m: m.get_type() == 'STATUSTEXT' and 'AUTO paused' in m.text)
                conn.mav.set_mode_send(1, 1, takeover)
                peer.wait(lambda m: peer.mode == takeover, timeout=5)
                deadline = peer.clock + 10
                outcome = 'takeover'
            if interrupt:
                peer.wait(lambda m: m.get_type() == 'STATUSTEXT' and 'AUTO paused' in m.text)
                if interrupt == 'edit':
                    peer.upload(case, 31)
                elif interrupt == 'disarm':
                    conn.mav.command_long_send(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0)
                    check_ack = peer.wait(lambda m: m.get_type() == 'COMMAND_ACK' and m.command == 400)
                    if check_ack.result:
                        raise ValueError('disarm denied')
                else:
                    key = 'USV_NAV_MODE' if interrupt == 'disable' else 'USV_NAV_OPT'
                    conn.mav.param_set_send(1, 1, key.encode(), 0, 9)
                    peer.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == key and m.param_value == 0)

            def finished(m):
                nonlocal outcome, deadline
                if outcome == 'timeout':
                    if (m.get_type() == 'MISSION_ITEM_REACHED' and m.seq == peer.last_wp) or (
                            m.get_type() == 'STATUSTEXT' and m.text == f'Reached waypoint #{peer.last_wp}'):
                        outcome = 'reached'
                    elif peer.mode != 10:
                        outcome = 'hold' if peer.mode == 4 else 'mode_exit'
                    if outcome != 'timeout':
                        deadline = peer.clock + (5 if outcome == 'hold' else 1)
                return peer.clock >= deadline

            peer.wait(finished, timeout=max(60, duration * 6 / speedup))
            if takeover is not None:
                modes = [v for _, k, v in peer.events if k == 'MODE']
                if modes[modes.index(10):] != [10, takeover] or any('resuming AUTO' in str(e) for e in peer.events):
                    raise RuntimeError(f'failed takeover: {peer.events}')
        finally:
            (path / 'events.json').write_text(json.dumps(peer.events, indent=1))
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            conn.close()
    truth = read_csv(path / 'truth.csv')
    nav = read_csv(path / 'nav.csv')
    if interrupt:
        if outcome != 'hold' or any('resuming AUTO' in str(e) for e in peer.events):
            raise RuntimeError(f'failed cancellation: {interrupt} {peer.events[-8:]}')
        if interrupt != 'disarm' and any(r['left'] != 1500 or r['right'] != 1500 for r in truth[-20:]):
            raise RuntimeError(f'non-neutral after {interrupt}')
    if len(truth) < 50 or len(nav) < 50 or not any(r['left'] != r['right'] or r['left'] != 1500 for r in truth):
        raise RuntimeError(f'incomplete data: {path}')
    meta = dict(case=case, variant=variant, repeat=repeat, phase=phase, inputs=CASES[case], speedup=speedup,
                length=LENGTH, outcome=outcome, start=start, end=peer.clock, limit=duration,
                heading=heading, takeover=takeover, interrupt=interrupt,
                sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
    (path / 'run.json').write_text(json.dumps(meta, indent=1))
    print(path.name, outcome, 't/N/E/max|E|/yaw/sum|deg|', [round(x, 2) for x in (
        truth[-1]['t'], truth[-1]['n'], truth[-1]['e'], max(abs(r['e']) for r in truth),
        truth[-1]['yaw'], sum(abs(r['rate']) for r in truth)/10)], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=pathlib.Path)
    parser.add_argument('output', type=pathlib.Path)
    parser.add_argument('--cases', choices=CASES, nargs='+', default=STANDARD)
    parser.add_argument('--variants', choices=MODES, nargs='+', default=['base', 'los', 'pid'])
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--speedup', type=int, default=25)
    parser.add_argument('--instance', type=int, default=5)
    parser.add_argument('--jobs', type=int, default=6)
    parser.add_argument('--takeovers', action='store_true', help='only test interruptions during a temporary magnetic fault')
    parser.add_argument('--interruptions', action='store_true', help='cancel mode 3 restart authority while paused')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    if args.interruptions:
        for index, change in enumerate(('edit', 'disarm', 'disable', 'options')):
            one(args.binary.resolve(), args.output, 'mag_clear', 'survey', index, args.speedup,
                args.instance+index, interrupt=change)
        return
    if args.takeovers:
        for index, mode in enumerate((0, 4, 5, 11, 15)):
            one(args.binary.resolve(), args.output, 'mag_clear', args.variants[0] if len(args.variants) == 1 else 'pid',
                index, args.speedup, args.instance+index, mode)
        return
    cases = [(c, v, n) for n in range(args.repeat) for c in args.cases for v in args.variants]
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs) as pool:
        futures = [pool.submit(one, args.binary.resolve(), args.output, *trial, args.speedup, args.instance+i)
                   for i, trial in enumerate(cases)]
        failures = []
        for future in concurrent.futures.as_completed(futures):
            try:
                future.result()
            except Exception as exc:
                trial = cases[futures.index(future)]
                print('FAILED', trial, exc, flush=True)
                failures.append(trial)
        if failures:
            raise RuntimeError(f'Incomplete runs: {failures}')


if __name__ == '__main__':
    main()
