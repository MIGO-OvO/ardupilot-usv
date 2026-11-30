"""AP_FLAKE8_CLEAN: local-only smoke scenarios for a freshly built Rover SITL.

Never connects to an existing vehicle: starts its own simulator, private UDP
loopback port and temporary storage. Requires the existing pymavlink environment.
"""
import argparse
import json
import os
import pathlib
import socket
import struct
import subprocess
import tempfile
import time

os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil  # noqa: E402 (MAVLINK20 must be set before importing pymavlink)

DURATION_CASES = {'legacy_sampling': (0, 260), 'long_sampling': (2048, 2300)}
SCENARIOS = ('success', 'skip', 'failed_loiter', 'failed_hold', 'no_admission', 'link_loss', 'owner_loss',
             'loiter_takeover', 'manual_takeover', 'rtl_takeover', 'skid_quiet_loiter', 'legacy_loiter_fallback',
             *DURATION_CASES)
BOAT_TIDE_PARMS = (
    'FRAME_CLASS 2\nLOIT_USV_MODE 1\nWP_RADIUS 0.5\nLOIT_RADIUS 1.0\n'
    'SERVO1_FUNCTION 73\nSERVO3_FUNCTION 74\n'
    'CRUISE_SPEED 2.0\nCRUISE_THROTTLE 20\nWP_SPEED 1.2\n'
    'SIM_TIDE_DIR 0\nSIM_TIDE_SPEED 0.25\n'
)
FRAME = struct.Struct('<BBQHHH')
OFFER, READY, START, ACCEPTED, DONE, SKIP, FAILED_LOITER, FAILED_HOLD, CANCEL = range(1, 10)


def sampling(msg, kind):
    return (msg.get_type() == 'V2_EXTENSION' and msg.message_type == 31021
            and (msg.get_srcSystem(), msg.get_srcComponent()) == (1, 1)
            and (msg.target_system, msg.target_component) == (1, 191)
            and FRAME.unpack_from(bytes(msg.payload))[:2] == (1, kind))


class Peer:
    def __init__(self, connection, speedup):
        self.connection = connection
        self.tx_interval = min(0.15, 0.8 / speedup)
        self.payload_enabled = True
        self.owner = None
        self.last_tx = 0
        self.max_seq = 0
        self.starts = 0
        self.texts = []
        self.record_servos = False
        self.servo_samples = []

    def named(self, name, value, component=191, system=1):
        mav = self.connection.mav
        mav.srcSystem, mav.srcComponent = system, component
        try:
            mav.named_value_float_send(0, name.encode(), float(value))
        finally:
            mav.srcSystem, mav.srcComponent = 255, 190

    def sample_reply(self, kind, identity, component=191, system=1):
        mav = self.connection.mav
        mav.srcSystem, mav.srcComponent = system, component
        try:
            mav.v2_extension_send(0, 1, 1, 31021, FRAME.pack(1, kind, *identity).ljust(249, b'\0'))
        finally:
            mav.srcSystem, mav.srcComponent = 255, 190

    def wait(self, predicate, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if time.monotonic() - self.last_tx >= self.tx_interval:
                self.connection.mav.heartbeat_send(6, 8, 0, 0, 4)
                if self.payload_enabled:
                    self.named('USV_PKT', 1)
                if self.owner is not None:
                    self.sample_reply(ACCEPTED, self.owner)
                self.last_tx = time.monotonic()
            msg = self.connection.recv_match(blocking=True, timeout=min(0.1, self.tx_interval))
            if msg is None:
                continue
            if msg.get_type() == 'MISSION_CURRENT':
                self.max_seq = max(self.max_seq, msg.seq)
            if sampling(msg, START):
                self.starts += 1
            if msg.get_type() == 'STATUSTEXT':
                self.texts.append(str(msg.text))
                self.texts = self.texts[-12:]
            if self.record_servos and msg.get_type() == 'SERVO_OUTPUT_RAW':
                self.servo_samples.append((msg.servo1_raw, msg.servo3_raw))
            if predicate(msg):
                return msg
        raise AssertionError('SITL wait timeout; recent status: ' + repr(self.texts))

    def assert_mode_for(self, expected, duration=2):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            msg = self.wait(lambda m: m.get_type() == 'HEARTBEAT' and m.get_srcComponent() == 1, timeout=5)
            assert msg.custom_mode == expected, 'expected mode %s, got %s' % (expected, msg.custom_mode)

    def assert_sampling_for(self, duration_s, speedup):
        def fcu_time(msg):
            return msg.get_type() == 'SYSTEM_TIME' and msg.get_srcComponent() == 1

        deadline_ms = self.wait(fcu_time).time_boot_ms + duration_s * 1000

        def reached_duration(msg):
            assert not sampling(msg, CANCEL), f'sampling cancelled before {duration_s}s: {self.texts}'
            if msg.get_type() == 'HEARTBEAT' and msg.get_srcComponent() == 1:
                assert msg.custom_mode == 10, f'left AUTO before {duration_s}s: {self.texts}'
            return fcu_time(msg) and msg.time_boot_ms >= deadline_ms

        self.wait(reached_duration, timeout=duration_s * 2 / speedup + 30)

    def upload(self, timeout_s, extended=0):
        mav = self.connection.mav
        mav.mission_count_send(1, 1, 4)
        while True:
            msg = self.wait(lambda m: m.get_type() in ('MISSION_REQUEST', 'MISSION_REQUEST_INT', 'MISSION_ACK'))
            if msg.get_type() == 'MISSION_ACK':
                assert msg.type == 0, 'mission upload rejected: %s' % msg.type
                return
            seq = msg.seq
            assert seq in (0, 1, 2, 3)
            command = 42702 if seq == 2 else 16
            p1, p2, p3 = (1, timeout_s, extended) if seq == 2 else (0, 0, 0)
            lat, lon = ((0, 0) if seq == 2 else (-35.362938 + seq * 0.00004, 149.165085))
            mav.mission_item_int_send(1, 1, seq, 6, command, 0, 1, p1, p2, p3, 0,
                                      round(lat * 1e7), round(lon * 1e7), 0)


def scenario(binary, name, instance=178):
    extended_timeout, duration_s = DURATION_CASES.get(name, (1800, 0))
    boat_test = name in ('skid_quiet_loiter', 'legacy_loiter_fallback')
    speedup = 16 if duration_s else (4 if boat_test else 2)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.bind(('127.0.0.1', 0))
        port = reservation.getsockname()[1]
    connection = mavutil.mavlink_connection(
        'udpin:127.0.0.1:%d' % port, source_system=255, source_component=190)
    with tempfile.TemporaryDirectory(prefix='usv-sitl-') as directory:
        defaults = pathlib.Path(directory) / 'boat.parm'
        defaults.write_text(BOAT_TIDE_PARMS if boat_test else 'FRAME_CLASS 2\nWP_RADIUS 0.1\nLOIT_RADIUS 2\n')
        model = 'motorboat-skid' if boat_test else 'rover'
        with open(pathlib.Path(directory) / 'sitl.log', 'w') as output:
            process = subprocess.Popen([str(binary), '--model', model, '--speedup', str(speedup),
                                        '--instance', str(instance), '--defaults', str(defaults),
                                        '--home', '-35.362938,149.165085,584,0',
                                        '--serial0', 'udpclient:127.0.0.1:%d' % port],
                                       cwd=directory, stdout=output, stderr=subprocess.STDOUT)
            try:
                peer = Peer(connection, speedup)
                peer.wait(lambda m: m.get_type() == 'HEARTBEAT' and m.get_srcComponent() == 1)
                connection.mav.request_data_stream_send(1, 1, 0, 20 if boat_test else 4, 1)
                connection.mav.param_set_send(1, 1, b'ARMING_CHECK', 0, 9)
                if name == 'legacy_loiter_fallback':
                    connection.mav.param_set_send(1, 1, b'LOIT_USV_MODE', 0, 9)
                    peer.wait(lambda m: m.get_type() == 'PARAM_VALUE'
                              and str(m.param_id).rstrip('\0') == 'LOIT_USV_MODE'
                              and int(round(m.param_value)) == 0)
                peer.wait(lambda m: m.get_type() == 'GPS_RAW_INT' and m.fix_type >= 3, timeout=60)
                peer.wait(lambda m: m.get_type() == 'EKF_STATUS_REPORT' and m.flags & 16, timeout=60)
                peer.upload(255, extended_timeout)
                connection.mav.command_long_send(1, 1, 400, 0, 1, 21196, 0, 0, 0, 0, 0)
                peer.wait(lambda m: m.get_type() == 'HEARTBEAT' and m.base_mode & 128)
                connection.mav.set_mode_send(1, 1, 10)
                first_offer = peer.wait(lambda m: sampling(m, OFFER), timeout=60)
                identity = FRAME.unpack_from(bytes(first_offer.payload))[2:]
                assert identity[1:] == (1, 1, 0)
                # Drop the first offer. A repeated offer has the same identity and does not start the detector.
                another = peer.wait(lambda m: sampling(m, OFFER))
                assert identity == FRAME.unpack_from(bytes(another.payload))[2:]
                peer.sample_reply(READY, identity)
                trigger = peer.wait(lambda m: sampling(m, START), timeout=8)
                assert identity == FRAME.unpack_from(bytes(trigger.payload))[2:]
                peer.max_seq = 2
                if name != 'no_admission':
                    peer.sample_reply(ACCEPTED, identity)
                    if name not in ('link_loss', 'owner_loss'):
                        peer.owner = identity
                if name in ('success', 'skip', 'skid_quiet_loiter', 'legacy_loiter_fallback') or duration_s:
                    if name == 'skid_quiet_loiter':
                        peer.servo_samples.clear()
                        peer.record_servos = True
                        peer.assert_sampling_for(24, speedup)
                        peer.record_servos = False
                        assert len(peer.servo_samples) >= 20, (
                            f'insufficient servo samples during quiet window: {len(peer.servo_samples)}')
                        quiet_neutral = [s for s in peer.servo_samples if 1495 <= s[0] <= 1505 and 1495 <= s[1] <= 1505]
                        assert len(quiet_neutral) >= 10, (
                            f'expected neutral quiet drift inside expanded radius, got {peer.servo_samples[:15]}')
                        for s1, s3 in peer.servo_samples:
                            assert 1380 <= s1 <= 1620 and 1380 <= s3 <= 1620, (
                                f'skid thrusters exceeded quiet envelope: servo1={s1}, servo3={s3}')
                        assert any(abs(s1 - 1500) > 5 or abs(s3 - 1500) > 5 for s1, s3 in peer.servo_samples), (
                            f'expected gentle outer recovery against tide, got {peer.servo_samples[-15:]}')
                    peer.named('USV_DONE', identity[1])
                    peer.sample_reply(DONE, identity, component=190)
                    peer.sample_reply(DONE, (identity[0] ^ 1, *identity[1:]))
                    if duration_s:
                        peer.assert_sampling_for(duration_s, speedup)
                    elif name != 'skid_quiet_loiter':
                        peer.assert_mode_for(10, duration=1)
                    assert peer.max_seq == 2
                    peer.sample_reply(SKIP if name == 'skip' else DONE, identity)
                    peer.wait(lambda m: m.get_type() == 'MISSION_CURRENT' and m.seq == 3)
                elif name in ('loiter_takeover', 'manual_takeover', 'rtl_takeover'):
                    takeover_mode = {'loiter_takeover': 5, 'manual_takeover': 0, 'rtl_takeover': 11}[name]
                    connection.mav.set_mode_send(1, 1, takeover_mode)
                    cancelled = peer.wait(lambda m: sampling(m, CANCEL))
                    assert identity == FRAME.unpack_from(bytes(cancelled.payload))[2:]
                    peer.sample_reply(FAILED_LOITER, identity)
                    peer.assert_mode_for(takeover_mode)
                    assert peer.max_seq == 2
                else:
                    mode, reason = {
                        'failed_loiter': (5, 'USV: sampling failed, LOITER'),
                        'failed_hold': (4, 'USV: sampling failed, HOLD'),
                        'no_admission': (4, 'USV: sampling start unconfirmed, HOLD'),
                        'link_loss': (4, 'USV: sampling lost companion, HOLD'),
                        'owner_loss': (4, 'USV: sampling owner link lost, HOLD'),
                    }[name]
                    if name in ('failed_loiter', 'failed_hold'):
                        peer.sample_reply(FAILED_LOITER if mode == 5 else FAILED_HOLD, identity)
                    else:
                        if name == 'link_loss':
                            peer.payload_enabled = False
                        cancelled = peer.wait(lambda m: sampling(m, CANCEL), timeout=25)
                        assert identity == FRAME.unpack_from(bytes(cancelled.payload))[2:]
                    if reason not in peer.texts:
                        peer.wait(lambda m: m.get_type() == 'STATUSTEXT' and reason == m.text)
                    peer.sample_reply(DONE, identity)
                    peer.assert_mode_for(mode)
                    assert peer.max_seq == 2
                assert peer.starts == 1
                print(json.dumps({'scenario': name, 'sample_id': identity[1], 'duration_s': duration_s,
                                  'max_mission_seq': peer.max_seq, 'result': 'passed'}), flush=True)
            finally:
                connection.close()
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=pathlib.Path, required=True)
    parser.add_argument('--scenario', choices=SCENARIOS + ('all',), default='all')
    parser.add_argument('--instance', type=int, default=178)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    for name in SCENARIOS if args.scenario == 'all' else (args.scenario,):
        scenario(binary, name, args.instance)
