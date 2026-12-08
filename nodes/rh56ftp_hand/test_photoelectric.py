"""No hardware: sticky input validation, write inhibition and real bus/exit checks."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import uuid
from unittest.mock import Mock, patch

from photoelectric import PhotoelectricInterlock
from rh56ftp_node import WholeHandPauseNode, Snapshot, _clock_id, monotonic_us
from test_pause_policy import Link


def optical(value=1, **updates):
    return dict(dict(msg_type='PhotoelectricState', version='1.0', publisher_id='aviator_photoelectric',
                     channel='X1', clock_id='test', session_id='optical', sequence=1,
                     sample_mono_us=1_000_000, valid=True, value=value), **updates)


class InputTests(unittest.TestCase):
    def test_startup_identity_replay_and_sticky_zero(self):
        gate = PhotoelectricInterlock({'enabled': True}, clock_id='test')
        self.assertFalse(gate.status(1_000_000)['write_allowed'])
        for field, value in [('publisher_id', 'other'), ('clock_id', 'other'), ('channel', 'X2')]:
            gate.receive(optical(**{field: value}), 1_000_000)
            self.assertFalse(gate.status(1_000_000)['write_allowed'])
        gate.receive(optical(), 1_000_000)
        self.assertTrue(gate.status(1_000_000)['write_allowed'])
        gate.receive(optical(0), 1_000_000)  # replay
        self.assertTrue(gate.status(1_000_000)['write_allowed'])
        gate.receive(optical(0, sequence=2), 1_000_000)
        gate.receive(optical(1, sequence=3), 1_000_000)
        self.assertTrue(gate.status(1_000_000)['latched'])
        self.assertFalse(gate.status(1_000_000)['write_allowed'])

    def test_zero_before_arming_and_unavailable_after_arming(self):
        for scenario in ('startup_zero', 'timeout', 'late_one', 'bad_value'):
            with self.subTest(scenario=scenario):
                gate = PhotoelectricInterlock({'enabled': True}, clock_id='test')
                if scenario == 'startup_zero':
                    gate.receive(optical(0), 1_000_000)
                else:
                    gate.receive(optical(), 1_000_000)
                    if scenario == 'bad_value':
                        gate.receive(optical(value=True, sequence=2), 1_000_001)
                    elif scenario == 'late_one':
                        gate.receive(optical(sequence=2, sample_mono_us=1_500_000), 1_500_000)
                self.assertTrue(gate.status(1_500_000)['latched'])

    def test_invalid_500ms_boundary_repeats_and_silence(self):
        for repeat in (False, True):
            with self.subTest(repeat=repeat):
                gate = PhotoelectricInterlock({'enabled': True}, clock_id='test')
                gate.receive(optical(), 1_000_000)
                gate.receive(optical(valid=False, sequence=2), 1_100_000)
                if repeat:
                    for seq, now in enumerate(range(1_150_000, 1_600_000, 50_000), 3):
                        gate.receive(optical(valid=False, sequence=seq), now)
                self.assertEqual(gate.sample, 1_000_000)
                self.assertTrue(gate.status(1_599_999)['write_allowed'])
                self.assertTrue(gate.status(1_600_000)['latched'])
                self.assertIn('invalid', gate.reason)
                gate.receive(optical(sequence=100, sample_mono_us=1_600_000), 1_600_000)
                self.assertFalse(gate.status(1_600_000)['write_allowed'])

    def test_invalid_recovery_resets_timer_and_zero_is_immediate(self):
        gate = PhotoelectricInterlock({'enabled': True}, clock_id='test')
        gate.receive(optical(), 1_000_000)
        gate.receive(optical(valid=False, sequence=2), 1_100_000)
        gate.receive(optical(sequence=3, sample_mono_us=1_599_999), 1_599_999)
        gate.receive(optical(valid=False, sequence=4, sample_mono_us=1_599_999), 1_600_000)
        self.assertTrue(gate.status(2_099_999)['write_allowed'])
        gate.receive(optical(0, sequence=5, sample_mono_us=2_099_999), 2_099_999)
        self.assertTrue(gate.status(2_099_999)['latched'])
        self.assertEqual(gate.reason, 'Photoelectric X1=0')

    def test_invalid_startup_cannot_arm_and_replay_cannot_extend_sample(self):
        gate = PhotoelectricInterlock({'enabled': True}, clock_id='test')
        gate.receive(optical(valid=False), 1_000_000)
        self.assertFalse(gate.status(2_000_000)['write_allowed'])
        self.assertFalse(gate.latched)
        gate.receive(optical(sequence=2, sample_mono_us=2_000_000), 2_000_000)
        gate.receive(optical(sequence=3, sample_mono_us=2_000_000), 2_400_000)
        self.assertTrue(gate.status(2_499_999)['write_allowed'])
        self.assertTrue(gate.status(2_500_000)['latched'])

    def test_invalid_at_expired_sample_cannot_start_grace(self):
        gate = PhotoelectricInterlock({'enabled': True}, clock_id='test')
        gate.receive(optical(), 1_000_000)
        gate.receive(optical(valid=False, sequence=2), 1_500_000)
        self.assertTrue(gate.latched)
        self.assertEqual(gate.reason, 'Photoelectric X1 sample expired')

    def test_no_writes_on_timeout_fault_revoke_shutdown_or_new_action(self):
        sys.path.insert(0, str(Path(__file__).parents[1] / 'xCoreSDK_hand'))
        from policy import EventHandNode
        for node_type in (WholeHandPauseNode, EventHandNode):
            for paused in (False, True):
                with self.subTest(node=node_type.__name__, paused=paused), patch('photoelectric.now_us', return_value=1_000_000):
                    links = {side: Link() for side in ('left', 'right')}
                    node = node_type(links, clock_id='test')
                    node.diag = Mock()
                    gate = node.photoelectric = PhotoelectricInterlock({'enabled': True}, clock_id='test')
                    node._safe_pose(force_open=True)
                    self.assertTrue(all(not link.events for link in links.values()))
                    gate.receive(optical(), 1_000_000)
                    node._write_targets({side: [500, 0, 0, 0, 0, 0] for side in links})
                    if paused:
                        node._write_targets({side: [-1] * 6 for side in links})
                    node.command_valid = True
                    before = {side: list(link.events) for side, link in links.items()}
                    gate.receive(optical(0, sequence=2), 1_000_000)
                    for error in (0, 4):
                        for side in links:
                            node.snapshots[side] = Snapshot(dict(angle=[0]*6, err=[error]*6,
                                **{key: [0]*6 for key in ('force', 'current', 'status', 'temp')}), 1_000_000)
                        node.supervise(2_000_000)
                        node._safe_pose()
                        node._safe_pose(force_open=True)  # shutdown cannot open
                        self.assertFalse(node.handle_command('hand.command', '{}', 2_000_000))
                        for phase in ('angle', 'pause', 'clear_error', 'speed', 'force', 'mode'):
                            with self.assertRaisesRegex(RuntimeError, 'inhibits'):
                                node._write_call('left', phase, lambda: links['left'].write_pause())
                    gate.receive(optical(1, sequence=3), 1_000_000)
                    self.assertFalse(node.make_state(1_000_000)['command_valid'])
                    self.assertEqual(before, {side: link.events for side, link in links.items()})


class ProcessTests(unittest.TestCase):
    def test_bus_zero_burst_blocks_later_commands_watchdog_and_shutdown(self):
        self.run_bus_case('modbus')

    def test_sdk_bus_zero_burst_blocks_queued_commands_and_shutdown(self):
        self.run_bus_case('sdk')

    def test_modbus_normal_error_stops_stream_and_opens_with_healthy_x1(self):
        self.run_bus_case('modbus', emergency=False)

    def test_sdk_normal_error_revocation_opens_with_healthy_x1(self):
        self.run_bus_case('sdk', emergency=False)

    def run_bus_case(self, backend, emergency=True):
        import zmq
        with tempfile.TemporaryDirectory() as folder, zmq.Context() as context:
            root = Path(folder)
            pub, sub = context.socket(zmq.PUB), context.socket(zmq.SUB)
            pub.setsockopt(zmq.LINGER, 0)
            sub.setsockopt(zmq.LINGER, 0)
            pub.bind('tcp://127.0.0.1:*')
            sub.bind('tcp://127.0.0.1:*')
            sub.subscribe('hand.state')
            endpoint = pub.getsockopt_string(zmq.LAST_ENDPOINT)
            state_endpoint = sub.getsockopt_string(zmq.LAST_ENDPOINT)
            config = root / 'system.yaml'
            config.write_text('photoelectric_emergency: {enabled: true, timeout_ms: 500}\n')
            writes = root / 'writes.jsonl'
            log = (root / 'process.log').open('w')
            child = subprocess.Popen([sys.executable, __file__, '--child', str(writes), backend,
                '--endpoint', endpoint, '--state-endpoint', state_endpoint,
                '--photoelectric-system-config', str(config), '--state-hz', '50'], stdout=log, stderr=log)
            seq = 0
            epoch = str(uuid.uuid4())

            def send(value=1, target=0, valid=True, send_command=True):
                nonlocal seq
                seq += 1
                now = monotonic_us()
                evidence = optical(value, sequence=seq, sample_mono_us=now, clock_id=_clock_id())
                pub.send_multipart([b'photoelectric.state', json.dumps(evidence).encode()])
                if not send_command:
                    return
                command = dict(msg_type='HandCommand', version='1.0', sequence=seq,
                    timestamp=time.time_ns()//1000, sample_mono_us=now, clock_id=_clock_id(),
                    publisher_id='test', session_id='test', control_epoch=epoch, valid=valid,
                    mode='NORMALIZED_POSITION', hold_after_motion=True,
                    origin=dict(publisher_id='test', session_id='test', sequence=seq,
                                sample_mono_us=now, clock_id=_clock_id()),
                    hands={s: dict(drive_position_normalized=[.5]+[target]*5) for s in ('left', 'right')})
                pub.send_multipart([b'hand.command', json.dumps(command).encode()])

            def wait(predicate, timeout=4, **send_args):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    send(**send_args)
                    if sub.poll(20):
                        state = json.loads(sub.recv_multipart()[1])
                        if predicate(state):
                            return state
                    self.assertIsNone(child.poll(), (root / 'process.log').read_text())
                self.fail((root / 'process.log').read_text())

            try:
                wait(lambda s: s['command_valid'] and all(
                    h['drive_position_normalized'] == [.5, 0, 0, 0, 0, 0] for h in s['hands'].values()))
                if not emergency:
                    # Ordinary Core ERROR calls allow(false): Modbus stops its
                    # stream; SDK sends valid=false. Neither latches the X1 gate.
                    before = writes.read_text()
                    state = wait(lambda s: not s['command_valid'] and all(
                        h['drive_position_normalized'] == [.5, 1, 1, 1, 1, 1]
                        for h in s['hands'].values()),
                        send_command=backend == 'sdk', valid=False)
                    self.assertTrue(state['photoelectric']['write_allowed'])
                    self.assertFalse(state['photoelectric']['latched'])
                    self.assertNotEqual(before, writes.read_text(), 'ordinary ERROR did not write open targets')
                    child.terminate()
                    self.assertEqual(child.wait(timeout=5), 0)
                    return
                send(value=0)
                send(value=1)
                wait(lambda s: s['photoelectric']['latched'])
                before = writes.read_text()
                end = time.monotonic() + .4
                while time.monotonic() < end:
                    wait(lambda s: s['photoelectric']['latched'], target=1, valid=False)
                    wait(lambda s: s['photoelectric']['latched'], target=1)
                time.sleep(.3)  # command + optical timeout cannot write
                self.assertEqual(before, writes.read_text())
                child.terminate()
                self.assertEqual(child.wait(timeout=5), 0)
                self.assertEqual(before, writes.read_text(), 'shutdown wrote after emergency')
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
                log.close()
                pub.close()
                sub.close()


def run_child(path, backend, args):
    from fake_rh56ftp_hand import FakeHandLink
    from rh56ftp_node import main
    node_type, runner = WholeHandPauseNode, None
    if backend == 'sdk':
        sys.path.insert(0, str(Path(__file__).parents[1] / 'xCoreSDK_hand'))
        from policy import EventHandNode
        from scheduler import run_scheduled
        node_type, runner = EventHandNode, run_scheduled
    class RecordingLink(FakeHandLink):
        def __getattribute__(self, name):
            method = super().__getattribute__(name)
            if not name.startswith('write_') and name != 'clear_error':
                return method
            def record(*args):
                with open(path, 'a') as output:
                    output.write(json.dumps([self.host, name, args]) + '\n')
                return method(*args)
            return record
    def transport(*_):
        links = {s: RecordingLink(s, motion_rate=100) for s in ('left', 'right')}
        return links, links, node_type
    return main(args, simulated=True, transport_factory=transport, node_runner=runner)


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--child':
        raise SystemExit(run_child(sys.argv[2], sys.argv[3], sys.argv[4:]))
    unittest.main()
