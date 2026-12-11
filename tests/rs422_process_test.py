"""Two independent PTYs exercise the real robot gateway and local ZMQ/Core contract."""
import json
import math
import os
from pathlib import Path
import pty
import select
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import yaml
import zmq


def down(counter, operation=0, roll=0, pitch=0):
    data = struct.pack('<BBBBhh', 0xeb, 0x90, counter % 256, operation, roll, pitch)
    data += bytes([0xa5]) + bytes(22)  # Nonzero reserved byte must survive observation.
    return data + bytes([sum(data[2:]) & 255])


def frames(buffer, size):
    found = []
    while len(buffer) >= size:
        if buffer[:2] != b'\xeb\x90':
            del buffer[0]
            continue
        candidate = bytes(buffer[:size])
        if candidate[-1] != sum(candidate[2:-1]) & 255:
            del buffer[0]
            continue
        found.append(candidate)
        del buffer[:size]
    return found


def main():
    binary, root = map(Path, sys.argv[1:3])
    with tempfile.TemporaryDirectory(prefix='aviator-rs422-') as temp:
        directory = Path(temp)
        context = zmq.Context()
        commands = context.socket(zmq.SUB)
        commands.subscribe(b'flight.command')
        status = context.socket(zmq.PUB)
        service = context.socket(zmq.ROUTER)
        endpoints = []
        for sock in (commands, status, service):
            endpoints.append(f'tcp://127.0.0.1:{sock.bind_to_random_port("tcp://127.0.0.1")}')
        pairs = [pty.openpty(), pty.openpty()]
        for master, _ in pairs:
            os.set_blocking(master, False)
        config = yaml.safe_load((root / 'config/flight-rs422.yaml').read_text())
        config.update(publish=endpoints[0], subscribe=endpoints[1], service=endpoints[2], lock_file=str(directory/'lock'))
        config['rs422'].update(channel_a=os.ttyname(pairs[0][1]), channel_b=os.ttyname(pairs[1][1]), recovery_frames=2)
        cfg = directory/'robot.yaml'
        cfg.write_text(yaml.safe_dump(config))
        log = (directory/'gateway.log').open('w+')
        child = subprocess.Popen([str(binary), '--config', str(cfg)], stdout=log, stderr=log,
                                 env={**os.environ, 'SDL_VIDEODRIVER': 'unavailable_driver'})
        clock = socket.gethostname() + '-' + Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        buffers = [bytearray(), bytearray()]
        received = [[], []]
        seen_commands, requests = [], []
        tick = sequence = 0
        batch_size = int(sys.argv[3]) if len(sys.argv) > 3 else 1
        pending_bytes = [bytearray(), bytearray()]
        next_tick = time.monotonic()
        last_request_count = 0
        collector_stop = threading.Event()
        collector_errors = []
        io_trace = []
        received_at = [[], []]

        def collect():
            # These sockets belong exclusively to this collector after thread.start().
            # Continuous draining must not depend on the producer's 4 ms poll window.
            try:
                while not collector_stop.is_set():
                    for i, (master, _) in enumerate(pairs):
                        try:
                            data = os.read(master, 4096)
                        except BlockingIOError:
                            continue
                        buffers[i].extend(data)
                        for frame in frames(buffers[i], 64):
                            received[i].append(frame)
                            received_at[i].append(time.monotonic_ns() // 1000)
                    while commands.poll(0):
                        seen_commands.append(json.loads(commands.recv_multipart()[1]))
                    while service.poll(0):
                        route, payload = service.recv_multipart()
                        requests.append(json.loads(payload))
                        # Deliberately no reply: operation timeout must not replay.
                    collector_stop.wait(.0005)
            except BaseException as error:
                collector_errors.append(repr(error))
                collector_stop.set()

        collector = threading.Thread(target=collect, name='rs422-test-receiver')
        collector.start()

        def cycle(operation=0, a=True, b=True, roll=125, pitch=-250, malformed=False, core=True,
                  prefix_operation=0, camera=True, camera_valid=True, fk_valid=True, core_state='FOLLOWING',
                  x1=None, x1_valid=True, current_fault=0, last_fault=1203):
            nonlocal tick, sequence, next_tick
            now = time.monotonic()
            if next_tick > now:
                time.sleep(next_tick-now)
            next_tick = max(next_tick+.0125, time.monotonic())
            io_trace.append(dict(sent_mono_us=time.monotonic_ns() // 1000,
                                 operation=operation, camera=camera, core_state=core_state))
            tick += 1
            data = down(tick, operation, roll, pitch)
            if prefix_operation:
                data = down(tick, prefix_operation, roll, pitch)
                tick += 1
                data += down(tick, operation, roll, pitch)
            if malformed:
                data = data[:-1] + bytes([data[-1] ^ 1])
            for channel, (enabled, (master, _)) in enumerate(zip((a, b), pairs)):
                if enabled:
                    # Force fragmented reception, plus normal coalescing across scheduler delays.
                    pending_bytes[channel].extend(data)
                    if tick % batch_size == 0:
                        data_out = pending_bytes[channel]
                        os.write(master, data_out[:3]); os.write(master, data_out[3:])
                        pending_bytes[channel].clear()
                else:
                    pending_bytes[channel].clear()
            sequence += 1
            sampled = time.monotonic_ns()//1000
            if core:
                msg = dict(msg_type='FlightState', version='1.0', sequence=sequence,
                           timestamp=time.time_ns()//1000, sample_mono_us=sampled,
                           publisher_id='aviator_core', session_id='test-core', clock_id=clock, valid=True,
                           system=dict(state=core_state, current_error_code=current_fault, last_error_code=last_fault,
                                       source_authorized=True, input_source='FLIGHT'),
                           software_lock=True,
                           wheel_joint_measurement=dict(source="joint_fk", valid=fk_valid,
                               sample_mono_us=sampled, angle=-math.radians(12.5), displacement=-.1275))
                status.send_multipart([b'flight.state', json.dumps(msg).encode()])
            if camera:
                visual = dict(msg_type='CameraDetection', version='1.0', sequence=sequence,
                              timestamp=time.time_ns()//1000, sample_mono_us=sampled,
                              publisher_id='camera', session_id='test-camera', clock_id=clock, valid=camera_valid,
                              camera_id='cockpit', steering_wheel=dict(valid=camera_valid,
                                  theta_rad=math.radians(50), translation_along_axis_m=-.08))
                status.send_multipart([b'camera.detection', json.dumps(visual).encode()])
            if x1 is not None:
                signal = dict(msg_type='PhotoelectricState', version='1.0', sequence=sequence,
                              timestamp=time.time_ns()//1000, sample_mono_us=sampled,
                              publisher_id='aviator_photoelectric', session_id='test-x1', clock_id=clock,
                              valid=x1_valid, channel='X1', value=x1)
                status.send_multipart([b'photoelectric.state', json.dumps(signal).encode()])
            # Finish this unchanged 80 Hz producer cycle while the receiver drains.
            collector_stop.wait(max(0., next_tick - time.monotonic()))
            assert not collector_errors, collector_errors
            assert child.poll() is None, 'gateway exited'

        try:
            for _ in range(65): cycle()
            assert received[0] and received[1], 'both uplinks required'
            for collection in received:
                last = collection[-1]
                assert last[3:5] == bytes([0, 0]), last.hex()
                assert last[10] == 7 and last[11:13] == b'\x00\xff', last.hex()
                assert struct.unpack_from('<hh', last, 6) == (125, -250), 'echo must retain ICD signs'
                assert struct.unpack_from('<hh', last, 13) == (-30912, -30719), last.hex()
                assert struct.unpack_from('<hh', last, 26) == (-7728, 21503), last.hex()
                assert last[30:63] == bytes(33)
                assert struct.unpack_from('<H', last, 24)[0] == 0x9ca1
            valid = [m for m in seen_commands if m['valid']]
            assert valid and valid[-1]['source'] == 'FLIGHT' and 'input_state' not in valid[-1]
            assert valid[-1]['control'] == {'roll_deg': 125 * 50 / 32767, 'pitch_mm': -250 * 75 / 32767 - 5}
            observation = valid[-1]['rs422']
            assert observation['selected_channel'] == 'A'
            for channel in observation['channels']:
                raw = bytes(channel['raw_bytes'])
                assert raw == down(raw[2], roll=125, pitch=-250), raw.hex()
                assert channel['healthy'] and channel['accepted_frames'] > 0
            assert observation['channels'][0]['received_mono_us'] == valid[-1]['sample_mono_us']
            for _ in range(10): cycle(0x20)
            for _ in range(12): cycle(0x20, a=False)
            assert len(requests) == 1 and requests[0]['operation'] == 'grasp_wheel', requests
            assert requests[0]['parameters'] == {'source': 'FLIGHT', 'operation_code': 0x20}
            assert received[1][-1][3] == 1 and received[1][-1][4] == 1, received[1][-1].hex()
            observation = seen_commands[-1]['rs422']
            assert observation['selected_channel'] == 'B'
            assert not observation['channels'][0]['healthy'] and observation['channels'][1]['healthy']
            assert observation['channels'][1]['received_mono_us'] == seen_commands[-1]['sample_mono_us']
            # Keep the old code held across failover; then change directly to a
            # different operation, without any neutral frame in between.
            for _ in range(24): cycle(0x20)
            assert len(requests) == 1, 'held command replayed after failover/timeout'
            assert received[0][-1][3] == 1, 'primary recovery must not preempt'
            for _ in range(10): cycle(0x40)
            for _ in range(10): cycle()
            assert len(requests) == 2 and requests[1]['operation'] == 'exit_control'
            saved = seen_commands[-1]['rs422']['channels'][1]['last_operation']
            assert saved['raw_bytes'][3] == 0x40 and saved['request_id'] == requests[1]['request_id']
            assert saved['received_utc_us'] > 0
            assert seen_commands[-1]['rs422']['channels'][1]['raw_bytes'][3] == 0
            # Invalid CRC frames cannot renew either input lease.
            for _ in range(14): cycle(malformed=True)
            assert not seen_commands[-1]['valid'] and received[0][-1][4] == 3
            observation = seen_commands[-1]['rs422']
            for channel in observation['channels']:
                assert not channel['healthy'] and channel['rejected_bytes'] > 0
                raw = bytes(channel['raw_bytes'])
                assert raw[-1] == sum(raw[2:-1]) & 255, 'bad checksum replaced accepted frame'
                assert seen_commands[-1]['sample_mono_us'] - channel['received_mono_us'] >= 100000
            # A fresh emergency is 0xff on both channels; Core silence must become 0xfe.
            for _ in range(8): cycle(core_state='EMERGENCY_STOP')
            assert all(channel[-1][10] == 0xff for channel in received)
            # Core silence invalidates only Core/FK feedback; fresh camera data remains independent.
            for _ in range(18): cycle(core=False)
            last = received[0][-1]
            assert all(channel[-1][10] == 0xfe for channel in received)
            assert struct.unpack_from('<hh', last, 26) == (-32768, -32768)
            assert struct.unpack_from('<hh', last, 13) == (-30912, -30719)
            for _ in range(18): cycle(camera=False)
            last = received[0][-1]
            assert struct.unpack_from('<hh', last, 13) == (-32768, -32768)
            assert struct.unpack_from('<hh', last, 26) == (-7728, 21503)
            for _ in range(4): cycle()
            for _ in range(4): cycle(camera_valid=False)
            assert struct.unpack_from('<hh', received[0][-1], 13) == (-32768, -32768)
            for _ in range(4): cycle(fk_valid=False)
            assert struct.unpack_from('<hh', received[0][-1], 13) == (-30912, -30719)
            assert struct.unpack_from('<hh', received[0][-1], 26) == (-32768, -32768)
            # New samples recover; no old operation is replayed.
            for _ in range(25): cycle()
            assert seen_commands[-1]['valid'] and len(requests) == 2
            # One operation followed by idle in the same read must remain visible,
            # even though it never meets the operation gate and never reaches Core.
            operation_started = time.time_ns() // 1000
            cycle(prefix_operation=0x40)
            # Wait for both channels' fresh 50 Hz observations rather than
            # assuming the last publication already includes the serial read.
            for _ in range(40):
                cycle()
                observed = seen_commands[-1]['rs422']['channels']
                if all(channel['raw_bytes'][3] == 0 and
                       channel['last_operation']['received_utc_us'] >= operation_started
                       for channel in observed):
                    break
            for channel in seen_commands[-1]['rs422']['channels']:
                assert channel['raw_bytes'][3] == 0
                assert channel['last_operation']['raw_bytes'][3] == 0x40
                assert channel['last_operation']['received_utc_us'] >= operation_started, channel
                assert channel['last_operation']['request_id'] is None, channel
            assert len(requests) == 2
            # Physical direction and wire echo are separate from the unchanged Core coordinates.
            for roll, pitch in ((1000, 0), (-1000, 0), (0, 1000), (0, -1000), (0, 0)):
                for _ in range(10): cycle(roll=roll, pitch=pitch)
                assert seen_commands[-1]['valid']
                assert seen_commands[-1]['control'] == {'roll_deg': roll * 50 / 32767, 'pitch_mm': pitch * 75 / 32767 - 5}
                for channel in received:
                    assert struct.unpack_from('<hh', channel[-1], 6) == (roll, pitch)
            # Direct photoelectric feedback is independent of Core summaries and
            # uses logical trigger values at byte 12, leaving byte 11 untouched.
            for value, expected in ((1, 0), (0, 1)):
                for _ in range(12): cycle(core=False, x1=value)
                for channel in received:
                    assert channel[-1][11:13] == bytes([0, expected]), channel[-1].hex()
            for _ in range(12): cycle(core_state='EMERGENCY_STOP', x1=1)
            for channel in received:
                assert channel[-1][10] == 0xff and channel[-1][12] == 0, channel[-1].hex()
            for _ in range(8): cycle(x1=0, x1_valid=False)
            assert all(channel[-1][12] == 0 for channel in received)
            # Wait for delivery through ZMQ + the 80 Hz serial loop. Exact
            # 499999/500000 us boundaries are checked by the deterministic test.
            invalid_deadline = time.monotonic() + 1
            while time.monotonic() < invalid_deadline and not all(channel[-1][12] == 0xff for channel in received):
                cycle(x1=0, x1_valid=False)
            assert all(channel[-1][12] == 0xff for channel in received)
            for _ in range(8): cycle(x1=0)
            assert all(channel[-1][12] == 1 for channel in received)
            sensor_stopped_at = time.monotonic()
            for _ in range(8): cycle()  # Short sensor gap retains the last value.
            assert all(channel[-1][12] == 1 for channel in received)
            silent_deadline = time.monotonic() + 1
            while time.monotonic() < silent_deadline and not all(channel[-1][12] == 0xff for channel in received):
                cycle()  # Sensor stops; Core remains fresh.
            assert all(channel[-1][12] == 0xff for channel in received), (
                time.monotonic() - sensor_stopped_at, [channel[-1].hex() for channel in received])
            # Actual Core diagnostic -> gateway -> both serial outputs, including
            # successful reset with an unmapped historical code still present.
            for phase, wire_state, fault in (('ERROR', 0x10, 28673), ('RELEASING', 0x14, 28673),
                                            ('STANDBY', 0x05, 0), ('EMERGENCY_STOP', 0xff, 28673)):
                for _ in range(12): cycle(core_state=phase, current_fault=fault, last_fault=28673)
                for channel in received:
                    last = channel[-1]
                    assert last[10] == wire_state, last.hex()
                    assert struct.unpack_from('<HH', last, 17) == (8212 if fault else 0, 8212), last.hex()
                    assert last[21] == (0x30 if fault else 0), last.hex()
            # A/B timeout codes remain latched after serial traffic resumes;
            # successful Core recovery clears only current, never historical.
            for code in (3101, 3201, 3203, 3301, 4101, 4201, 4203, 4301, 5101, 6301, 7101, 7102, 7107,
                         8202, 8203, 8204, 8205, 8206, 8207, 8208, 8210, 8211):
                for phase, wire_state, current in (('RELEASING', 0x14, code),
                                                    ('ERROR', 0x10, code), ('STANDBY', 0x05, 0)):
                    for _ in range(8): cycle(core_state=phase, current_fault=current, last_fault=code)
                    for channel in received:
                        last = channel[-1]
                        assert last[10] == wire_state, last.hex()
                        assert struct.unpack_from('<HH', last, 17) == (current, code), last.hex()
                        assert last[21] == (((code // 100) % 10 + 1) * 0x10 if current else 0), last.hex()
            for _ in range(12): cycle(core_state='EMERGENCY_STOP', current_fault=6302, last_fault=6302)
            for channel in received:
                last = channel[-1]
                assert last[10] == 0xff, last.hex()
                assert struct.unpack_from('<HH', last, 17) == (6302, 6302), last.hex()
                assert last[21] == 0x40, last.hex()
            print('PASS: real dual-PTY robot, operations, failover, stale Core, X1 high/low/invalid/stale handbrake feedback')
        except Exception:
            print(json.dumps(dict(requests=requests, last_command=seen_commands[-1:] or None,
                                  uplinks=[x[-1].hex() if x else None for x in received],
                                  received_at=[x[-1:] for x in received_at],
                                  recent_inputs=io_trace[-25:], collector_errors=collector_errors)), file=sys.stderr)
            log.flush();log.seek(0);print(log.read(), file=sys.stderr)
            raise
        finally:
            collector_stop.set()
            collector.join(timeout=3)
            assert not collector.is_alive(), 'test receiver failed to stop'
            evidence_dir = os.environ.get('AVIATOR_RS422_TEST_EVIDENCE')
            if evidence_dir:
                evidence = Path(evidence_dir); evidence.mkdir(parents=True, exist_ok=True)
                stamp = str(time.time_ns())
                log.flush(); log.seek(0)
                (evidence / (stamp + '-gateway.log')).write_text(log.read())
                (evidence / (stamp + '.json')).write_text(json.dumps(dict(inputs=io_trace,
                    uplinks=[[f.hex() for f in xs] for xs in received], received_at=received_at,
                    commands=seen_commands, requests=requests, collector_errors=collector_errors)))
            child.terminate()
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired: child.kill();child.wait()
            log.close()
            for pair in pairs:
                for fd in pair: os.close(fd)
            for sock in (commands,status,service): sock.close(0)
            context.term()


if __name__ == '__main__':
    main()
