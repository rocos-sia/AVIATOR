"""Production managed Core + MuJoCo arms + controllable hand feedback; no hardware."""
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import yaml
import zmq
from fake_rh56ftp_hand import FakeRH56FTPHand
from robot_state_machine_process_test import port


def main():
    bus, simulator, core, root, case = sys.argv[1:]
    rs422_loss = case in ('rs422-loss', 'rs422-stuck')
    root = Path(root)
    folder = Path(tempfile.mkdtemp(prefix=f'aviator-auto-home-{case}-'))
    print(folder, flush=True)
    config = yaml.safe_load((root / 'config/system.yaml').read_text())
    config['photoelectric_emergency'] = {'enabled': False}
    config['startup'] = {'auto_home': True}
    if case == 'default':
        del config['startup']  # Preserved field config without the new key defaults on.
    config['core_hand'].update(enabled=case != 'disabled', publisher_id='rh56ftp_hand',
                               open_tolerance=1.0, startup_open_tolerance=.03, completion_timeout_ms=1500,
                               grasp_verification_config=str(root / 'config/inspire_hand.yaml'))
    if rs422_loss:
        config['flight_source'] = 'FLIGHT'
        config['core_hand']['completion_timeout_ms'] = 9000 if case == 'rs422-loss' else 6500
    if case == 'custom-tolerance':
        config['core_hand']['startup_open_tolerance'] = .01
    if case == 'default':
        del config['core_hand']['startup_open_tolerance']  # Runtime default: 0.5.
    endpoints = [f'tcp://127.0.0.1:{port()}' for _ in range(3)]
    assert len(set(endpoints)) == 3
    config.update(bus=dict(publish=endpoints[0], subscribe=endpoints[1]),
                  manipulator_service=endpoints[2], robot='robot.yaml')
    robot = yaml.safe_load((root / 'config/robot.yaml').read_text())
    for key in ('model', 'urdf', 'grasp', 'posture'):
        robot[key] = str((root / 'config' / robot[key]).resolve())
    robot.update(viewer=False, settle_duration=.15, home_position_tolerance=.03)
    # Keep the simulation's original startup pose, and make Core's Home different.
    posture = json.loads((root / 'config/posture.json').read_text())
    if case != 'already-home':
        posture['left_home_deg'][0] += 3
        posture['right_home_deg'][0] -= 3
    (folder / 'home.json').write_text(json.dumps(posture))
    robot['posture'] = str(folder / 'home.json')
    (folder / 'robot.yaml').write_text(yaml.safe_dump(robot))
    (folder / 'system.yaml').write_text(yaml.safe_dump(config))
    device_config = copy.deepcopy(config)
    device_config['core_hand']['publisher_id'] = 'simulation_hand_not_used_by_core'
    (folder / 'device.yaml').write_text(yaml.safe_dump(device_config))
    ctx = zmq.Context()
    hand = FakeRH56FTPHand(ctx, endpoints, config['core_hand'], folder)
    hand.startup_case = case
    if rs422_loss:
        hand.startup_open_delay = 6.0  # RS422 expires while strict hand confirmation is pending.
        if case == 'rs422-stuck':
            hand.startup_case = 'stuck-right'
    if case not in ('already-open', 'already-home'):
        hand.actual = {side: [.2] * 6 for side in ('left', 'right')}
    sub = ctx.socket(zmq.SUB)
    sub.subscribe(b'flight.state')
    sub.connect(endpoints[1])
    children, logs, phases = [], [], []
    def start(name, args):
        log = (folder / (name + '.log')).open('w')
        logs.append(log)
        child = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=log, stderr=log,
                                 text=True, env={**os.environ, 'LD_BIND_NOW': '1'})
        children.append(child)
        return child
    try:
        start('bus', [bus, '--input', endpoints[0], '--output', endpoints[1], '--lock-file', str(folder / 'bus.lock')])
        start('device', [simulator, '--config', str(folder / 'device.yaml'), '--headless', '--no-camera'])
        hand.start()
        arguments = ['--flight-gateway', '--operation-service', f'tcp://127.0.0.1:{port()}'] if case == 'default' or rs422_loss else ['--console']
        process = start('core', [core, '--config', str(folder / 'system.yaml'), *arguments])
        succeeds = case in ('success', 'default', 'already-open', 'already-home', 'custom-tolerance')
        expected = 'STANDBY' if succeeds else 'EMERGENCY_STOP' if case == 'emergency' else 'ERROR'
        deadline = time.monotonic() + 45
        emergency_sent = False
        pending_fault = False
        final = None
        while time.monotonic() < deadline:
            hand.check()
            assert process.poll() is None, 'Core exited early'
            with hand.lock:
                waiting = hand.startup_open_at is not None
                commands = list(hand.startup_arm_commands)
                confirmed = hand.startup_confirmable_at
            if case == 'emergency' and waiting and not emergency_sent:
                process.stdin.write('emergency\n'); process.stdin.flush()
                emergency_sent = True
            if not succeeds and case != 'rs422-loss':
                assert not commands, 'Home emitted arm commands without confirmed opening'
            elif commands:
                assert confirmed is not None and commands[0][0] >= confirmed, 'Home preceded actual opening'
            if sub.poll(50):
                message = json.loads(sub.recv_multipart()[1])
                state = message.get('system', {})
                phase = state.get('state')
                if rs422_loss and phase == 'INITIALIZING' and state.get('returning_on_fault'):
                    pending_fault = True
                    assert not commands, 'Fault return moved before initialization hand confirmation'
                if not phases or phases[-1] != phase:
                    phases.append(phase)
                if phase == expected:
                    final = state
                    break
                assert phase not in ('ERROR', 'EMERGENCY_STOP'), state
        assert final is not None, (expected, phases)
        if succeeds:
            assert 'HOMING' in phases and 'READY' not in phases, phases
            assert final['current_error_code'] == 0, final
            assert len(hand.startup_actions) == 2, hand.startup_actions
            if case != 'already-home':
                assert hand.startup_arm_commands, 'No Home trajectory observed'
            process.stdin.write('ENTER_STANDBY\nENTER_STANDBY\n'); process.stdin.flush()
            time.sleep(.4)
            assert len(hand.startup_actions) == 2, 'Repeated standby restarted startup hand action'
        elif rs422_loss:
            assert pending_fault, 'RS422 fault was not latched during INITIALIZING'
            assert 'RS422' in final['current_error'], final
            assert 'STANDBY' not in phases and 'READY' not in phases and 'HOMING' not in phases, phases
            if case == 'rs422-loss':
                assert 'RELEASING' in phases and hand.startup_arm_commands, phases
                assert final['current_error_code'] == 28673, final  # No channel evidence to guess A or B.
                home = [math.radians(v) for v in posture['left_home_deg'] + posture['right_home_deg']]
                actual = message['arms']['left']['joint_position'] + message['arms']['right']['joint_position']
                assert max(abs(a-b) for a, b in zip(actual, home)) <= robot['home_position_tolerance'], message
                assert not message['software_lock'], message
            else:
                assert 'RELEASING' not in phases and not hand.startup_arm_commands, phases
                assert 'Startup hand opening timeout' in final['current_error'], final
        elif case != 'emergency':
            if case == 'flapping':
                assert 'Startup hand opening timeout' in final['current_error'], final
                assert 1.4 <= time.monotonic() - hand.startup_open_at < 2.5, final
            assert final['current_error_code'] in (8202, 3101, 4101, 7107), final
        process.stdin.write('quit\n'); process.stdin.flush()
        assert process.wait(timeout=10) == 0
        print('PASS automatic Home:', case, phases, flush=True)
    except BaseException:
        for name in ('core', 'device'):
            file = folder / (name + '.log')
            if file.exists():
                print(file.read_text()[-16000:], file=sys.stderr)
        raise
    finally:
        if hand.thread.ident is not None:
            hand.finish()
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill(); child.wait()
        for log in logs:
            log.close()
        sub.close(0); ctx.term()


if __name__ == '__main__':
    main()
