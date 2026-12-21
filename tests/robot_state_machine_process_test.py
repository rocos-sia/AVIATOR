"""Isolated MuJoCo regression of the managed Aviator API; no deployment endpoints/hardware."""
import json
import os
import re
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import uuid

import yaml
import zmq

from fake_rh56ftp_hand import FakeRH56FTPHand


def port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def main():
    bus, manipulator, core, root = sys.argv[1:5]
    standby_interrupt = '--standby-interrupt' in sys.argv[5:]
    reenable = '--reenable' in sys.argv[5:]
    direct_control = '--direct-control' in sys.argv[5:]
    no_switch = '--no-impedance-switch' in sys.argv[5:]
    hand_timeout = '--hand-timeout' in sys.argv[5:]
    grasp_empty = next((s for s in ('left', 'right', 'both') if '--grasp-empty-' + s in sys.argv[5:]), None)
    grasp_contact = '--grasp-contact' in sys.argv[5:]
    grasp_test = grasp_empty is not None or grasp_contact
    hand_unavailable = '--hand-unavailable' in sys.argv[5:]
    hand_persistent = '--hand-persistent-error' in sys.argv[5:]
    hand_recovery = hand_unavailable or hand_persistent
    latched_error = '--hand-latched-error' in sys.argv[5:]
    hand_fault = (4 if latched_error or '--hand-overcurrent' in sys.argv[5:] else
                  2 if '--hand-overtemperature' in sys.argv[5:] else 0)
    assert not (hand_fault and hand_timeout), 'hand fault and message timeout are separate scenarios'
    root = Path(root)
    directory = Path(tempfile.mkdtemp(prefix="aviator-fsm-test-"))
    print(f"FSM process logs: {directory}", flush=True)
    config = yaml.safe_load((root / "config/system.yaml").read_text())
    config["core_hand"]["grasp_verification_config"] = str(root / "config/inspire_hand.yaml")
    config["startup"] = {"auto_home": False}  # Explicit manual-startup compatibility fixture.
    config["photoelectric_emergency"] = {"enabled": False}  # This fixture has no optical input.
    if hand_timeout:
        config['core_hand'].update(enabled=True, publisher_id='unavailable_test_hand', completion_timeout_ms=500)
    if hand_fault or hand_recovery or grasp_test:
        # Require actual simulated opening, rather than the deployment's permissive tolerance.
        config['core_hand'].update(enabled=True, publisher_id='rh56ftp_hand', open_tolerance=.03)
    if hand_recovery:
        config['core_hand']['recovery_timeout_ms'] = 3000
    robot = yaml.safe_load((root / "config/robot.yaml").read_text())
    robot["viewer"] = False
    robot["impedance_switch_enabled"] = not no_switch
    robot["settle_duration"] = .15
    robot["grasp_wheel"] = {"source": "wheel_initial"}  # Lifecycle fixture has no calibrated camera.
    for key in ("model", "urdf", "grasp", "posture"):
        robot[key] = str((root / "config" / robot[key]).resolve())
    endpoints = [f"tcp://127.0.0.1:{port()}" for _ in range(3)]
    assert len(set(endpoints)) == 3
    config["bus"] = dict(publish=endpoints[0], subscribe=endpoints[1])
    config["manipulator_service"] = endpoints[2]
    config["robot"] = "robot.yaml"
    (directory / "system.yaml").write_text(yaml.safe_dump(config))
    device_config = dict(config)
    if hand_timeout or hand_fault or hand_recovery or grasp_test:
        # Simulation uses its configured hand publisher; use a distinct identity
        # so Core really receives no matching hand feedback during the full cycle.
        device_config['core_hand'] = {**config['core_hand'], 'publisher_id': 'simulated_test_hand'}
    (directory / "device-system.yaml").write_text(yaml.safe_dump(device_config))
    (directory / "robot.yaml").write_text(yaml.safe_dump(robot))
    children, logs = [], []
    context = zmq.Context()
    hand = FakeRH56FTPHand(context, endpoints, config['core_hand'], directory, latched_error) if hand_fault or hand_recovery or grasp_test else None
    if grasp_empty:
        hand.empty_sides = {'left', 'right'} if grasp_empty == 'both' else {grasp_empty}
    sub = context.socket(zmq.SUB)
    sub.subscribe(b"flight.state")
    if standby_interrupt:
        sub.subscribe(b"arm.state")
    sub.connect(endpoints[1])

    def start(name, args):
        log = (directory / (name + ".log")).open("w")
        logs.append(log)
        child = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=log, stderr=log,
                                 text=True, env={**os.environ, "LD_BIND_NOW": "1"})
        children.append(child)
        return child

    def wait_state(expected, timeout=100, resetting=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if hand:
                hand.check()
            if sub.poll(100):
                message = json.loads(sub.recv_multipart()[1])
                state = message.get("system", {})
                if state.get("state") == expected and (expected != "FOLLOWING" or state.get("settled")):
                    return state
                if state.get("state") in ("ERROR", "EMERGENCY_STOP") and not (resetting and state.get('state') == 'ERROR'):
                    raise AssertionError(f"Expected {expected}, got {state}")
                if hand and state.get('state') == 'SAFE':
                    raise AssertionError(f'Hand fault unexpectedly triggered SAFE: {state}')
            if process.poll() is not None:
                raise AssertionError("Child process exited; inspect logs")
        raise AssertionError(f"Timed out waiting for {expected}")

    def command(line):
        process.stdin.write(line + "\n")
        process.stdin.flush()

    try:
        start("bus", [bus, "--input", endpoints[0], "--output", endpoints[1],
                      "--lock-file", str(directory / "bus.lock")])
        start("manipulator", [manipulator, "--config", str(directory / "device-system.yaml"), "--headless", "--no-camera"])
        if hand:
            hand.start()
        arguments = [core, "--config", str(directory / "system.yaml"), "--console"]
        process = start("core", arguments)
        if hand_timeout:
            state = wait_state("ERROR", 10)
            assert 'hand.state message timeout' in state['current_error'], state
            assert state['current_error_code'] == state['last_error_code'] == 7107, state
            command("RESET_ERROR")
            time.sleep(.2)
            assert 'hand.state message timeout' in wait_state("ERROR", 3)['current_error']
            command("quit")
            assert process.wait(timeout=10) == 0
            assert '[error]' in (directory / 'core.log').read_text()
            print("PASS: missing hand messages cause managed FSM ERROR", flush=True)
            return
        wait_state("READY", 30)  # Init/enable completed; no automatic home.
        if reenable:
            client = re.search(r'Managed Core session=(\S+)', (directory / 'core.log').read_text())[1]
            clock = socket.gethostname() + '-' + Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            service = context.socket(zmq.REQ)
            service.setsockopt(zmq.LINGER, 0)
            service.connect(endpoints[2])
            try:
                for expected in ('READY', 'STANDBY'):
                    if expected == 'STANDBY':
                        command('ENTER_STANDBY')
                    before = wait_state(expected, 30)
                    while not before.get('settled'):
                        before = wait_state(expected, 3)
                    request = dict(msg_type='ServiceRequest', version='1.0', request_id=str(uuid.uuid4()),
                                   client_id='aviator_core', client_session_id=client, target='manipulator',
                                   operation='disable', timestamp=time.time_ns() // 1000,
                                   issued_mono_us=time.monotonic_ns() // 1000, clock_id=clock, deadline_ms=10000,
                                   parameters={'config_id': config['config_id']})
                    service.send_json(request)
                    assert service.poll(2000), 'missing disable reply'
                    reply = service.recv_json()
                    assert reply['status'] in ('ACCEPTED', 'COMPLETED'), reply
                    deadline = time.monotonic() + 10
                    while True:
                        state = wait_state(expected, 3)
                        if state['generation'] > before['generation'] and state['ready'] and state['settled']:
                            assert not state['current_error'], state
                            break
                        assert time.monotonic() < deadline, ('automatic re-enable timed out', state)
                trace = (directory / 'core.log').read_text()
                assert trace.count('Core automatic re-enable state=') == 2, trace
                assert 'state=READY -> ERROR' not in trace and 'state=STANDBY -> ERROR' not in trace
                command('quit')
                assert process.wait(timeout=10) == 0
                print('PASS: READY and STANDBY automatically restore disabled drives without changing state', flush=True)
                return
            finally:
                service.close()
        if standby_interrupt:
            command("LEAVE_WHEEL")  # Clear READY accepts 0x50, too.
            homing = wait_state("HOMING", 3)
            command("ENTER_STANDBY\nLEAVE_WHEEL")
            assert wait_state("HOMING", 3)['generation'] == homing['generation']
            wait_state("STANDBY", 120)
            for operation, cursor in (("ENTER_STANDBY", 250), ("LEAVE_WHEEL", 1500)):
                # Record the held trajectory ID, then interrupt real approach motion.
                while True:
                    topic, payload = sub.recv_multipart()
                    if topic == b'arm.state':
                        previous_id = json.loads(payload)['execution']['trajectory_id']
                        break
                command("GRASP_WHEEL")
                wait_state("GRASPING", 3)
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    if not sub.poll(100):
                        continue
                    topic, payload = sub.recv_multipart()
                    data = json.loads(payload)
                    if topic == b'flight.state':
                        assert data['system']['state'] == 'GRASPING', data['system']
                    elif data['execution']['trajectory_id'] != previous_id and data['execution']['tick'] >= cursor:
                        break
                else:
                    raise AssertionError('Approach did not make progress')
                command(operation)
                releasing = wait_state("RELEASING", 3)
                command("LEAVE_WHEEL\nENTER_STANDBY")
                assert wait_state("RELEASING", 3)['generation'] == releasing['generation']
                standby = wait_state("STANDBY", 120)
                assert not standby['current_error'], standby
                command("LEAVE_WHEEL\nENTER_STANDBY")
                assert wait_state("STANDBY", 3)['generation'] == standby['generation']
            command("quit")
            assert process.wait(timeout=10) == 0
            print('PASS: both standby commands interrupt moving approach; home/release/standby requests are idempotent', flush=True)
            return
        if hand_recovery:
            def fault(on):
                hand.set_unavailable(on and hand_unavailable, 4 if on and hand_persistent else 0)

            def hold_state(expected, seconds):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    wait_state(expected, 1)

            fault(True)
            hold_state('READY', 1.5)
            fault(False)
            hold_state('READY', 2)
            began = time.monotonic()
            fault(True)
            state = wait_state('ERROR', 5)
            elapsed = time.monotonic() - began
            assert 2.9 <= elapsed < 4.5, elapsed
            assert 'Hand unavailable: right' in state['current_error'], state
            assert '3000 ms' in state['current_error'], state
            assert state['current_error_code'] == state['last_error_code'] == (4301 if hand_unavailable else 4203), state
            command('RESET_ERROR')
            hold_state('ERROR', .3)
            fault(False)
            hold_state('ERROR', .5)  # Recovery cannot silently resume operation.
            command('RESET_ERROR')
            wait_state('STANDBY', 120, resetting=True)
            command('quit')
            assert process.wait(timeout=10) == 0
            print(f'PASS: online hand recovery timeout enters ERROR after {elapsed:.3f}s, requires recovery/reset', flush=True)
            return
        command("GRASP_WHEEL")
        time.sleep(.1)
        wait_state("READY", 3)
        command("ENTER_STANDBY")
        wait_state("HOMING", 3)
        wait_state("STANDBY", 120)
        command("START_CONTROL" if direct_control else "GRASP_WHEEL")
        wait_state("GRASPING")
        if grasp_empty:
            state = wait_state("RELEASING", 120)
            assert state['returning_after_grasp_rejection'], state
            assert not state['returning_on_fault'] and not state['current_error'], state
            assert 'Grasp verification failed' in state['last_error'], state
            assert ('left' if grasp_empty == 'both' else grasp_empty) in state['last_error'], state
            # No reset request and no contact recovery: return must run with empty hands.
            command('START_CONTROL')
            recovered = wait_state('STANDBY', 120)
            assert not recovered['current_error'], recovered
            assert 'Grasp verification failed' in recovered['last_error'], recovered
            assert recovered['current_error_code'] == 0 and recovered['last_error_code'] == 8204, recovered
            with hand.lock:
                assert all(abs(a-b) <= .03 for side in hand.open
                           for a, b in zip(hand.actual[side], hand.open[side])), hand.actual
                assert not {'FOLLOWING', 'CONTROL', 'ERROR', 'EMERGENCY_STOP'}.intersection(hand.states), hand.states
            command('quit')
            assert process.wait(timeout=10) == 0
            trace = (directory / 'core.log').read_text()
            release = trace.rindex('Core executor from=ENABLED to=RELEASING')
            home = trace.rindex('Core executor from=ENABLED to=HOMING')
            standby = trace.rindex('state=RELEASING -> STANDBY')
            assert release < home < standby, 'empty grasp skipped retreat/home before standby'
            print('PASS: ' + grasp_empty + ' empty grasp automatically opens, retreats and homes to STANDBY without ERROR/reset', flush=True)
            return
        wait_state("CONTROL" if direct_control else "FOLLOWING", 120)
        if direct_control:
            trace = (directory / 'core.log').read_text()
            assert 'state=GRASPING -> CONTROL' in trace, trace
            assert 'state=GRASPING -> FOLLOWING' not in trace, trace
            assert 'Core impedance target' not in trace, trace
        if grasp_contact:
            time.sleep(.2)
            assert 'Core grasp verification:' in (directory / 'core.log').read_text()
            command('quit')
            assert process.wait(timeout=10) == 0
            print('PASS: real-hand contact evidence admitted bilateral grasp to FOLLOWING', flush=True)
            return
        if not direct_control:
            command("START_CONTROL")
        wait_state("CONTROL", 3)
        # Target calls go through Aviator::ServoWheel, not through the console's own FSM.
        for _ in range(25):
            command("servo 0.01 -0.001 0.5")
            time.sleep(.02)
        wait_state("CONTROL", 3)
        command("EXIT_CONTROL")
        wait_state("FOLLOWING", 3)
        deadline = time.monotonic() + 15
        while not wait_state("FOLLOWING", 3).get("settled"):
            assert time.monotonic() < deadline, "executor did not acknowledge normal stop"
        if hand:
            hand.inject(hand_fault)
        command("LEAVE_WHEEL")
        wait_state("RELEASING", 3)
        wait_state("STANDBY", 30)
        if no_switch:
            assert 'Core impedance target' not in (directory / 'core.log').read_text()
            assert 'Impedance request profile=' not in (directory / 'manipulator.log').read_text()
        if hand:
            # Let the independent hand peer observe the final flight.state too.
            time.sleep(.1)
            hand.verify_release()
        command("emergency")
        state = wait_state("EMERGENCY_STOP", 3)
        assert state["brake_requested"] and not state["brake_confirmed"]
        command("RESET_ERROR\nENTER_STANDBY\nGRASP_WHEEL")
        time.sleep(.2)
        wait_state("EMERGENCY_STOP", 3)
        command("quit")
        assert process.wait(timeout=10) == 0
        assert not list(directory.glob("*.emergency"))
        assert not list(directory.glob("*.brake-request"))
        print("PASS: file-free FSM cycle, input gate, release and process-local emergency latch", flush=True)
    finally:
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        for log in logs:
            log.close()
        if hand and hand.thread.ident is not None:
            hand.finish()
        sub.close(0)
        context.term()


if __name__ == "__main__":
    main()
