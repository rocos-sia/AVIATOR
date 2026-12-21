"""Managed Core + Gateway wire protocol + real MuJoCo executor, isolated from deployment."""
import copy
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import urllib.request

import yaml
import zmq
from robot_state_machine_process_test import port


def main():
    bus, manipulator, core, root = sys.argv[1:5]
    monitor = sys.argv[5] if len(sys.argv) > 5 else None
    flight_source = os.environ.get("AVIATOR_TEST_FLIGHT_SOURCE", "JOYSTICK")
    loss_phase = os.environ.get("AVIATOR_TEST_RS422_LOSS_PHASE")
    if loss_phase:
        assert flight_source == "FLIGHT"
    root = Path(root)
    directory = Path(tempfile.mkdtemp(prefix="aviator-managed-gateway-"))
    print(f"Gateway process logs: {directory}", flush=True)
    import math
    posture = json.loads((root / "config/posture.json").read_text())
    home = [math.radians(x) for x in posture["left_home_deg"] + posture["right_home_deg"]]
    config = yaml.safe_load((root / "config/system.yaml").read_text())
    config["core_hand"]["grasp_verification_config"] = str(root / "config/inspire_hand.yaml")
    config["startup"] = {"auto_home": False}  # Explicit manual-startup compatibility fixture.
    config["photoelectric_emergency"] = {"enabled": False}  # This fixture has no optical input.
    robot = yaml.safe_load((root / "config/robot.yaml").read_text())
    robot.update(viewer=False, settle_duration=.15)
    robot["grasp_wheel"] = {"source": "wheel_initial"}  # Gateway fixture has no calibrated camera.
    for key in ("model", "urdf", "grasp", "posture"):
        robot[key] = str((root / "config" / robot[key]).resolve())
    endpoints = [f"tcp://127.0.0.1:{port()}" for _ in range(4)]
    assert len(set(endpoints)) == 4
    config["flight_source"] = flight_source
    config.update(bus=dict(publish=endpoints[0], subscribe=endpoints[1]),
                  manipulator_service=endpoints[2], robot="robot.yaml")
    (directory / "system.yaml").write_text(yaml.safe_dump(config))
    (directory / "robot.yaml").write_text(yaml.safe_dump(robot))
    context = zmq.Context()
    sub = context.socket(zmq.SUB)
    sub.subscribe(b"flight.state")
    sub.connect(endpoints[1])
    dealer = context.socket(zmq.DEALER)
    dealer.connect(endpoints[3])
    gateway_session = str(uuid.uuid4())
    core_session = None
    clock = socket.gethostname() + "-" + Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    stopped = threading.Event()
    transmitting = threading.Event()
    checking = threading.Event()
    checking.set()
    flight_target = (0.0, 0.0)
    children, logs = [], []
    drain_control_logs = threading.Event()
    log_readers = []

    def publish():
        pub = context.socket(zmq.PUB)
        pub.connect(endpoints[0])
        sequence = 0
        # Deliberately keep the original hardware event unchanged across StartControl.
        sampled = checked = time.monotonic_ns() // 1000
        while not stopped.wait(.02):
            if not transmitting.is_set():
                continue
            sequence += 1
            if checking.is_set():
                checked = time.monotonic_ns() // 1000
            roll, pitch = flight_target
            msg = dict(msg_type="FlightCommand", version="1.0", sequence=sequence,
                       timestamp=time.time_ns() // 1000, sample_mono_us=sampled,
                       clock_id=clock, publisher_id="flight_gateway", session_id=gateway_session,
                       valid=True, source="JOYSTICK", control=dict(roll_deg=-roll*50, pitch_mm=-pitch*(80 if pitch >= 0 else 70)),
                       input_state=dict(mode="POSITION_HOLD", device_connected=True,
                                        checked_mono_us=checked))
            if flight_source == "FLIGHT":
                # Real RS422 gateway keeps publishing fresh invalid snapshots
                # with channel evidence when both physical inputs time out.
                receiving = checking.is_set()
                msg.update(source="FLIGHT", valid=receiving,
                           sample_mono_us=time.monotonic_ns() // 1000,
                           rs422=dict(format="aviator-downlink-32-v1", channels=[
                               dict(channel=name, healthy=receiving) for name in ('A', 'B')]))
                del msg["input_state"]
            pub.send_multipart([b"flight.command", json.dumps(msg).encode()])
        pub.close(0)

    publisher = threading.Thread(target=publish)
    publisher.start()

    def start(name, args):
        log = (directory / (name + ".log")).open("w")
        logs.append(log)
        if name in ("core", "manipulator"):
            # A full stdout pipe models a stalled log destination without slowing
            # the machine or changing the device's 100/200 ms watchdogs.
            read_fd, write_fd = os.pipe()
            os.set_blocking(write_fd, False)
            try:
                while True:
                    os.write(write_fd, b"\n" * 4096)
            except BlockingIOError:
                pass
            os.set_blocking(write_fd, True)

            def drain():
                with os.fdopen(read_fd) as source:
                    drain_control_logs.wait()
                    for line in source:
                        if line.strip():
                            log.write(line)
                            log.flush()

            log_reader = threading.Thread(target=drain)
            log_readers.append(log_reader)
            log_reader.start()
            try:
                child = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=write_fd, stderr=write_fd,
                                         env={**os.environ, "LD_BIND_NOW": "1"})
            finally:
                os.close(write_fd)
        else:
            child = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                     env={**os.environ, "LD_BIND_NOW": "1"})
        children.append(child)
        return child

    def wait_for(predicate, timeout=10, allow_error=False):
        nonlocal core_session
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            if sub.poll(50):
                last = json.loads(sub.recv_multipart()[1])
                core_session = last["session_id"]
                assert allow_error or last["system"]["state"] != "ERROR", last["system"]
                if predicate(last):
                    return last
            assert process.poll() is None, "Managed Core exited; inspect logs"
        raise AssertionError(f"Timed out; last state: {last}")

    def state(name, timeout=10, allow_error=False):
        message = wait_for(lambda m: m["system"]["state"] == name and
                           (name != "FOLLOWING" or m["system"].get("settled")), timeout,
                           allow_error=allow_error or name == "ERROR")
        if name == "STANDBY":
            actual = message["arms"]["left"]["joint_position"] + message["arms"]["right"]["joint_position"]
            assert max(abs(a - b) for a, b in zip(actual, home)) <= robot.get("home_position_tolerance", .02), message
        return message

    def request(op):
        parameters = dict(source="JOYSTICK", button=1, server_session_id=core_session)
        if flight_source == "FLIGHT":
            operations = ["enter_standby", "grasp_wheel", "start_control", "exit_control", "leave_wheel", "reset_error"]
            parameters = dict(source="FLIGHT", operation_code=(operations.index(op)+1)*16)
        return dict(msg_type="ServiceRequest", version="1.0", request_id=str(uuid.uuid4()),
                    client_id="flight_gateway", client_session_id=gateway_session,
                    target="aviator_core", operation=op, timestamp=time.time_ns() // 1000,
                    issued_mono_us=time.monotonic_ns() // 1000, clock_id=clock, deadline_ms=1000,
                    parameters=parameters)

    def call(req, expected):
        dealer.send_json(req)
        assert dealer.poll(2000), f"Missing reply: {req}"
        response = dealer.recv_json()
        assert response["request_id"] == req["request_id"] and response["server_session_id"] == core_session
        assert response["status"] == expected, response
        return response

    def check_monitor_control():
        if not monitor:
            return
        http = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        samples = []
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            with http.open(monitor_url + "/api/state", timeout=2) as reply:
                snapshot = json.load(reply)
            with http.open(monitor_url + "/api/overview", timeout=2) as reply:
                overview = json.load(reply)
            samples.append(dict(streams=[r for r in snapshot["streams"]
                                        if r["topic"] in ("arm.state", "hand.state", "arm.command")],
                                arms=overview["arms"], hands=overview["hands"]))
            time.sleep(.02)  # Exercise the browser's 50 Hz overview polling load.
        (directory / "monitor-control.json").write_text(json.dumps(samples, indent=2))
        for topic in ("arm.state", "hand.state"):
            rows = [next(r for r in s["streams"] if r["topic"] == topic) for s in samples]
            assert rows[-1]["sequence"] > rows[0]["sequence"], (topic, rows)
            fresh = sum(r["status"] == "FRESH" for r in rows)
            assert fresh >= len(rows) * .9, (topic, "stale monitor feedback",
                                           "see", directory / "monitor-control.json")
        for group in ("arms", "hands"):
            for side in ("left", "right"):
                fresh = sum(s[group][side]["measurement_state"] == "VALID" for s in samples)
                assert fresh >= len(samples) * .9, (group, side, "see", directory / "monitor-control.json")
        print("PASS: Monitor arm/hand feedback remains fresh during sustained CONTROL", flush=True)

    def check_fault_return(expected_code=7101):
        returning = wait_for(lambda m: m["system"].get("returning_on_fault"), 10)
        generation = returning["system"]["generation"]
        # Resume input during HOMING's replacement to prove it cannot cancel the return.
        if loss_phase == "HOMING":
            checking.set()

        def returned(m):
            system = m["system"]
            assert system["state"] in ("RELEASING", "ERROR"), system
            assert system["current_error_code"] == system["last_error_code"] == expected_code, system
            if system["state"] == "RELEASING":
                assert system["generation"] == generation and system["returning_on_fault"], system
                return False
            actual = m["arms"]["left"]["joint_position"] + m["arms"]["right"]["joint_position"]
            assert max(abs(a-b) for a, b in zip(actual, home)) <= robot.get("home_position_tolerance", .02), m
            assert not m["software_lock"], m
            return True

        result = wait_for(returned, 120, allow_error=True)
        deadline = time.monotonic() + .4
        while time.monotonic() < deadline:
            message = wait_for(lambda m: True, 1, allow_error=True)
            assert message["system"]["state"] == "ERROR", message
            assert message["system"]["generation"] == result["system"]["generation"], message
        print(f"PASS: RS422 loss in {loss_phase} opens and returns home once, then latches ERROR", flush=True)

    try:
        start("bus", [bus, "--input", endpoints[0], "--output", endpoints[1],
                      "--lock-file", str(directory / "bus.lock")])
        start("manipulator", [manipulator, "--config", str(directory / "system.yaml"), "--headless", "--no-camera"])
        if monitor:
            monitor_config = yaml.safe_load((root / "config/monitor.yaml").read_text())
            monitor_config["sources"]["hand.state"] = config["core_hand"]["publisher_id"]
            (directory / "monitor.yaml").write_text(yaml.safe_dump(monitor_config))
            monitor_port = port()
            monitor_url = f"http://127.0.0.1:{monitor_port}"
            start("monitor", [monitor, "--bind", "127.0.0.1", "--port", str(monitor_port),
                              "--subscribe", endpoints[1], "--preview", "off",
                              "--config", str(directory / "monitor.yaml")])
        process = start("core", [core, "--config", str(directory / "system.yaml"),
                                 "--operation-service", endpoints[3]])
        initial_state = state("READY", 30)  # Startup enables but waits for external home request, even with stdin EOF.
        # Keep both log writers blocked longer than the device watchdogs. Core
        # and simulation must still exchange fresh feedback and heartbeats.
        deadline = time.monotonic() + .5
        while time.monotonic() < deadline:
            message = wait_for(lambda m: True, 1)
            assert message["system"]["state"] == "READY" and message["system"]["ready"], message
        drain_control_logs.set()
        print("PASS: blocked stdout does not stall Core/simulation initialization or heartbeat", flush=True)
        assert initial_state["wheel_joint_measurement"]["valid"] is False, initial_state
        assert abs(initial_state["wheel_reference"]["displacement"] + .080) < 1e-9, initial_state
        assert call(request("enter_standby"), "REJECTED")["result"]["reason"] == "GATEWAY_NOT_BOUND"
        if loss_phase in ("startup", "startup-silent"):
            checking.clear()
            if loss_phase == "startup":
                transmitting.set()  # Invalid diagnostic frames, but never a valid first input.
            check_fault_return(7101 if loss_phase == "startup" else 28673)
            return
        transmitting.set()
        # Gateway enables button submission only after fresh Core binding confirmation.
        wait_for(lambda m: m["valid"] and m["system"].get("source_authorized") and
                 m["system"].get("input_ready"))
        if loss_phase:
            if loss_phase != "READY":
                call(request("enter_standby"), "ACCEPTED")
                if loss_phase == "HOMING":
                    state("HOMING", 3)
                    wait_for(lambda m: m["system"]["state"] == "HOMING" and
                             max(abs(v) for side in ("left", "right")
                                 for v in m["arms"][side]["joint_velocity"]) > .02, 10)
                else:
                    state("STANDBY", 120)
                    if loss_phase != "STANDBY":
                        call(request("grasp_wheel"), "ACCEPTED")
                        if loss_phase == "GRASPING":
                            wait_for(lambda m: m["system"]["state"] == "GRASPING" and
                                     max(abs(v) for side in ("left", "right")
                                         for v in m["arms"][side]["joint_velocity"]) > .02, 30)
                        else:
                            state("FOLLOWING", 120)
                            if loss_phase == "RELEASING":
                                call(request("leave_wheel"), "ACCEPTED")
                                state("RELEASING", 3)
            checking.clear()
            check_fault_return()
            return
        call(request("grasp_wheel"), "REJECTED")
        call(request("enter_standby"), "ACCEPTED")
        state("HOMING", 3)
        homed = state("STANDBY", 120)
        assert abs(homed["wheel_reference"]["displacement"] + .080) < 1e-9, homed
        call(request("enter_standby"), "COMPLETED")
        if flight_source == "JOYSTICK":
            req = request("enter_standby")
            del req["parameters"]["server_session_id"]
            call(req, "COMPLETED")
            req = request("enter_standby")
            req["client_session_id"] = "restarted-gateway"
            req["parameters"]["server_session_id"] = "ignored-old-core"
            call(req, "COMPLETED")
            req["client_session_id"] = "another-text-marker"
            del req["parameters"]["server_session_id"]
            call(req, "COMPLETED")  # Same request ID still deduplicates across labels.
        for field, value in (("clock_id", "foreign"),
                             ("target", "manipulator"), ("operation", "emergency"),
                             ("issued_mono_us", time.monotonic_ns() // 1000 + 10000000)):
            req = request("grasp_wheel")
            req[field] = value
            call(req, "REJECTED")
        for key, value in (("source", None), ("button", "1"), ("button", 12)):
            req = request("grasp_wheel")
            req["parameters"][key] = value
            call(req, "REJECTED")
        req = request("grasp_wheel")
        req["issued_mono_us"] -= 2000000
        call(req, "EXPIRED")
        req = request("grasp_wheel")
        req["gateway_observation"] = "QUEUED"
        call(req, "REJECTED")  # Recording copies are never executable.
        dealer.send_multipart([b"", json.dumps(request("grasp_wheel")).encode()])
        call(request("exit_control"), "REJECTED")  # Still STANDBY: malformed multipart did not grasp.
        grasp = request("grasp_wheel")
        accepted = call(grasp, "ACCEPTED")
        assert call(grasp, "ACCEPTED") == accepted
        req = copy.deepcopy(grasp)
        req["operation"] = "leave_wheel"
        if flight_source == "FLIGHT": req["parameters"]["operation_code"] = 0x50
        assert call(req, "REJECTED")["result"]["reason"] == "REQUEST_ID_CONFLICT"
        call(request("grasp_wheel"), "REJECTED")  # BUSY during the original task.
        grasped = state("FOLLOWING", 120)
        measured = wait_for(lambda m: m.get("wheel_joint_measurement", {}).get("valid"), 5)
        wheel = measured["wheel_joint_measurement"]
        assert measured["software_lock"] and wheel["source"] == "joint_fk", measured
        assert wheel["sample_mono_us"] == min(measured["arms"][side]["sample_mono_us"]
                                             for side in ("left", "right")), measured
        assert math.isfinite(wheel["angle"]) and math.isfinite(wheel["displacement"]), measured
        # FOLLOWING uses the measured hold reference; the next CONTROL command
        # must independently return to the fixed midpoint (verified below).
        assert -.150 <= grasped["wheel_reference"]["displacement"] <= 0, grasped
        assert call(grasp, "ACCEPTED") == accepted  # Cached even beyond the original deadline.
        transmitting.clear()
        time.sleep(.15)
        call(request("start_control"), "REJECTED")  # Input guard required at entry.
        transmitting.set()
        time.sleep(.15)
        call(request("start_control"), "COMPLETED")
        state("CONTROL")
        wait_for(lambda m: m["system"]["state"] == "CONTROL" and
                 m["system"]["control_source"] == flight_source and
                 abs(m["wheel_reference"]["displacement"] + .080) < .0004, 10)
        flight_target = (.04, -.01)
        # A static hardware sample must reach the target using only fresh device checks.
        wait_for(lambda m: m["system"]["state"] == "CONTROL" and
                 m["system"]["control_source"] == flight_source and
                 abs(m["wheel_reference"]["angle"] + .04 * .87266) < .002 and
                 abs(m["wheel_reference"]["displacement"] + .0807) < .0004, 20)
        check_monitor_control()
        # One request leaves CONTROL while Servo is active; no EXIT_CONTROL needed.
        call(request("leave_wheel"), "ACCEPTED")
        released = state("STANDBY", 120)
        assert released["wheel_joint_measurement"]["valid"] is False, released
        print("PASS: six-operation service, validation/dedup, static input motion, normal release", flush=True)
        call(request("grasp_wheel"), "ACCEPTED")
        state("FOLLOWING", 120)
        call(request("start_control"), "COMPLETED")
        control_start = state("CONTROL")
        # During joint takeover wheel_reference stays at the last software pose.
        # Detect actual arm motion, not intermediate wheel-coordinate changes.
        flight_target = (.3, -.1)
        wait_for(lambda m: m["system"]["state"] == "CONTROL" and
                 max(abs(a - b) for side in ("left", "right")
                     for a, b in zip(m["arms"][side]["joint_position"],
                                     control_start["arms"][side]["joint_position"])) > .005 and
                 max(abs(v) for side in ("left", "right")
                     for v in m["arms"][side]["joint_velocity"]) > .02, 10)
        checking.clear()  # RS422 revokes input; joystick freezes its device-check timestamp.
        if flight_source == "FLIGHT":
            returning = state("RELEASING", 5)
            assert returning["system"]["returning_on_fault"], returning["system"]
            assert "RS422" in returning["system"]["current_error"], returning["system"]
            assert returning["system"]["current_error_code"] == 7101, returning["system"]
            assert returning["system"]["last_error_code"] == 7101, returning["system"]
            generation = returning["system"]["generation"]
            # Keep communication stale throughout the local release/home trajectory.
            # Inspect every state: no transient STANDBY or resumed CONTROL is allowed.
            def returned_to_error(m):
                system = m["system"]
                assert system["state"] in ("RELEASING", "ERROR"), system
                assert "RS422" in system["current_error"], system
                assert system["current_error_code"] == system["last_error_code"] == 7101, system
                if system["state"] == "RELEASING":
                    assert system["generation"] == generation and system["returning_on_fault"], system
                    return False
                actual = m["arms"]["left"]["joint_position"] + m["arms"]["right"]["joint_position"]
                assert max(abs(a-b) for a,b in zip(actual,home)) <= robot.get("home_position_tolerance", .02), m
                assert not m["software_lock"], m
                return True
            wait_for(returned_to_error, 120, allow_error=True)
            print("PASS: RS422 loss while moving releases and reaches home before ERROR, without fresh input", flush=True)
        else:
            state("ERROR", 5)
        stopped_state = wait_for(lambda m: m["system"]["state"] == "ERROR" and
                                m["system"].get("settled"), 5, allow_error=True)
        # Stay beyond the old one-second enable/stop deadline. Inspect every update,
        # including after fresh input returns: ERROR must hold without auto-resume.
        checking.set()
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            message = wait_for(lambda m: True, 1, allow_error=True)
            assert message["system"]["state"] == "ERROR", message["system"]
            assert message["system"]["settled"], message["system"]
            if flight_source == "FLIGHT":
                assert message["system"]["current_error_code"] == message["system"]["last_error_code"] == 7101, message["system"]
            assert message["wheel_reference"] == stopped_state["wheel_reference"]
            assert all(message["arms"][side]["enabled"] for side in ("left", "right"))
        call(request("start_control"), "REJECTED")
        # Sixth request reaches the FSM, with the existing recovery guard result left authoritative.
        req = request("reset_error")
        dealer.send_json(req)
        assert dealer.poll(2000)
        response = dealer.recv_json()
        assert response["request_id"] == req["request_id"]
        assert response["status"] == "ACCEPTED", response
        state("RELEASING", 5, allow_error=True)
        recovered = state("STANDBY", 120)
        if flight_source == "FLIGHT":
            assert recovered["system"]["current_error_code"] == 0, recovered["system"]
            assert recovered["system"]["last_error_code"] == 7101, recovered["system"]
        print("PASS: moving ERROR stop, stable enabled hold beyond 1 s, no auto-resume, reset releases and homes", flush=True)
    finally:
        drain_control_logs.set()
        stopped.set()
        publisher.join()
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        for log_reader in log_readers:
            log_reader.join(timeout=5)
            assert not log_reader.is_alive(), "Control log reader failed to stop"
        for log in logs:
            log.close()
        sub.close(0)
        dealer.close(0)
        context.term()


if __name__ == "__main__":
    main()
