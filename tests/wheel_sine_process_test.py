"""Sine acquisition + real gateway + Managed Core + MuJoCo on isolated ports."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

import yaml


def main():
    bus, simulation, core, gateway, root = sys.argv[1:6]
    root = Path(root)
    sys.path.insert(0, str(root / "tools/wheel_sine"))
    from engine import Controller, Experiment, Settings
    directory = Path(tempfile.mkdtemp(prefix="wheel-sine-test-"))
    print(f"Wheel sine test logs: {directory}", flush=True)
    reservations = []
    for _ in range(4):
        sock = socket.socket()
        sock.bind(("127.0.0.1", 0))
        reservations.append(sock)
    endpoints = [f"tcp://127.0.0.1:{s.getsockname()[1]}" for s in reservations]
    for sock in reservations:
        sock.close()
    config = yaml.safe_load((root / "config/system.yaml").read_text())
    config["photoelectric_emergency"] = {"enabled": False}
    config.update(robot="robot.yaml", bus=dict(publish=endpoints[0], subscribe=endpoints[1]),
                  manipulator_service=endpoints[2])
    robot = yaml.safe_load((root / "config/robot.yaml").read_text())
    for key in ("model", "urdf", "grasp", "posture"):
        robot[key] = str((root / "config" / robot[key]).resolve())
    robot["viewer"] = False
    # This UI fixture has no camera publisher; grasp its known initial pose.
    robot["grasp_wheel"] = {"source": "wheel_initial"}
    flight = yaml.safe_load((root / "config/flight.yaml").read_text())
    flight.update(publish=endpoints[0], subscribe=endpoints[1], service=endpoints[3],
                  lock_file=str(directory / "gateway.lock"), service_timeout_ms=1000)
    for name, value in (("system", config), ("robot", robot), ("flight", flight)):
        (directory / f"{name}.yaml").write_text(yaml.safe_dump(value))
    children, logs = [], []
    controller = Controller(str(directory / "ui.sock"))
    experiment = Experiment(controller, "MuJoCo 仿真", {"grasp_source": "wheel_initial"})

    def start(name, command):
        log = (directory / f"{name}.log").open("w")
        logs.append(log)
        children.append(subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                         env={**os.environ, "SDL_VIDEODRIVER": "invalid-no-sdl-in-test-mode"}))

    def wait(predicate, timeout=40, allow_error=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            controller.tick()
            experiment.tick()
            assert all(p.poll() is None for p in children), "Child exited; see logs"
            if not allow_error:
                assert controller.phase not in ("ERROR", "EMERGENCY_STOP"), controller.state
            if predicate():
                return
            time.sleep(.01)
        raise AssertionError(f"Timed out: {controller.message}; {controller.status}")

    def operation(name, phase):
        wait(lambda: controller.ready and controller.pending is None)
        controller.operation(name)
        wait(lambda: controller.pending is None and controller.phase == phase, timeout=80)
        assert controller.message.startswith("操作完成"), controller.message
        print(f"PASS {name} -> {phase}", flush=True)

    try:
        start("bus", [bus, "--input", endpoints[0], "--output", endpoints[1],
                      "--lock-file", str(directory / "bus.lock")])
        start("simulation", [simulation, "--config", str(directory / "system.yaml"), "--headless", "--no-camera"])
        start("gateway", [gateway, "--config", str(directory / "flight.yaml"),
                          "--test-ui-socket", controller.path])
        start("core", [core, "--config", str(directory / "system.yaml"), "--operation-service", endpoints[3]])
        wait(lambda: controller.ready and controller.phase == "READY", timeout=60)
        operation("enter_standby", "STANDBY")
        operation("grasp_wheel", "FOLLOWING")
        settings = Settings(amplitude=1., frequency=.5, settle_cycles=1, measure_cycles=2,
                            feedback="wheel_joint_measurement")
        experiment.start(settings, directory / "results")
        wait(lambda: not experiment.active, timeout=35)
        assert experiment.metadata['completed'], experiment.message
        assert len(experiment.rows) > 100, len(experiment.rows)
        assert (experiment.directory / 'samples.csv').stat().st_size > 1000
        assert experiment.result['valid'], experiment.result
        print(f"PASS sine acquisition and phase: {experiment.result}", flush=True)
        wait(lambda: controller.pending is None and controller.phase == 'FOLLOWING')
        # Exercise the UI's simulation default and the other command axis.
        physical = Settings(axis='translation', amplitude=2., frequency=.5,
                            settle_cycles=1, measure_cycles=2, feedback='wheel_measurement')
        experiment.start(physical, directory / 'results')
        wait(lambda: not experiment.active, timeout=35)
        assert experiment.metadata['completed'], experiment.message
        assert len(experiment.rows) > 100
        assert all(r['feedback_source'] == 'wheel_measurement' and r['unit'] == 'mm'
                   for r in experiment.rows)
        assert experiment.result['valid'] or experiment.result['reason']
        print(f"PASS translation physical feedback: {experiment.result}", flush=True)
        wait(lambda: controller.pending is None and controller.phase == 'FOLLOWING')
        # Stop mid-test preserves partial data and never reports a complete phase.
        experiment.start(settings, directory / "results")
        wait(lambda: len(experiment.rows) > 10)
        experiment.finish(False, 'test stop')
        assert not experiment.result['valid']
        wait(lambda: controller.pending is None and controller.phase == 'FOLLOWING')
        operation("leave_wheel", "STANDBY")
        print("PASS stop, partial CSV and release", flush=True)
    finally:
        controller.close()
        # Let Core release/disable while the device and bus are still alive.
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        for log in logs:
            log.close()


if __name__ == "__main__":
    main()
