"""Single-frequency acquisition over the existing, leased Managed test input."""

import bisect
import csv
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wheel_accuracy.ui import Controller as BaseController, target
from wheel_bandwidth.analyze import fit_sine


COMMAND_PERIOD_US = 20000
MIN_SAMPLES_PER_CYCLE = 6
MAX_GAP_CYCLES = 0.25


class CsvLog:
    """Disk IO only; this worker never sends commands or renews the lease."""

    def __init__(self, files):
        self.files = files
        self.queue = queue.Queue(maxsize=4096)
        self.closing = threading.Event()
        self.done = threading.Event()
        self.error = None
        self.finalize = None
        self.thread = threading.Thread(target=self.run, name="wheel-sine-csv", daemon=True)
        self.thread.start()

    def check(self):
        if self.error is not None:
            raise OSError(f"CSV 写入失败：{self.error}")

    def write(self, writer, row):
        self.check()
        try:
            self.queue.put_nowait((writer, row))
        except queue.Full:
            raise OSError("CSV 写入积压，已停止测试") from None

    def close(self, finalize=None):
        self.finalize = finalize
        self.closing.set()

    def run(self):
        try:
            while not self.closing.is_set() or not self.queue.empty():
                try:
                    writer, row = self.queue.get(timeout=0.02)
                except queue.Empty:
                    continue
                if self.error is None:
                    try:
                        writer(row)
                    except Exception as error:
                        self.error = error
            for file in self.files:
                try:
                    file.close()
                except OSError as error:
                    self.error = error
            if self.finalize is not None:
                self.finalize(self.error)
        except Exception as error:
            self.error = error
        finally:
            self.done.set()


def default_output(resource=None):
    resource = Path(resource) if resource is not None else Path(__file__).resolve().parents[2]
    recording = os.environ.get("AVIATOR_RECORDING_DIR")
    if recording:
        return Path(recording).expanduser().resolve() / "wheel_sine"
    logs = os.environ.get("AVIATOR_LOG_ROOT")
    if logs:
        directory = Path(logs).expanduser()
        if not directory.is_absolute():
            raise ValueError("AVIATOR_LOG_ROOT 必须为绝对目录")
        return directory.resolve() / "wheel_sine"
    if (resource / "../../release-version.json").is_file():
        # Deployment creates this writable link outside the read-only install.
        return (resource / "logs/wheel_sine").resolve()
    return resource / "output/wheel_sine"


class Controller(BaseController):
    def close(self):
        super().close()
        # Keep the lease expired long enough for the gateway/Core watchdog.
        # The base client's reconnect throttle uses last_connect.
        self.last_connect = time.monotonic()


def configuration(system_path):
    system_path = Path(system_path).resolve()
    system = yaml.safe_load(system_path.read_text())
    robot_path = (system_path.parent / system["robot"]).resolve()
    robot = yaml.safe_load(robot_path.read_text())
    source = robot.get("grasp_wheel", {}).get("source", "wheel_initial")
    if source not in ("camera", "wheel_initial"):
        raise ValueError("grasp_wheel.source 必须为 camera 或 wheel_initial")
    return dict(
        system_path=str(system_path),
        robot_path=str(robot_path),
        grasp_source=source,
        system=system,
        robot=robot,
    )


@dataclass
class Settings:
    axis: str = "rotation"
    amplitude: float = 3.0  # deg or mm
    frequency: float = 0.2
    settle_cycles: int = 2
    measure_cycles: int = 3
    feedback: str = "wheel_joint_measurement"

    @property
    def duration(self):
        return (2 + self.settle_cycles + self.measure_cycles) / self.frequency

    @property
    def key(self):
        return "angle" if self.axis == "rotation" else "displacement"

    @property
    def scale(self):
        return 180 / math.pi if self.axis == "rotation" else 1000

    @property
    def unit(self):
        return "deg" if self.axis == "rotation" else "mm"

    def validate(self, center):
        if self.axis not in ("rotation", "translation"):
            raise ValueError("请选择滚转或推拉")
        if self.feedback not in ("wheel_joint_measurement", "wheel_measurement"):
            raise ValueError("请选择真实反馈通道")
        if not math.isfinite(self.amplitude) or not 0 < self.amplitude <= (
            10 if self.axis == "rotation" else 30
        ):
            raise ValueError("幅值须为 (0,10] ° 或 (0,30] mm（峰值）")
        if not math.isfinite(self.frequency) or not 0.05 <= self.frequency <= 6:
            raise ValueError("频率须为 0.05～6 Hz")
        if not 0 <= self.settle_cycles <= 20 or not 2 <= self.measure_cycles <= 100:
            raise ValueError("稳定周期须为 0～20，测量周期须为 2～100")
        if self.duration > 1800:
            raise ValueError("单次测试总时长不能超过 1800 s")
        for sign in (-1, 1):
            p = dict(center)
            p[self.key] += sign * self.amplitude / self.scale
            target(math.degrees(p["angle"]), p["displacement"] * 1000)

    def measuring(self, t):
        return (
            1 + self.settle_cycles
            <= t * self.frequency
            < 1 + self.settle_cycles + self.measure_cycles
        )

    def point(self, t, center):
        cycles = max(0.0, t * self.frequency)
        total = 2 + self.settle_cycles + self.measure_cycles

        def smooth(x):
            x = min(1.0, max(0.0, x))
            return x * x * x * (10 + x * (-15 + 6 * x))

        envelope = smooth(cycles) * smooth(total - cycles)
        point = dict(center)
        point[self.key] += self.amplitude / self.scale * envelope * math.sin(2 * math.pi * cycles)
        return point


def fit_commands(commands, settings):
    """Integrate the sent zero-order hold over whole measurement cycles.

    Sampling this staircase only at feedback times aliases its harmonics and
    biases the input phase, especially when there are ~8 points/cycle at 6 Hz.
    Each command is held until the next send; transport/servo delay remains
    part of the measured response. Timestamps here are seconds from start.
    """
    t, values = np.asarray(commands, dtype=float).T
    if not np.isfinite(np.r_[t, values]).all() or np.any(np.diff(t) <= 0):
        raise ValueError("目标发送时间或数据无效")
    begin = (1 + settings.settle_cycles) / settings.frequency
    end = begin + settings.measure_cycles / settings.frequency
    if t[0] > begin or t[-1] < end:
        raise ValueError("目标记录未覆盖完整测量段")
    first = np.searchsorted(t, begin, side="right") - 1
    last = np.searchsorted(t, end, side="left")
    edges = np.r_[begin, t[first + 1 : last], end]
    # Include the full command intervals at both edges in the gap check.
    gaps = np.diff(t[first : last + 1])
    rate = len(gaps) / (t[last] - t[first])
    if (
        rate / settings.frequency < MIN_SAMPLES_PER_CYCLE
        or np.max(gaps) * settings.frequency > MAX_GAP_CYCLES
    ):
        raise ValueError("目标发送不足：每周期少于 6 点或间隔超过 1/4 周期")
    held = values[first:last] - values[first]
    dt = np.diff(edges)
    phase = 2 * np.pi * settings.frequency * edges
    duration = end - begin
    w = 2 * np.pi * settings.frequency
    a = 2 * np.sum(held * (np.cos(phase[:-1]) - np.cos(phase[1:]))) / (w * duration)
    b = 2 * np.sum(held * (np.sin(phase[1:]) - np.sin(phase[:-1]))) / (w * duration)
    mean = np.sum(held * dt) / duration
    amplitude = float(np.hypot(a, b))
    residual = math.sqrt(max(0.0, np.sum((held - mean) ** 2 * dt) / duration - amplitude**2 / 2))
    return amplitude, float(np.arctan2(b, a)), residual, rate


def analyze(rows, settings, completed, commands=None):
    result = dict(
        valid=False,
        completed=completed,
        phase_convention="positive lag; principal interval [-180,180)",
        feedback=settings.feedback,
        unit=settings.unit,
    )
    if not completed:
        return dict(result, reason="测试中止；不输出完整测试相位")
    data = [r for r in rows if r["measure"]]
    if len(data) < 2 * MIN_SAMPLES_PER_CYCLE:
        return dict(result, reason="稳定段数据不足")
    t, command, feedback = (np.array([r[k] for r in data]) for k in ("t_s", "command", "feedback"))
    dt = np.diff(t)
    if not np.isfinite(np.r_[t, command, feedback]).all() or np.any(dt <= 0):
        return dict(result, reason="采样时间或数据无效")
    rate = len(dt) / (t[-1] - t[0])
    result.update(
        samples=len(data), sample_rate_hz=rate, samples_per_cycle=rate / settings.frequency
    )
    begin = (1 + settings.settle_cycles) / settings.frequency
    end = begin + settings.measure_cycles / settings.frequency
    # At 6 Hz/50 Hz, each boundary can lie almost .12 cycles from a sample.
    # Check both edges separately instead of a fixed .15-cycle span deficit.
    edge_tolerance = min(MAX_GAP_CYCLES / settings.frequency, 1.5 * float(np.median(dt)))
    if (
        t[0] < begin
        or t[-1] >= end
        or t[0] - begin > edge_tolerance
        or end - t[-1] > edge_tolerance
    ):
        return dict(result, reason="稳定段未覆盖完整测量周期")
    if (
        np.max(dt) * settings.frequency > MAX_GAP_CYCLES
        or rate / settings.frequency < MIN_SAMPLES_PER_CYCLE
    ):
        return dict(result, reason="反馈采样不足：每周期少于 6 点或间隔超过 1/4 周期")
    try:
        if commands is None:
            ai, pi, ri = fit_sine(t, command, settings.frequency)
        else:
            ai, pi, ri, command_rate = fit_commands(commands, settings)
            result.update(
                command_rate_hz=command_rate,
                command_samples_per_cycle=command_rate / settings.frequency,
            )
        ao, po, ro = fit_sine(t, feedback, settings.frequency)
    except ValueError as error:
        return dict(result, reason=str(error))
    result.update(input_amplitude=ai, output_amplitude=ao, input_residual_rms=ri, residual_rms=ro)
    if ai < settings.amplitude * 0.1 or ao < max(1e-6, ai * 0.01):
        return dict(result, reason="激励或反馈幅值过小，无法可靠计算相位")
    if ri / ai > 0.25 or ro / ao > 0.25:
        return dict(result, reason="波形偏离正弦过大，无法可靠计算相位")
    lag = float((pi - po + math.pi) % (2 * math.pi) - math.pi) * 180 / math.pi
    return dict(
        result,
        valid=True,
        reason="",
        phase_lag_deg=lag,
        delay_ms=lag / (360 * settings.frequency) * 1000,
        gain=ao / ai,
    )


class Experiment:
    def __init__(self, controller, mode, config):
        self.controller, self.mode, self.config = controller, mode, config
        self.stage = "idle"
        self.message = "请依次 Home、抓握，然后开始测试"
        self.rows, self.history = [], []
        self.result = None
        self.directory = None
        self.files = []
        self.log = None
        self.awaiting = None
        self.last_tick = None
        self.stop_deadline = None

    @property
    def active(self):
        return self.stage in ("preparing", "running")

    @property
    def saving(self):
        return self.log is not None and not self.log.done.is_set()

    def measurement(self, now):
        m = self.controller.state.get(self.settings.feedback, {})
        stamp = m.get("sample_mono_us", 0)
        value = m.get(self.settings.key)
        if (
            not m.get("valid")
            or not isinstance(stamp, (int, float))
            or not 0 <= now - stamp < 100000
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            raise ValueError("选定反馈无效或超过 100 ms；不会使用指令参考替代")
        return int(stamp), value * self.settings.scale

    def start(self, settings, output):
        c = self.controller
        if (
            self.active
            or self.saving
            or self.stop_deadline is not None
            or c.pending
            or not c.ready
            or c.phase != "FOLLOWING"
            or not c.state.get("system", {}).get("settled")
        ):
            raise ValueError("请等待抓握完成 / FOLLOWING 刚度切换完成")
        center = c.state.get("wheel_reference", {})
        settings.validate(center)
        self.settings = settings
        self.measurement(time.monotonic_ns() // 1000)
        directory = Path(output).expanduser().resolve() / datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
        try:
            directory.mkdir(parents=True, exist_ok=False)
        except OSError as error:
            raise ValueError(
                f"无法创建 CSV 目录 {directory}：{error}；请选择当前用户可写的目录"
            ) from error
        self.directory, self.center = directory, dict(center)
        self.rows, self.history, self.result, self.awaiting = [], [], None, None
        self.files, self.log = [], None
        self.stop_deadline = None
        self.metadata = dict(
            settings=asdict(settings),
            center=center,
            mode=self.mode,
            configuration=self.config,
            completed=False,
            status="preparing",
            created_at=datetime.now().astimezone().isoformat(),
            feedback_note="joint FK is an estimate, not a camera measurement; fake-hand only simulates hands",
        )
        try:
            self.save_metadata()
            for filename in ("samples.csv", "commands.csv"):
                self.files.append((directory / filename).open("w", newline="", buffering=1))
            self.samples = csv.DictWriter(
                self.files[0],
                fieldnames=[
                    "sample_mono_us",
                    "received_mono_us",
                    "t_s",
                    "measure",
                    "command",
                    "feedback",
                    "error",
                    "reference",
                    "unit",
                    "axis",
                    "amplitude",
                    "frequency_hz",
                    "feedback_source",
                    "mode",
                    "grasp_source",
                ],
            )
            self.samples.writeheader()
            self.commands = csv.writer(self.files[1])
            self.commands.writerow(["sent_mono_us", "id", "angle_rad", "displacement_m"])
            self.log = CsvLog(self.files)
            c.move(center, "准备正弦测试")
        except Exception:
            self.close_files()
            raise
        self.stage = "preparing"
        self.message = "进入 CONTROL 并保持当前抓握位置…"
        self.last_tick = time.monotonic()

    def save_metadata(self):
        (self.directory / "run.json").write_text(
            json.dumps(self.metadata, ensure_ascii=False, indent=2, allow_nan=False)
        )

    def close_files(self):
        if self.log is not None:
            if not self.log.closing.is_set():
                self.log.close()
            self.log.thread.join(timeout=3)
            return
        for file in self.files:
            file.close()
        self.files = []

    def finish(self, completed, reason):
        if not self.active:
            return
        self.stage = "idle"
        self.message = reason + "；已结束输出，等待退出控制"
        self.stop_deadline = time.monotonic() + 3
        self.stop_sent = False
        self.check_stop()
        commands = [((stamp - self.start_us) / 1e6, value) for stamp, value in self.history]
        self.result = analyze(self.rows, self.settings, completed, commands)
        self.metadata.update(completed=completed, status=reason, result=self.result)
        directory, metadata = self.directory, dict(self.metadata)

        def finalize(error):
            if error is not None:
                metadata["recording_error"] = str(error)
            (directory / "run.json").write_text(
                json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False)
            )
            with (directory / "summary.csv").open("w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=list(metadata["result"]))
                writer.writeheader()
                writer.writerow(metadata["result"])

        self.log.close(finalize)

    def check_stop(self):
        if self.stop_deadline is None:
            return
        c = self.controller
        try:
            if time.monotonic() >= self.stop_deadline:
                raise ValueError("退出控制未确认，已断开输入租约")
            if c.ready and c.phase == "CONTROL":
                if not self.stop_sent:
                    # Gateway consumes at most one target/operation per batch.
                    # Do not let an in-flight target swallow EXIT_CONTROL.
                    if self.awaiting:
                        identity, sent = self.awaiting
                        reply = c.status.get("result") or {}
                        if reply.get("id") != identity:
                            if time.monotonic_ns() // 1000 - sent < 100000:
                                return
                            raise ValueError("停止前目标确认超时，已断开输入租约")
                        self.awaiting = None
                    c.pending = None
                    c.operation("exit_control")
                    self.stop_sent = True
            elif c.phase in ("ERROR", "EMERGENCY_STOP") or (
                c.phase == "FOLLOWING" and c.pending is None
            ):
                self.stop_deadline = None
            else:
                # START_CONTROL may still be in flight while the published phase
                # is FOLLOWING. Cancel the local continuation and drop its lease.
                c.close()
                self.stop_deadline = None
        except (OSError, ValueError) as error:
            c.close()
            self.stop_deadline = None
            self.message = str(error)

    def tick(self):
        if not self.active:
            self.check_stop()
            if self.log is not None and self.log.error is not None:
                self.message = f"文件保存失败：{self.log.error}；已停止输出"
            return
        now_s = time.monotonic()
        now = time.monotonic_ns() // 1000
        c = self.controller
        try:
            self.log.check()
            if self.last_tick is not None and now_s - self.last_tick >= 0.1:
                raise ValueError("测试循环停顿超过 100 ms")
            self.last_tick = now_s
            if not c.ready or c.phase in ("ERROR", "EMERGENCY_STOP"):
                raise ValueError("连接、Core 就绪状态或反馈丢失")
            if self.stage == "preparing":
                if c.pending:
                    return
                if c.phase != "CONTROL" or "指令参考已到点" not in c.message:
                    raise ValueError("进入控制失败：" + c.message)
                self.measurement(now)
                self.start_us = now
                self.last_sample = 0
                self.next_send = now
                self.stage = "running"
            if c.phase != "CONTROL":
                raise ValueError("已离开 CONTROL")
            t = (now - self.start_us) / 1e6
            if self.awaiting:
                identity, sent = self.awaiting
                reply = c.status.get("result") or {}
                if reply.get("id") == identity:
                    if reply.get("status") != "ACCEPTED":
                        raise ValueError("目标指令未接受：" + str(reply))
                    self.awaiting = None
                elif now - sent >= 100000:
                    raise ValueError("目标确认超时")
            stamp, value = self.measurement(now)
            if stamp > self.last_sample and stamp >= self.start_us and self.history:
                index = bisect.bisect_right(self.history, (stamp, math.inf)) - 1
                if index >= 0:
                    sample_t = (stamp - self.start_us) / 1e6
                    command = self.history[index][1]
                    row = dict(
                        sample_mono_us=stamp,
                        received_mono_us=now,
                        t_s=sample_t,
                        measure=int(self.settings.measuring(sample_t)),
                        command=command,
                        feedback=value,
                        error=value - command,
                        reference=c.state["wheel_reference"][self.settings.key]
                        * self.settings.scale,
                        unit=self.settings.unit,
                        axis=self.settings.axis,
                        amplitude=self.settings.amplitude,
                        frequency_hz=self.settings.frequency,
                        feedback_source=self.settings.feedback,
                        mode=self.mode,
                        grasp_source=self.config["grasp_source"],
                    )
                    self.log.write(self.samples.writerow, row)
                    self.rows.append(row)
                    self.last_sample = stamp
            if t >= self.settings.duration:
                self.finish(True, "测试完成")
                return
            if self.awaiting is None and now >= self.next_send:
                point = self.settings.point(t, self.center)
                identity = c.command("target", **point)
                self.awaiting = identity, now
                # Keep the 50 Hz cadence despite UI/ACK jitter, skipping missed
                # slots instead of drifting or replaying old trajectory points.
                self.next_send += (
                    (now - self.next_send) // COMMAND_PERIOD_US + 1
                ) * COMMAND_PERIOD_US
                self.history.append((now, point[self.settings.key] * self.settings.scale))
                self.log.write(
                    self.commands.writerow, [now, identity, point["angle"], point["displacement"]]
                )
            self.message = f"{'测量' if self.settings.measuring(t) else '渐入 / 稳定 / 渐出'} · {t:.1f} / {self.settings.duration:.1f} s"
        except (ValueError, OSError, KeyError, TypeError) as error:
            self.finish(False, str(error))
