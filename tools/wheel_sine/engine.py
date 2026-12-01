"""Single-frequency acquisition over the existing, leased Managed test input."""
import bisect
import csv
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wheel_accuracy.ui import Controller as BaseController, target
from wheel_bandwidth.analyze import fit_sine


def default_output(resource=None):
    resource = Path(resource) if resource is not None else Path(__file__).resolve().parents[2]
    recording = os.environ.get('AVIATOR_RECORDING_DIR')
    if recording:
        return Path(recording).expanduser().resolve() / 'wheel_sine'
    if (resource / '../../release-version.json').is_file():
        # Deployment creates this writable link outside the read-only install.
        return (resource / 'logs/wheel_sine').resolve()
    return resource / 'output/wheel_sine'


class Controller(BaseController):
    def close(self):
        super().close()
        # Keep the lease expired long enough for the gateway/Core watchdog.
        # The base client's reconnect throttle uses last_connect.
        self.last_connect = time.monotonic()


def configuration(system_path):
    system_path = Path(system_path).resolve()
    system = yaml.safe_load(system_path.read_text())
    robot_path = (system_path.parent / system['robot']).resolve()
    robot = yaml.safe_load(robot_path.read_text())
    source = robot.get('grasp_wheel', {}).get('source', 'wheel_initial')
    if source not in ('camera', 'wheel_initial'):
        raise ValueError('grasp_wheel.source 必须为 camera 或 wheel_initial')
    return dict(system_path=str(system_path), robot_path=str(robot_path), grasp_source=source,
                system=system, robot=robot)


@dataclass
class Settings:
    axis: str = 'rotation'
    amplitude: float = 3.0  # deg or mm
    frequency: float = .2
    settle_cycles: int = 2
    measure_cycles: int = 3
    feedback: str = 'wheel_joint_measurement'

    @property
    def duration(self):
        return (2 + self.settle_cycles + self.measure_cycles) / self.frequency

    @property
    def key(self):
        return 'angle' if self.axis == 'rotation' else 'displacement'

    @property
    def scale(self):
        return 180 / math.pi if self.axis == 'rotation' else 1000

    @property
    def unit(self):
        return 'deg' if self.axis == 'rotation' else 'mm'

    def validate(self, center):
        if self.axis not in ('rotation', 'translation'):
            raise ValueError('请选择滚转或推拉')
        if self.feedback not in ('wheel_joint_measurement', 'wheel_measurement'):
            raise ValueError('请选择真实反馈通道')
        if not math.isfinite(self.amplitude) or not 0 < self.amplitude <= (10 if self.axis == 'rotation' else 30):
            raise ValueError('幅值须为 (0,10] ° 或 (0,30] mm（峰值）')
        if not math.isfinite(self.frequency) or not .05 <= self.frequency <= 1:
            raise ValueError('频率须为 0.05～1 Hz')
        if not 0 <= self.settle_cycles <= 20 or not 2 <= self.measure_cycles <= 100:
            raise ValueError('稳定周期须为 0～20，测量周期须为 2～100')
        if self.duration > 1800:
            raise ValueError('单次测试总时长不能超过 1800 s')
        for sign in (-1, 1):
            p = dict(center)
            p[self.key] += sign * self.amplitude / self.scale
            target(math.degrees(p['angle']), p['displacement'] * 1000)

    def measuring(self, t):
        return 1 + self.settle_cycles <= t * self.frequency < 1 + self.settle_cycles + self.measure_cycles

    def point(self, t, center):
        cycles = max(0., t * self.frequency)
        total = 2 + self.settle_cycles + self.measure_cycles
        def smooth(x):
            x = min(1., max(0., x))
            return x*x*x*(10 + x*(-15 + 6*x))
        envelope = smooth(cycles) * smooth(total - cycles)
        point = dict(center)
        point[self.key] += self.amplitude / self.scale * envelope * math.sin(2 * math.pi * cycles)
        return point


def analyze(rows, settings, completed):
    result = dict(valid=False, completed=completed, phase_convention='positive lag; principal interval [-180,180)',
                  feedback=settings.feedback, unit=settings.unit)
    if not completed:
        return dict(result, reason='测试中止；不输出完整测试相位')
    data = [r for r in rows if r['measure']]
    if len(data) < 20:
        return dict(result, reason='稳定段数据不足')
    t, command, feedback = (np.array([r[k] for r in data]) for k in ('t_s', 'command', 'feedback'))
    dt = np.diff(t)
    if not np.isfinite(np.r_[t, command, feedback]).all() or np.any(dt <= 0):
        return dict(result, reason='采样时间或数据无效')
    if ((t[-1] - t[0]) * settings.frequency < settings.measure_cycles - .15
            or np.max(dt) * settings.frequency > .15
            or len(dt) / (t[-1] - t[0]) / settings.frequency < 20):
        return dict(result, reason='稳定段覆盖不足、采样间断或每周期少于 20 点')
    ai, pi, ri = fit_sine(t, command, settings.frequency)
    ao, po, ro = fit_sine(t, feedback, settings.frequency)
    if ai < settings.amplitude * .1 or ao < max(1e-6, ai * .01):
        return dict(result, reason='激励或反馈幅值过小，无法可靠计算相位')
    if ri / ai > .25 or ro / ao > .25:
        return dict(result, reason='波形偏离正弦过大，无法可靠计算相位')
    lag = float((pi - po + math.pi) % (2 * math.pi) - math.pi) * 180 / math.pi
    return dict(result, valid=True, reason='', phase_lag_deg=lag,
                delay_ms=lag / (360 * settings.frequency) * 1000,
                gain=ao/ai, input_amplitude=ai, output_amplitude=ao, residual_rms=ro,
                samples=len(data), sample_rate_hz=len(dt)/(t[-1]-t[0]))


class Experiment:
    def __init__(self, controller, mode, config):
        self.controller, self.mode, self.config = controller, mode, config
        self.stage = 'idle'
        self.message = '请依次 Home、抓握，然后开始测试'
        self.rows, self.history = [], []
        self.result = None
        self.directory = None
        self.files = []
        self.awaiting = None
        self.last_tick = None
        self.stop_deadline = None

    @property
    def active(self):
        return self.stage in ('preparing', 'running')

    def measurement(self, now):
        m = self.controller.state.get(self.settings.feedback, {})
        stamp = m.get('sample_mono_us', 0)
        value = m.get(self.settings.key)
        if (not m.get('valid') or not isinstance(stamp, (int, float)) or not 0 <= now - stamp < 100000
                or not isinstance(value, (int, float)) or not math.isfinite(value)):
            raise ValueError('选定反馈无效或超过 100 ms；不会使用指令参考替代')
        return int(stamp), value * self.settings.scale

    def start(self, settings, output):
        c = self.controller
        if self.active or self.stop_deadline is not None or c.pending or not c.ready or c.phase != 'FOLLOWING' or not c.state.get('system', {}).get('settled'):
            raise ValueError('请等待抓握完成 / FOLLOWING 刚度切换完成')
        center = c.state.get('wheel_reference', {})
        settings.validate(center)
        self.settings = settings
        self.measurement(time.monotonic_ns() // 1000)
        directory = Path(output).expanduser().resolve() / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        try:
            directory.mkdir(parents=True, exist_ok=False)
        except OSError as error:
            raise ValueError(f'无法创建 CSV 目录 {directory}：{error}；请选择当前用户可写的目录') from error
        self.directory, self.center = directory, dict(center)
        self.rows, self.history, self.result, self.awaiting = [], [], None, None
        self.stop_deadline = None
        self.metadata = dict(settings=asdict(settings), center=center, mode=self.mode, configuration=self.config,
                             completed=False, status='preparing', created_at=datetime.now().astimezone().isoformat(),
                             feedback_note='joint FK is an estimate, not a camera measurement; fake-hand only simulates hands')
        try:
            self.save_metadata()
            for filename in ('samples.csv', 'commands.csv'):
                self.files.append((directory / filename).open('w', newline='', buffering=1))
            self.samples = csv.DictWriter(self.files[0], fieldnames=[
                'sample_mono_us', 'received_mono_us', 't_s', 'measure', 'command', 'feedback', 'error',
                'reference', 'unit', 'axis', 'amplitude', 'frequency_hz', 'feedback_source', 'mode', 'grasp_source'])
            self.samples.writeheader()
            self.commands = csv.writer(self.files[1])
            self.commands.writerow(['sent_mono_us', 'id', 'angle_rad', 'displacement_m'])
            c.move(center, '准备正弦测试')
        except Exception:
            self.close_files()
            raise
        self.stage = 'preparing'
        self.message = '进入 CONTROL 并保持当前抓握位置…'
        self.last_tick = time.monotonic()

    def save_metadata(self):
        (self.directory / 'run.json').write_text(json.dumps(self.metadata, ensure_ascii=False, indent=2, allow_nan=False))

    def close_files(self):
        for file in self.files:
            file.close()
        self.files = []

    def finish(self, completed, reason):
        if not self.active:
            return
        self.stage = 'idle'
        self.message = reason + '；已结束输出，等待退出控制'
        self.stop_deadline = time.monotonic() + 3
        self.stop_sent = False
        self.check_stop()
        self.close_files()
        self.result = analyze(self.rows, self.settings, completed)
        self.metadata.update(completed=completed, status=reason, result=self.result)
        self.save_metadata()
        with (self.directory / 'summary.csv').open('w', newline='') as file:
            writer = csv.DictWriter(file, fieldnames=list(self.result))
            writer.writeheader()
            writer.writerow(self.result)

    def check_stop(self):
        if self.stop_deadline is None:
            return
        c = self.controller
        try:
            if time.monotonic() >= self.stop_deadline:
                raise ValueError('退出控制未确认，已断开输入租约')
            if c.ready and c.phase == 'CONTROL':
                if not self.stop_sent:
                    # Gateway consumes at most one target/operation per batch.
                    # Do not let an in-flight target swallow EXIT_CONTROL.
                    if self.awaiting:
                        identity, sent = self.awaiting
                        reply = c.status.get('result') or {}
                        if reply.get('id') != identity:
                            if time.monotonic_ns()//1000 - sent < 100000:
                                return
                            raise ValueError('停止前目标确认超时，已断开输入租约')
                        self.awaiting = None
                    c.pending = None
                    c.operation('exit_control')
                    self.stop_sent = True
            elif c.phase in ('ERROR', 'EMERGENCY_STOP') or (c.phase == 'FOLLOWING' and c.pending is None):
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
            return
        now_s = time.monotonic()
        now = time.monotonic_ns() // 1000
        c = self.controller
        try:
            if self.last_tick is not None and now_s - self.last_tick >= .1:
                raise ValueError('测试循环停顿超过 100 ms')
            self.last_tick = now_s
            if not c.ready or c.phase in ('ERROR', 'EMERGENCY_STOP'):
                raise ValueError('连接、Core 就绪状态或反馈丢失')
            if self.stage == 'preparing':
                if c.pending:
                    return
                if c.phase != 'CONTROL' or '指令参考已到点' not in c.message:
                    raise ValueError('进入控制失败：' + c.message)
                self.measurement(now)
                self.start_us = now
                self.last_sample = 0
                self.last_send = 0
                self.stage = 'running'
            if c.phase != 'CONTROL':
                raise ValueError('已离开 CONTROL')
            t = (now - self.start_us) / 1e6
            if self.awaiting:
                identity, sent = self.awaiting
                reply = c.status.get('result') or {}
                if reply.get('id') == identity:
                    if reply.get('status') != 'ACCEPTED':
                        raise ValueError('目标指令未接受：' + str(reply))
                    self.awaiting = None
                elif now - sent >= 100000:
                    raise ValueError('目标确认超时')
            stamp, value = self.measurement(now)
            if stamp > self.last_sample and stamp >= self.start_us and self.history:
                index = bisect.bisect_right(self.history, (stamp, math.inf)) - 1
                if index >= 0:
                    sample_t = (stamp - self.start_us) / 1e6
                    command = self.history[index][1]
                    row = dict(sample_mono_us=stamp, received_mono_us=now, t_s=sample_t,
                               measure=int(self.settings.measuring(sample_t)), command=command, feedback=value,
                               error=value-command, reference=c.state['wheel_reference'][self.settings.key]*self.settings.scale,
                               unit=self.settings.unit, axis=self.settings.axis, amplitude=self.settings.amplitude,
                               frequency_hz=self.settings.frequency, feedback_source=self.settings.feedback,
                               mode=self.mode, grasp_source=self.config['grasp_source'])
                    self.samples.writerow(row)
                    self.rows.append(row)
                    self.last_sample = stamp
            if t >= self.settings.duration:
                self.finish(True, '测试完成')
                return
            if self.awaiting is None and now - self.last_send >= 20000:
                point = self.settings.point(t, self.center)
                identity = c.command('target', **point)
                self.awaiting = identity, now
                self.last_send = now
                self.history.append((now, point[self.settings.key] * self.settings.scale))
                self.commands.writerow([now, identity, point['angle'], point['displacement']])
            self.message = f"{'测量' if self.settings.measuring(t) else '渐入 / 稳定 / 渐出'} · {t:.1f} / {self.settings.duration:.1f} s"
        except (ValueError, OSError, KeyError, TypeError) as error:
            self.finish(False, str(error))
