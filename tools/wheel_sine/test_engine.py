"""Offline numerical and control lifecycle regression; never starts hardware."""
import csv
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from engine import Controller, Experiment, Settings, analyze, configuration, default_output, fit_commands


class FakeController:
    def __init__(self):
        self.ready = True
        self.pending = None
        self.phase = 'FOLLOWING'
        self.message = ''
        self.state = dict(system=dict(settled=True), wheel_reference=dict(angle=0., displacement=-.08))
        self.status = {}
        self.sent = []
        self.closed = False
        self.refresh()

    def refresh(self):
        self.state['wheel_joint_measurement'] = dict(valid=True, sample_mono_us=time.monotonic_ns()//1000,
                                                    angle=0., displacement=-.08)

    def move(self, point, label):
        self.phase = 'CONTROL'
        self.message = '指令参考已到点'

    def command(self, kind, **point):
        identity = str(len(self.sent))
        self.sent.append(point)
        self.status['result'] = dict(id=identity, status='ACCEPTED')
        return identity

    def operation(self, name):
        self.sent.append(name)
        self.phase = 'FOLLOWING'

    def close(self):
        self.closed = True
        self.ready = False
        self.pending = None


class Tests(unittest.TestCase):
    def test_output_directory_for_source_install_and_override(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict('os.environ', {}, clear=True):
            base = Path(tmp)
            resource = base / 'install/share/aviator'
            resource.mkdir(parents=True)
            self.assertEqual(default_output(resource), resource/'output/wheel_sine')
            (base/'install/release-version.json').write_text('{}')
            logs = base/'persistent/logs'
            logs.mkdir(parents=True)
            (resource/'logs').symlink_to(logs)
            self.assertEqual(default_output(resource), logs/'wheel_sine')
            default_output(resource).mkdir()
            probe = default_output(resource)/'probe.csv'
            probe.write_text('time,value\n0,0\n')
            self.assertTrue((logs/'wheel_sine/probe.csv').is_file())
            with patch.dict('os.environ', {'AVIATOR_RECORDING_DIR': str(base/'override')}):
                self.assertEqual(default_output(resource), base/'override/wheel_sine')

    def test_unwritable_output_never_starts_control(self):
        c = FakeController()
        e = Experiment(c, 'real', {'grasp_source': 'camera'})
        with patch.object(Path, 'mkdir', side_effect=PermissionError(13, 'Permission denied')):
            with self.assertRaisesRegex(ValueError, 'CSV 目录.*当前用户可写'):
                e.start(Settings(), '/unwritable')
        self.assertEqual(c.phase, 'FOLLOWING')
        self.assertFalse(e.active)
        self.assertEqual(c.sent, [])

    def rows(self, settings, lag=37, gain=.8):
        # Nonuniform source acquisition times, DC offset and known phase.
        rows = []
        for i in range(int(settings.duration*50)):
            t = i/50 + .001*math.sin(i)
            phase = 2*math.pi*settings.frequency*t
            rows.append(dict(t_s=t, measure=settings.measuring(t),
                             command=5+settings.amplitude*math.sin(phase),
                             feedback=2+gain*settings.amplitude*math.sin(phase-math.radians(lag))))
        return rows

    def test_known_phase_on_both_axes(self):
        for axis in ('rotation', 'translation'):
            for lag in (37, -24, 0):
                s = Settings(axis=axis, frequency=.7)
                result = analyze(self.rows(s, lag), s, True)
                self.assertTrue(result['valid'], result)
                self.assertAlmostEqual(result['phase_lag_deg'], lag, places=6)
                self.assertAlmostEqual(result['delay_ms'], lag/360/.7*1000, places=6)
                self.assertAlmostEqual(result['gain'], .8, places=6)

    def test_frequency_bounds(self):
        for axis in ('rotation', 'translation'):
            for frequency in (.05, 1., 3., 6.):
                Settings(axis=axis, frequency=frequency).validate(dict(angle=0., displacement=-.08))
            for frequency in (.049, 6.001, float('nan'), float('inf')):
                with self.assertRaisesRegex(ValueError, '0.05～6 Hz'):
                    Settings(axis=axis, frequency=frequency).validate(dict(angle=0., displacement=-.08))

    def test_six_hz_two_cycles_at_fifty_hz(self):
        for axis in ('rotation', 'translation'):
            s = Settings(axis=axis, frequency=6., measure_cycles=2)
            result = analyze(self.rows(s), s, True)
            self.assertTrue(result['valid'], result)
            self.assertLess(result['samples'], 20)
            self.assertAlmostEqual(result['phase_lag_deg'], 37., places=6)
            self.assertAlmostEqual(result['gain'], .8, places=6)

    def held_input(self):
        s = Settings(frequency=6.)
        times = np.arange(0., s.duration + .02, .02)
        values = 5 + s.amplitude*np.sin(2*np.pi*s.frequency*times)
        return s, times, values

    def test_held_command_phase_independent_of_feedback_clock(self):
        s, times, values = self.held_input()
        commands = list(zip(times, values))
        # Closed-form 50 Hz zero-order hold frequency response at 6 Hz.
        amplitude = s.amplitude * np.sinc(s.frequency*.02)
        phase = -np.pi*s.frequency*.02
        ai, pi, ri, rate = fit_commands(commands, s)
        self.assertAlmostEqual(ai, amplitude, places=10)
        self.assertAlmostEqual(pi, phase, places=10)
        self.assertAlmostEqual(rate, 50.)
        self.assertLess(ri/ai, .25)
        for offset in (.001, .007, .013, .019):
            rows = []
            for t in np.arange(offset, s.duration, .02):
                value = values[np.searchsorted(times, t, side='right')-1]
                rows.append(dict(t_s=t, measure=s.measuring(t), command=value,
                                 feedback=2+.8*amplitude*np.sin(2*np.pi*s.frequency*t+phase-math.radians(37))))
            result = analyze(rows, s, True, commands)
            self.assertTrue(result['valid'], result)
            self.assertAlmostEqual(result['phase_lag_deg'], 37., places=8)
            self.assertAlmostEqual(result['gain'], .8, places=8)

    def test_high_frequency_quality_guards(self):
        s, times, values = self.held_input()
        rows = self.rows(s)
        measured = [r for r in rows if r['measure']]
        # Reject low sample rate, lost edges and a burst of missing feedback.
        for bad in (measured[::2], measured[2:], measured[:-2], measured[:8]+measured[12:]):
            self.assertFalse(analyze(bad, s, True)['valid'])
        for commands in (list(zip(times[::2], values[::2])), list(zip(times[:-12], values[:-12])),
                         [(t, v) for t, v in zip(times, values) if not .6 < t < .7]):
            self.assertFalse(analyze(rows, s, True, commands)['valid'])
        for r in rows:
            r['feedback'] += s.amplitude * math.sin(2*math.pi*12*r['t_s'])
        self.assertFalse(analyze(rows, s, True)['valid'])

    def test_six_hz_complete_acquisition_with_delayed_feedback(self):
        # A first-order plant driven by the actual held commands, with a
        # separate 50 Hz sensor clock and 5 ms event loop. No hardware starts.
        s = Settings(frequency=6., amplitude=1., settle_cycles=20, measure_cycles=12)
        tau, dt = .04, .005
        clock = [100.]
        with tempfile.TemporaryDirectory() as output, \
                patch('time.monotonic', side_effect=lambda: clock[0]), \
                patch('time.monotonic_ns', side_effect=lambda: round(clock[0]*1e9)):
            c = FakeController()
            e = Experiment(c, 'simulation', {'grasp_source': 'wheel_initial'})
            e.start(s, output)
            e.tick()
            feedback = 0.
            for tick in range(1, math.ceil(s.duration/dt)+5):
                command = c.sent[-1]['angle']
                feedback = command + (feedback-command)*math.exp(-dt/tau)
                clock[0] = 100.+tick*dt
                if tick % 4 == 1:
                    c.refresh()
                    c.state['wheel_joint_measurement']['angle'] = feedback
                e.tick()
                if not e.active:
                    break
            self.assertTrue(e.metadata['completed'], e.message)
            self.assertTrue(e.result['valid'], e.result)
            self.assertAlmostEqual(e.result['phase_lag_deg'], math.degrees(math.atan(2*math.pi*6*tau)), delta=1.)
            self.assertAlmostEqual(e.result['gain'], 1/math.hypot(1, 2*math.pi*6*tau), delta=.02)
            self.assertAlmostEqual(e.result['command_rate_hz'], 50., delta=1.)
            self.assertIn('exit_control', c.sent)
            e.close_files()

    def test_reject_bad_measurement(self):
        s = Settings()
        rows = self.rows(s)
        self.assertFalse(analyze(rows, s, False)['valid'])
        self.assertFalse(analyze(rows[:4], s, True)['valid'])
        for row in rows:
            row['feedback'] = 0
        self.assertFalse(analyze(rows, s, True)['valid'])
        rows = self.rows(s)
        rows = [r for r in rows if not 20 < r['t_s'] < 23]
        self.assertFalse(analyze(rows, s, True)['valid'])

    def test_motion_bounds_and_envelope(self):
        center = dict(angle=.1, displacement=-.08)
        for axis in ('rotation', 'translation'):
            s = Settings(axis=axis)
            s.validate(center)
            self.assertEqual(s.point(0, center), center)
            self.assertEqual(s.point(s.duration, center), center)
            for i in range(1000):
                p = s.point(i*s.duration/1000, center)
                self.assertLessEqual(abs(p[s.key]-center[s.key]), s.amplitude/s.scale+1e-10)
        for s in (Settings(amplitude=float('nan')), Settings(frequency=0), Settings(frequency=10),
                  Settings(measure_cycles=1), Settings(axis='translation', amplitude=30)):
            with self.assertRaises(ValueError):
                s.validate(dict(angle=0, displacement=-.01))

    def test_lifecycle_csv_and_stale_feedback(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'fake-hand', {'grasp_source': 'camera'})
            e.start(Settings(), output)
            e.tick()
            self.assertTrue(e.active)
            time.sleep(.025)
            c.refresh()
            e.tick()
            self.assertEqual(len(e.rows), 1)
            e.tick()  # identical source timestamp is not an extra sample
            self.assertEqual(len(e.rows), 1)
            c.state['wheel_joint_measurement']['valid'] = False
            e.tick()
            self.assertFalse(e.active)
            self.assertIn('exit_control', c.sent)
            self.assertFalse(e.result['valid'])
            e.close_files()
            with (e.directory/'samples.csv').open() as file:
                saved = list(csv.DictReader(file))
            self.assertEqual(len(saved), 1)
            self.assertEqual(saved[0]['grasp_source'], 'camera')
            self.assertEqual(saved[0]['mode'], 'fake-hand')
            self.assertFalse(json.loads((e.directory/'run.json').read_text())['completed'])

    def test_no_fallback_to_reference_and_no_automatic_restart(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            del c.state['wheel_joint_measurement']
            e = Experiment(c, 'real', {'grasp_source': 'wheel_initial'})
            with self.assertRaises(ValueError):
                e.start(Settings(), output)
            self.assertEqual(list(Path(output).iterdir()), [])
            c.refresh()
            e.start(Settings(), output)
            e.tick()
            e.last_tick -= 1
            e.tick()
            self.assertFalse(e.active)
            count = len(c.sent)
            c.refresh()
            e.tick()
            self.assertEqual(len(c.sent), count)
            e.close_files()

    def test_ack_timeout(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'real', {'grasp_source': 'camera'})
            e.start(Settings(), output)
            e.tick()
            c.status = {}
            e.awaiting = e.awaiting[0], e.awaiting[1]-110000
            c.refresh()
            e.tick()
            self.assertFalse(e.active)
            self.assertIn('确认超时', e.message)
            e.close_files()

    def test_unconfirmed_stop_drops_lease(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'real', {'grasp_source': 'camera'})
            e.start(Settings(), output)
            e.tick()
            c.operation = lambda name: None  # gateway never acknowledges exit
            e.finish(False, 'stop')
            e.stop_deadline = time.monotonic()-1
            e.tick()
            self.assertTrue(c.closed)
            self.assertFalse(e.active)
            e.close_files()

    def test_stop_waits_for_last_target_and_disconnect_cooldown(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'real', {'grasp_source': 'camera'})
            e.start(Settings(), output)
            e.tick()
            reply = c.status.pop('result')
            e.finish(False, 'stop')
            self.assertNotIn('exit_control', c.sent)
            c.status['result'] = reply
            e.tick()
            self.assertIn('exit_control', c.sent)
            e.close_files()
        c = Controller('/tmp/unused-sine-test.sock')
        c.close()
        with patch('socket.socket') as connect:
            c.tick()
            connect.assert_not_called()

    def test_stop_during_start_control_cancels_continuation(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            def delayed_move(point, label):
                c.pending = {'stage': 'start'}
            c.move = delayed_move
            e = Experiment(c, 'real', {'grasp_source': 'camera'})
            e.start(Settings(), output)
            self.assertEqual(c.phase, 'FOLLOWING')
            e.finish(False, 'stop while starting')
            self.assertTrue(c.closed)
            self.assertIsNone(c.pending)
            self.assertFalse(e.active)
            e.close_files()

    def test_slow_csv_does_not_block_acquisition_or_stop(self):
        entered, release = threading.Event(), threading.Event()
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'simulation', {'grasp_source': 'wheel_initial'})
            e.start(Settings(frequency=6.), output)
            def slow_write(row):
                entered.set()
                release.wait(2)
            e.log.write(slow_write, None)
            try:
                self.assertTrue(entered.wait(1))
                for _ in range(15):
                    c.refresh()
                    e.tick()
                    self.assertTrue(e.active, e.message)
                    time.sleep(.01)
                e.finish(False, 'stop while disk blocked')
                self.assertIn('exit_control', c.sent)
                self.assertTrue(e.saving)
                with self.assertRaises(ValueError):
                    e.start(Settings(), output)
            finally:
                release.set()
                e.close_files()
            self.assertFalse(e.saving)
            with (e.directory/'samples.csv').open() as file:
                self.assertEqual(len(list(csv.DictReader(file))), len(e.rows))
            self.assertNotIn('recording_error', json.loads((e.directory/'run.json').read_text()))

    def test_csv_failure_stops_and_preserves_error(self):
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'simulation', {'grasp_source': 'wheel_initial'})
            e.start(Settings(), output)
            e.tick()
            def fail(row):
                raise OSError('disk full')
            e.log.write(fail, None)
            deadline = time.monotonic()+1
            while e.active and time.monotonic() < deadline:
                c.refresh()
                e.tick()
                time.sleep(.005)
            e.close_files()
            self.assertFalse(e.active)
            self.assertIn('exit_control', c.sent)
            self.assertFalse(e.result['valid'])
            self.assertIn('disk full', json.loads((e.directory/'run.json').read_text())['recording_error'])

    def test_csv_queue_overflow_stops_instead_of_blocking(self):
        entered, release = threading.Event(), threading.Event()
        with tempfile.TemporaryDirectory() as output:
            c = FakeController()
            e = Experiment(c, 'simulation', {'grasp_source': 'wheel_initial'})
            e.start(Settings(), output)
            def slow_write(row):
                entered.set()
                release.wait(2)
            e.log.write(slow_write, None)
            try:
                self.assertTrue(entered.wait(1))
                e.log.queue.maxsize = 1
                e.log.write(lambda row: None, None)
                e.tick()  # The command record cannot be queued.
                self.assertFalse(e.active)
                self.assertIn('积压', e.message)
                self.assertIn('exit_control', c.sent)
            finally:
                release.set()
                e.close_files()

    def test_configuration_preserves_both_sources(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            (path/'system.yaml').write_text('robot: robot.yaml\n')
            for source in ('camera', 'wheel_initial'):
                text = f'grasp_wheel:\n  source: {source}\n'
                (path/'robot.yaml').write_text(text)
                self.assertEqual(configuration(path/'system.yaml')['grasp_source'], source)
                self.assertEqual((path/'robot.yaml').read_text(), text)


if __name__ == '__main__':
    unittest.main()
