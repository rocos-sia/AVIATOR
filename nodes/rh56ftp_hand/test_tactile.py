import importlib.util
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock, patch

from tactile import TactileReader, ZONES, summarize
from rh56ftp_node import Rh56FtpNode


class Tests(unittest.TestCase):
    def test_metrics_and_invalid_values(self):
        raw = {name: [0] * n for name, _, n in ZONES}
        raw['palm'][:20] = [500] * 20
        self.assertEqual(summarize(raw)['palm'], dict(points=112, active_points=20, sum=10000, peak=500))
        for invalid in (4096, -1, True, 1.5):
            raw['index'][0] = invalid
            with self.assertRaises(ValueError): summarize(raw)
        raw['index'] = [0] * 184
        with self.assertRaises(ValueError): summarize(raw)

    def test_little_finger_is_not_required_or_validated(self):
        raw = {name: [500] * n for name, _, n in ZONES}
        expected = summarize(raw)
        self.assertEqual(set(expected), {'palm', 'index', 'middle', 'ring'})
        for little in ([0] * 185, [500] * 185, [4096], None):
            raw['little'] = little
            self.assertEqual(summarize(raw), expected)

    def test_modbus_byte_offsets_and_no_stride(self):
        path = Path(__file__).parents[2] / 'third_party/RH56FTP/python/pendant/handlink.py'
        spec = importlib.util.spec_from_file_location('tactile_handlink_test', path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'pymodbus': Mock(), 'pymodbus.client': Mock()}):
            spec.loader.exec_module(module)
        link = module.HandLink(); calls = []
        def read(addr, count):
            if 3000 <= addr < 3370:
                raise TimeoutError('little finger unavailable')
            calls.append((addr, count)); return [addr + 2*i for i in range(count)]
        link._read = read
        data = link.read_grasp_touch()
        self.assertEqual(data['palm'], list(range(4900, 5124, 2)))
        self.assertEqual(data['index'], list(range(4110, 4480, 2)))
        self.assertIn((4360, 60), calls)
        self.assertEqual(set(data), {'palm', 'index', 'middle', 'ring'})
        self.assertEqual(len(calls), 7)
        self.assertIsNot(link.tactile_reader(), link)

    def test_failed_read_replaces_success_and_old_stamp_expires(self):
        link = Mock(); link.read_grasp_touch.return_value = {name: [500]*n for name, _, n in ZONES}
        reader = TactileReader({'left': link}); reader.poll('left', link)
        a = reader.state('left', time.monotonic_ns() // 1000)
        self.assertTrue(a['valid']); self.assertEqual(a['sequence'], 1)
        self.assertFalse(reader.state('left', a['sample_mono_us'] + 500000)['valid'])
        link.read_grasp_touch.side_effect = TimeoutError('test timeout')
        reader.poll('left', link)
        b = reader.state('left', time.monotonic_ns() // 1000)
        self.assertFalse(b['valid']); self.assertEqual(b['zones'], {}); self.assertEqual(b['sequence'], 2)
        link.close.assert_called_once()
        self.assertFalse(reader.state('right', 1)['valid'])

    def test_reader_threads_independent_and_read_only(self):
        class Link:
            def __init__(self, delay=0): self.reads = 0; self.delay = delay
            def connect(self): pass
            def close(self): pass
            def read_grasp_touch(self):
                self.reads += 1; time.sleep(self.delay)
                return {name: [0]*n for name, _, n in ZONES}
        left, right = Link(.35), Link()
        reader = TactileReader(dict(left=left, right=right)); reader.start()
        try:
            time.sleep(.65)
            self.assertGreaterEqual(right.reads, 3)
            self.assertLess(left.reads, right.reads)
        finally: reader.close()

    def test_published_tactile_validity_independent_of_drive_feedback(self):
        link = Mock()
        link.read_state.return_value = dict(angle=[500]*6, force=[0]*6, current=[0]*6,
                                           err=[0]*6, status=[0]*6, temp=[30]*6)
        link.read_grasp_touch.return_value = {name: [500]*n for name, _, n in ZONES}
        node = Rh56FtpNode(dict(left=link, right=link))
        node.read_states()
        node.tactile.poll('left', link)
        first = node.make_state()
        self.assertTrue(first['valid'])
        self.assertTrue(first['hands']['left']['tactile']['valid'])
        self.assertFalse(first['hands']['right']['tactile']['valid'])
        self.assertFalse(first['simulated'])
        self.assertFalse(first['hands']['left']['grasp_verified'])
        stamp = first['hands']['left']['tactile']['sample_mono_us']
        self.assertEqual(node.make_state()['hands']['left']['tactile']['sample_mono_us'], stamp)
        link.read_grasp_touch.side_effect = TimeoutError('test')
        node.tactile.poll('left', link)
        state = node.make_state()
        self.assertTrue(state['valid'])
        self.assertFalse(state['hands']['left']['tactile']['valid'])


if __name__ == '__main__': unittest.main()
