#!/usr/bin/env python3
"""Deployment invariants: archive safety, config preservation, fixed paths and recovery."""
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
from types import SimpleNamespace
import unittest
import yaml
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


remote = module('deploy_remote', ROOT / 'deploy/remote.py')
release = module('deploy_release', ROOT / 'scripts/aviator_release.py')
deploy = module('deploy_local', ROOT / 'deploy/deploy.py')
grasp_migration = module('deploy_grasp_migration', ROOT / 'deploy/migrate_grasp_config.py')
optical_migration = module('deploy_optical_migration', ROOT / 'deploy/migrate_photoelectric_config.py')
startup_migration = module('deploy_startup_migration', ROOT / 'deploy/migrate_startup_config.py')
config_merge = module('deploy_config_merge', ROOT / 'deploy/merge_config_defaults.py')


class ConfigDefaultsMergeTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.new = self.root / 'new'
        self.defaults = self.root / 'defaults'
        self.previous = self.root / 'previous'

    def write(self, root, name, text):
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        return path

    def test_nested_values_lists_null_and_zero_are_preserved(self):
        name = 'share/aviator/config/robot.yaml'
        field = {'impedance_switch_enabled': False, 'port': '/dev/field',
                 'rokae': {'joint_stiffness': [1, 2, 3], 'left': {'ip': '192.168.9.8'}},
                 'zero': 0, 'empty': '', 'null': None, 'empty_list': [],
                 'devices': [{'ip': 'field'}], 'local_only': {'value': 7}}
        defaults = {'impedance_switch_enabled': True, 'port': '/dev/default',
                    'rokae': {'joint_stiffness': [500] * 7,
                              'left': {'ip': 'default', 'timeout_ms': 100}},
                    'zero': 1, 'empty': 'default', 'null': {'enabled': True},
                    'empty_list': [1], 'devices': [{'ip': 'default', 'port': 123}],
                    'added_section': {'enabled': False, 'gain': 0}}
        self.write(self.new, name, yaml.safe_dump(field))
        self.write(self.defaults, name, yaml.safe_dump(defaults))
        report = config_merge.merge(self.new, self.defaults)
        expected = {**field, 'rokae': {**field['rokae'],
                     'left': {'ip': '192.168.9.8', 'timeout_ms': 100}},
                    'added_section': defaults['added_section']}
        self.assertEqual(yaml.safe_load((self.new / name).read_text()), expected)
        self.assertEqual(set(report['files'][0]['added_keys']),
                         {'rokae.left.timeout_ms', 'added_section'})
        before = (self.new / name).read_bytes()
        self.assertEqual(config_merge.merge(self.new, self.defaults)['files'], [])
        self.assertEqual((self.new / name).read_bytes(), before)

    def test_real_package_defaults_add_flag_without_changing_field_tuning(self):
        cfg = Path('share/aviator/config')
        shutil.copytree(ROOT / 'config', self.new / cfg)
        remote.preserve_configuration(self.new, self.defaults)
        robot = {'home_joints': [[.1] * 7, [.2] * 7],
                 'rokae': {'joint_stiffness': [40, 50, 60, 70, 80, 90, 100]},
                 'wheel_initial': {'displacement': -.085}}
        system = {'robot': 'field-robot.yaml', 'startup': {'auto_home': False},
                  'core_hand': {'startup_open_tolerance': 0},
                  'photoelectric_emergency': {'enabled': True, 'timeout_ms': 150}}
        self.write(self.previous, cfg / 'robot.yaml', yaml.safe_dump(robot))
        self.write(self.previous, cfg / 'system-rs422.yaml', yaml.safe_dump(system))
        custom = self.write(self.previous, cfg / 'site/field.yml', '# custom\nvalue: 23\n')
        remote.preserve_configuration(self.previous, self.new)
        originals = {p: p.read_bytes() for p in self.previous.rglob('*') if p.is_file()}
        config_merge.merge(self.new, self.defaults)
        actual = yaml.safe_load((self.new / cfg / 'robot.yaml').read_text())
        self.assertIs(actual['impedance_switch_enabled'], False)
        self.assertEqual(actual['home_joints'], robot['home_joints'])
        self.assertEqual(actual['rokae']['joint_stiffness'], robot['rokae']['joint_stiffness'])
        self.assertEqual(actual['wheel_initial']['displacement'], -.085)
        actual = yaml.safe_load((self.new / cfg / 'system-rs422.yaml').read_text())
        self.assertEqual(actual['robot'], 'field-robot.yaml')
        self.assertIs(actual['startup']['auto_home'], False)
        self.assertEqual(actual['core_hand']['startup_open_tolerance'], 0)
        self.assertEqual(actual['photoelectric_emergency']['timeout_ms'], 150)
        self.assertEqual((self.new / cfg / 'site/field.yml').read_bytes(), custom.read_bytes())
        self.assertEqual(originals, {p: p.read_bytes() for p in originals})

    def test_monitor_nested_yml_and_new_file(self):
        monitor = 'share/aviator/monitor/monitor.yaml'
        self.write(self.new, monitor, 'yoke_calibration: {pitch_zero_mm: 85, model: {pitch_offset_m: 0.1}}\n')
        self.write(self.defaults, monitor,
                   'yoke_calibration: {pitch_zero_mm: 0, model: {pitch_offset_m: 0.0, scale: 1}}\n')
        name = 'share/aviator/config/nested/settings.yml'
        self.write(self.new, name, 'local: yes\n')
        self.write(self.defaults, name, 'added: 20\n')
        newfile = 'share/aviator/config/new.yaml'
        text = '# New feature defaults\nenabled: false\n'
        self.write(self.defaults, newfile, text)
        ini = 'share/aviator/examples/xCoreSDK_RH56FTP_485/config.ini'
        self.write(self.new, ini, 'field serial settings')
        self.write(self.defaults, ini, 'packaged serial settings')
        config_merge.merge(self.new, self.defaults)
        actual = yaml.safe_load((self.new / monitor).read_text())['yoke_calibration']
        self.assertEqual(actual, {'pitch_zero_mm': 85, 'model': {'pitch_offset_m': .1, 'scale': 1}})
        self.assertEqual(yaml.safe_load((self.new / name).read_text()), {'local': True, 'added': 20})
        self.assertEqual((self.new / newfile).read_text(), text)
        self.assertEqual((self.new / ini).read_text(), 'field serial settings')

    def test_unchanged_file_is_byte_identical_and_empty_file_gains_defaults(self):
        text = '# Preserve this comment\nvalue: 12  # and formatting\n'
        self.write(self.new, 'config.yaml', text)
        self.write(self.defaults, 'config.yaml', 'value: 3\n')
        self.write(self.new, 'empty.yaml', '# No configured parameters\n')
        self.write(self.defaults, 'empty.yaml', 'value: false\n')
        config_merge.merge(self.new, self.defaults)
        self.assertEqual((self.new / 'config.yaml').read_text(), text)
        self.assertEqual(yaml.safe_load((self.new / 'empty.yaml').read_text()), {'value': False})

    def test_invalid_yaml_duplicate_keys_and_recursive_aliases_write_nothing(self):
        for bad in ('value: [', 'value: 1\nvalue: 2\n',
                    'settings: {value: 1, value: 2}', 'value: &loop {again: *loop}'):
            with self.subTest(bad=bad):
                self.write(self.new, 'a.yaml', 'value: 1\n')
                self.write(self.defaults, 'a.yaml', 'added: 3\n')
                self.write(self.new, 'z.yaml', bad)
                self.write(self.defaults, 'z.yaml', 'added: 2\n')
                with self.assertRaises(ValueError):
                    config_merge.merge(self.new, self.defaults)
                self.assertEqual((self.new / 'a.yaml').read_text(), 'value: 1\n')
                self.assertEqual((self.new / 'z.yaml').read_text(), bad)
                self.assertFalse((self.new / 'configuration-update.json').exists())

    def test_aliases_merge_independently_and_explicit_yaml_overrides_work(self):
        self.write(self.new, 'config.yaml',
                   'base: &base {value: 1}\nleft: *base\nright: {<<: *base, value: 2}\n')
        self.write(self.defaults, 'config.yaml',
                   'left: {added: 3}\nright: {added: 4}\n')
        config_merge.merge(self.new, self.defaults)
        self.assertEqual(yaml.safe_load((self.new / 'config.yaml').read_text()),
                         {'base': {'value': 1}, 'left': {'value': 1, 'added': 3},
                          'right': {'value': 2, 'added': 4}})


class StartupMigrationTest(unittest.TestCase):
    def test_defaults_and_explicit_override_are_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root / 'share/aviator/config'
            cfg.mkdir(parents=True)
            one, two = cfg / 'system.yaml', cfg / 'system-rs422.yaml'
            one.write_text('robot: tuned.yaml\ncore_hand: {enabled: true, open_tolerance: 1.0}\n')
            two.write_text('startup: {auto_home: false}\ncore_hand: {enabled: false, startup_open_tolerance: 0.02}\n')
            startup_migration.migrate(root)
            a, b = yaml.safe_load(one.read_text()), yaml.safe_load(two.read_text())
            self.assertTrue(a['startup']['auto_home'])
            self.assertEqual(a['core_hand']['startup_open_tolerance'], .5)
            self.assertEqual(a['core_hand']['open_tolerance'], 1.0)
            self.assertEqual(a['robot'], 'tuned.yaml')
            self.assertFalse(b['startup']['auto_home'])
            self.assertFalse(b['core_hand']['enabled'])
            self.assertEqual(b['core_hand']['startup_open_tolerance'], .02)
            before = [p.read_bytes() for p in (one, two)]
            startup_migration.migrate(root)
            self.assertEqual(before, [p.read_bytes() for p in (one, two)])

    def test_inclusive_bounds_and_existing_tolerance_are_preserved(self):
        for tolerance in (0, .03, .5, 1.0):
            with self.subTest(tolerance=tolerance), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                path = root / 'share/aviator/config/system.yaml'
                path.parent.mkdir(parents=True)
                path.write_text(yaml.safe_dump({'core_hand': {'startup_open_tolerance': tolerance}}))
                startup_migration.migrate(root)
                self.assertEqual(yaml.safe_load(path.read_text())['core_hand']['startup_open_tolerance'], tolerance)

    def test_invalid_second_profile_does_not_partially_write(self):
        for bad in ('startup: {auto_home: invalid}', 'core_hand: {startup_open_tolerance: 1.01}',
                    'core_hand: {startup_open_tolerance: -0.01}', 'core_hand: {startup_open_tolerance: true}',
                    'startup: {auto_hmoe: true}', 'core_hand: {startup_open_tolerance: .nan}',
                    'core_hand: {startup_open_tolerance: .inf}'):
            with self.subTest(bad=bad), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                cfg = root / 'share/aviator/config'
                cfg.mkdir(parents=True)
                first = cfg / 'system.yaml'
                first.write_text('core_hand: {enabled: true}\n')
                (cfg / 'system-rs422.yaml').write_text(bad)
                with self.assertRaises(ValueError):
                    startup_migration.migrate(root)
                self.assertEqual(first.read_text(), 'core_hand: {enabled: true}\n')


class PhotoelectricMigrationTest(unittest.TestCase):
    def test_preserved_legacy_profiles_are_updated_and_idempotent(self):
        with tempfile.TemporaryDirectory() as tmp:
            previous, new = Path(tmp) / 'previous', Path(tmp) / 'new'
            for root, timeout in ((previous, 150), (new, 500)):
                cfg = root / 'share/aviator/config'
                cfg.mkdir(parents=True)
                for name in ('system.yaml', 'system-rs422.yaml'):
                    (cfg / name).write_text(yaml.safe_dump(dict(robot='field-robot.yaml',
                        photoelectric_emergency=dict(enabled=True, channel='X1',
                            publisher_id='field-optical', timeout_ms=timeout))))
                (cfg / 'photoelectric.yaml').write_text('serial: {device: /dev/field-optical}\n')
            remote.preserve_configuration(previous, new)
            optical_migration.migrate(new)
            cfg = new / 'share/aviator/config'
            for name in ('system.yaml', 'system-rs422.yaml'):
                data = yaml.safe_load((cfg / name).read_text())
                self.assertEqual(data['photoelectric_emergency']['timeout_ms'], 500)
                self.assertEqual(data['photoelectric_emergency']['publisher_id'], 'field-optical')
                self.assertEqual(data['robot'], 'field-robot.yaml')
                self.assertEqual(yaml.safe_load((previous / 'share/aviator/config' / name).read_text())
                                 ['photoelectric_emergency']['timeout_ms'], 150)
            self.assertEqual((cfg / 'photoelectric.yaml').read_text(),
                             'serial: {device: /dev/field-optical}\n')
            before = {p: p.read_bytes() for p in cfg.iterdir()}
            optical_migration.migrate(new)
            self.assertEqual(before, {p: p.read_bytes() for p in cfg.iterdir()})

    def test_missing_default_custom_timeout_and_disabled_settings(self):
        for section, expected in (({'enabled': True}, 500),
                                  ({'enabled': True, 'timeout_ms': 800}, 800),
                                  ({'enabled': False, 'timeout_ms': 150}, 150),
                                  (None, None)):
            with self.subTest(section=section), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                cfg = root / 'share/aviator/config/system.yaml'
                cfg.parent.mkdir(parents=True)
                cfg.write_text(yaml.safe_dump({'photoelectric_emergency': section} if section else {}))
                optical_migration.migrate(root)
                data = yaml.safe_load(cfg.read_text())
                self.assertEqual(data.get('photoelectric_emergency', {}).get('timeout_ms'), expected)

    def test_invalid_second_profile_does_not_partially_migrate(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root / 'share/aviator/config'
            cfg.mkdir(parents=True)
            (cfg / 'system.yaml').write_text('photoelectric_emergency: {enabled: true, timeout_ms: 150}\n')
            (cfg / 'system-rs422.yaml').write_text('photoelectric_emergency: {enabled: true, timeout_ms: false}\n')
            before = {p: p.read_bytes() for p in cfg.iterdir()}
            with self.assertRaisesRegex(ValueError, 'invalid photoelectric'):
                optical_migration.migrate(root)
            self.assertEqual(before, {p: p.read_bytes() for p in cfg.iterdir()})


class GraspConfigMigrationTest(unittest.TestCase):
    def test_zero_finger_count_survives_upgrade(self):
        with tempfile.TemporaryDirectory() as tmp:
            previous, root = Path(tmp) / 'previous', Path(tmp) / 'new'
            for directory in (previous, root):
                cfg = directory / 'share/aviator/config'
                cfg.mkdir(parents=True)
                (cfg / 'inspire_hand.yaml').write_text((ROOT / 'config/inspire_hand.yaml').read_text())
            old_hand = previous / 'share/aviator/config/inspire_hand.yaml'
            data = yaml.safe_load(old_hand.read_text())
            data['grasp_verification']['finger_count'] = 0
            old_hand.write_text(yaml.safe_dump(data))
            grasp_migration.migrate(root, previous)
            settings = yaml.safe_load((root / 'share/aviator/config/inspire_hand.yaml').read_text())
            self.assertEqual(settings['grasp_verification']['finger_count'], 0)

    def test_zero_palm_thresholds_are_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root / 'share/aviator/config'
            cfg.mkdir(parents=True)
            (cfg / 'inspire_hand.yaml').write_text(
                'grasp_verification: {palm_points: 0, palm_sum: 0, palm_peak: 0}\n')
            (cfg / 'system.yaml').write_text('core_hand: {grasp_verification: {palm_points: 20}}\n')
            grasp_migration.migrate(root)
            settings = yaml.safe_load((cfg / 'inspire_hand.yaml').read_text())['grasp_verification']
            for key in ('palm_points', 'palm_sum', 'palm_peak'):
                self.assertEqual(settings[key], 0)
            self.assertEqual(settings['finger_count'], 2)

    def test_preserves_field_values_completes_config_and_is_idempotent(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root / 'share/aviator/config'
            cfg.mkdir(parents=True)
            hand = cfg / 'inspire_hand.yaml'
            hand.write_text('# field CAN settings\nhand: {left_id: 7}\n')
            for name in ('system.yaml', 'system-rs422.yaml'):
                (cfg / name).write_text('robot: field-robot.yaml\ncore_hand:\n  enabled: true\n'
                                       '  close: {left: [0.5,0,0,0,0,0]}\n'
                                       '  grasp_verification: {palm_points: 13, palm_sum: 4321}\n')
            grasp_migration.migrate(root)
            data = yaml.safe_load(hand.read_text())
            self.assertEqual(data['hand']['left_id'], 7)
            self.assertTrue(hand.read_text().startswith('# field CAN settings'))
            self.assertEqual(data['grasp_verification'],
                             {**grasp_migration.DEFAULTS, 'palm_points': 13, 'palm_sum': 4321})
            for name in ('system.yaml', 'system-rs422.yaml'):
                system = yaml.safe_load((cfg / name).read_text())
                self.assertEqual(system['robot'], 'field-robot.yaml')
                self.assertEqual(system['core_hand']['grasp_verification_config'], 'inspire_hand.yaml')
                self.assertNotIn('grasp_verification', system['core_hand'])
                self.assertEqual(system['core_hand']['close']['left'], [.5,0,0,0,0,0])
            before = {p: p.read_bytes() for p in cfg.iterdir()}
            grasp_migration.migrate(root)
            self.assertEqual(before, {p: p.read_bytes() for p in cfg.iterdir()})

    def test_external_values_win_and_legacy_conflicts_do_not_partially_write(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root / 'share/aviator/config'
            cfg.mkdir(parents=True)
            hand = cfg / 'inspire_hand.yaml'
            hand.write_text('hand: {}\n')
            for name, points in (('system.yaml', 13), ('system-rs422.yaml', 18)):
                (cfg / name).write_text(f'core_hand: {{grasp_verification: {{palm_points: {points}}}}}\n')
            before = {p: p.read_bytes() for p in cfg.iterdir()}
            with self.assertRaisesRegex(ValueError, 'Conflicting legacy'):
                grasp_migration.migrate(root)
            self.assertEqual(before, {p: p.read_bytes() for p in cfg.iterdir()})
            hand.write_text('grasp_verification: {palm_points: 16}\n')
            grasp_migration.migrate(root)
            self.assertEqual(yaml.safe_load(hand.read_text())['grasp_verification']['palm_points'], 16)

    def test_newly_shipped_hand_file_does_not_override_legacy_tuning(self):
        with tempfile.TemporaryDirectory() as tmp:
            previous, new = Path(tmp) / 'previous', Path(tmp) / 'new'
            cfg = new / 'share/aviator/config'
            cfg.mkdir(parents=True)
            (cfg / 'inspire_hand.yaml').write_text((ROOT / 'config/inspire_hand.yaml').read_text())
            (cfg / 'system.yaml').write_text('core_hand: {grasp_verification: {palm_sum: 6000}}\n')
            grasp_migration.migrate(new, previous)
            settings = yaml.safe_load((cfg / 'inspire_hand.yaml').read_text())['grasp_verification']
            self.assertEqual(settings['palm_sum'], 6000)
            shipped = yaml.safe_load((ROOT / 'config/inspire_hand.yaml').read_text())['grasp_verification']
            self.assertEqual(shipped, grasp_migration.DEFAULTS)


class PythonWheelCacheTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.cache = Path(self.temp.name)

    def test_complete_cache_never_contacts_index(self):
        (self.cache / 'cached.whl').touch()
        with mock.patch.object(deploy, 'run') as run:
            deploy.prepare_python_wheels(self.cache)
        run.assert_called_once()
        self.assertIn('--no-index', run.call_args.args[0])
        self.assertIn('--find-links', run.call_args.args[0])

    def test_incomplete_cache_falls_back_to_index_with_local_wheels(self):
        (self.cache / 'cached.whl').touch()
        with mock.patch.object(deploy, 'run', side_effect=[
                subprocess.CalledProcessError(1, ['pip']), None]) as run:
            deploy.prepare_python_wheels(self.cache)
        self.assertEqual(run.call_count, 2)
        self.assertIn('--no-index', run.call_args_list[0].args[0])
        online = run.call_args_list[1].args[0]
        self.assertNotIn('--no-index', online)
        self.assertEqual(online[online.index('--find-links') + 1], self.cache)

    def test_empty_cache_downloads_directly(self):
        with mock.patch.object(deploy, 'run') as run:
            deploy.prepare_python_wheels(self.cache)
        run.assert_called_once()
        self.assertNotIn('--no-index', run.call_args.args[0])

    def test_download_failure_explains_index_override(self):
        with mock.patch.object(deploy, 'run', side_effect=subprocess.CalledProcessError(1, ['pip'])):
            with self.assertRaisesRegex(RuntimeError, 'PIP_INDEX_URL='):
                deploy.prepare_python_wheels(self.cache)


class DeploymentTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.releases = self.root / 'releases'
        self.releases.mkdir()
        self.prefix = self.root / 'aviator'
        for key, value in [('PREFIX', self.prefix), ('RELEASES', self.releases), ('DATA', self.root / 'data'), ('WORK', self.root / '.aviator-install')]:
            patch = mock.patch.object(remote, key, value)
            patch.start()
            self.addCleanup(patch.stop)

    def archive(self, entries):
        path = self.root / 'test.tar.gz'
        with tarfile.open(path, 'w:gz') as tar:
            for name, kind, value in entries:
                entry = tarfile.TarInfo(name)
                entry.type = kind
                if kind == tarfile.REGTYPE:
                    entry.size = len(value)
                    tar.addfile(entry, io.BytesIO(value))
                else:
                    entry.linkname = value
                    tar.addfile(entry)
        return path

    def process(self, pid, exe, argv):
        proc = self.root / str(pid)
        proc.mkdir()
        (proc / 'exe').symlink_to(exe)
        (proc / 'cmdline').write_bytes(b'\0'.join(str(arg).encode() for arg in argv) + b'\0')
        return proc

    def test_editor_workspace_does_not_block_but_its_runtime_child_does(self):
        workspace = self.prefix / 'share/aviator'
        workspace.mkdir(parents=True)
        editor = self.process(999991, '/usr/share/code/code', ['code', workspace])
        with mock.patch.object(Path, 'iterdir', return_value=iter([editor])):
            remote.ensure_idle()
        binary = str(self.prefix / 'bin/manipulator')
        child = self.process(999992, binary, [binary])
        with mock.patch.object(Path, 'iterdir', return_value=iter([editor, child])):
            with self.assertRaisesRegex(RuntimeError, '999992'):
                remote.ensure_idle()

    def test_scripts_and_python_directory_entrypoints_still_block(self):
        workspace = self.prefix / 'share/aviator'
        workspace.mkdir(parents=True)
        for index, args in enumerate([
            ['python3', workspace],
            ['bash', workspace / 'scripts/start_aviator.sh'],
            ['python3', workspace / 'nodes/camera/main.py'],
        ]):
            proc = self.process(999993 + index, '/usr/bin/' + args[0], args)
            with mock.patch.object(Path, 'iterdir', return_value=iter([proc])):
                with self.assertRaisesRegex(RuntimeError, 'still running'):
                    remote.ensure_idle()

    def test_electron_merged_process_title_with_workspace_spaces(self):
        workspace = self.prefix / 'share/aviator workspace'
        workspace.mkdir(parents=True)
        exe = '/usr/share/code/code'
        proc = self.process(999997, exe, [exe + ' ' + str(workspace)])
        with mock.patch.object(Path, 'iterdir', return_value=iter([proc])):
            remote.ensure_idle()

    def test_deployed_binary_named_code_is_not_exempt(self):
        workspace = self.prefix / 'share/aviator'
        workspace.mkdir(parents=True)
        binary = str(self.prefix / 'bin/code')
        proc = self.process(999996, binary, [binary, workspace])
        with mock.patch.object(Path, 'iterdir', return_value=iter([proc])):
            with self.assertRaisesRegex(RuntimeError, 'still running'):
                remote.ensure_idle()

    def test_archive_traversal_and_link_parent_rejected(self):
        for entries in [
            [('aviator/../../escape', tarfile.REGTYPE, b'bad')],
            [('/etc/escape', tarfile.REGTYPE, b'bad')],
            [('aviator/link', tarfile.SYMTYPE, '/etc')],
            [('aviator/link', tarfile.SYMTYPE, 'inside'), ('aviator/link/file', tarfile.REGTYPE, b'bad')],
        ]:
            with self.subTest(entries=entries), self.assertRaises(ValueError):
                remote.safe_extract(self.archive(entries), self.root / 'unpacked')
        self.assertFalse((self.root.parent / 'escape').exists())

    def test_internal_library_symlink_preserved(self):
        archive = self.archive([('aviator/lib/libx.so.1', tarfile.REGTYPE, b'library'),
                                ('aviator/lib/libx.so', tarfile.SYMTYPE, 'libx.so.1')])
        remote.safe_extract(archive, self.root / 'unpacked')
        self.assertEqual((self.root / 'unpacked/aviator/lib/libx.so').read_bytes(), b'library')

    def test_sdk_and_node_logs_live_outside_installation(self):
        (self.root / 'share/aviator').mkdir(parents=True)
        logs = remote.DATA / 'logs'
        logs.mkdir(parents=True)
        (logs / 'old.log').write_text('keep previous run')
        remote.setup_log_storage(self.root, SimpleNamespace(pw_uid=os.getuid(), pw_gid=os.getgid()))
        for working in (self.root, self.root / 'share/aviator'):
            self.assertEqual((working / 'logs').resolve(), logs)
            self.assertEqual((working / '_rokae_log_').resolve(), logs / '_rokae_log_')
            (working / '_rokae_log_/sdk.log').write_text('SDK diagnostic')
        self.assertEqual((logs / 'old.log').read_text(), 'keep previous run')
        self.assertEqual((logs / '_rokae_log_/sdk.log').read_text(), 'SDK diagnostic')

    def test_upgrade_preserves_old_internal_sdk_logs(self):
        previous = self.root / 'old'
        sdk = previous / 'share/aviator/_rokae_log_'
        sdk.mkdir(parents=True)
        (sdk / 'old.log').write_text('old SDK diagnostics')
        logs = remote.DATA / 'logs'
        logs.mkdir(parents=True)
        (logs / 'retained.log').write_text('external data')
        (previous / 'logs').symlink_to(logs)
        remote.preserve_legacy_logs(previous, SimpleNamespace(pw_uid=os.getuid(), pw_gid=os.getgid()))
        copies = list(logs.glob('previous-install-*/share/aviator/_rokae_log_/old.log'))
        self.assertEqual(len(copies), 1)
        self.assertEqual(copies[0].read_text(), 'old SDK diagnostics')
        self.assertEqual((logs / 'retained.log').read_text(), 'external data')
        self.assertFalse((copies[0].parents[3] / 'logs').exists())

    def test_old_and_new_manifests_request_concrete_python_venv(self):
        resource = self.root / 'share/aviator/deploy'
        resource.mkdir(parents=True)
        for package in ('python3-venv', 'python3-venv:amd64', 'python3.10-venv'):
            with self.subTest(package=package):
                (resource / 'manifest.json').write_text(json.dumps({
                    'ubuntu': '22.04', 'architecture': 'x86_64',
                    'apt_packages': [package, 'python3-tk']}))
                # Stop before environment setup or any system mutation.
                with mock.patch.object(remote, 'run') as run, \
                        mock.patch.object(remote.shutil, 'which', return_value=None), \
                        mock.patch.object(remote, 'prepare_python', side_effect=RuntimeError('stop after apt')):
                    with self.assertRaisesRegex(RuntimeError, 'stop after apt'):
                        remote.setup_dependencies(self.root, SimpleNamespace())
                run.assert_any_call(['apt-get', '-o', 'DPkg::Lock::Timeout=300', 'install', '-y', '--no-remove',
                                     '--no-install-recommends', 'python3-tk', 'python3.10-venv'])
                run.assert_any_call(['apt-get', '-o', 'DPkg::Lock::Timeout=300', 'install', '-y', '--no-remove',
                                     resource / 'google-chrome-stable_current_amd64.deb'])

    def test_venv_uses_python_310_and_offline_wheels(self):
        with mock.patch.object(remote.os, 'chown'), mock.patch.object(remote, 'user_run') as run:
            account = SimpleNamespace(pw_uid=1000, pw_gid=1000)
            remote.prepare_python(self.root, account)
        self.assertEqual(run.call_args_list[0].args[1],
                         ['/usr/bin/python3.10', '-m', 'venv', self.root / 'cache/python'])
        self.assertIn('--no-index', run.call_args_list[1].args[1])

    def make_release(self, name, config):
        path = self.releases / name
        scripts = path / 'share/aviator/scripts'
        scripts.mkdir(parents=True)
        shutil.copy2(ROOT / 'scripts/aviator_release.py', scripts)
        directory = path / 'share/aviator/config'
        directory.mkdir()
        (directory / 'system.yaml').write_text(config)
        (path / 'deployment.json').write_text(json.dumps({'format': 1, 'user': 'operator', 'previous': None}))
        (path / 'release-version.json').write_text(json.dumps({
            'product': 'AVIATOR', 'version': '1.0.0', 'version_u16': 256,
            'release_profile': 'hardware', 'checksum_scope': release.scope()}))
        release.seal(path)
        return path

    def transaction(self):
        remote.WORK.mkdir()
        record = {'format': 1, 'id': 'a' * 32, 'phase': 'preparing'}
        remote.write_transaction(record)
        new = self.make_release('incoming', 'new-config')
        (new / 'deployment.json').write_text(json.dumps({
            'format': 2, 'layout': 'fixed-directory', 'user': 'operator',
            'transaction': record['id']}))
        release.seal(new)
        stage = remote.WORK / 'aviator'
        new.rename(stage)
        return stage, record

    def make_current(self, legacy=False):
        old = self.make_release('old', 'field-config')
        (old / 'obsolete-file').write_text('remove on update')
        if legacy:
            self.prefix.symlink_to(old)
        else:
            old.rename(self.prefix)
        return old if legacy else self.prefix

    def replace(self, stage, record, failure=None):
        with mock.patch.object(remote, 'prepare_python') as prepare, \
                mock.patch.object(remote, 'check_runtime', side_effect=failure), \
                mock.patch.object(remote, 'desktop_entries'), mock.patch.object(remote, 'ensure_idle'):
            remote.replace_installation(stage, SimpleNamespace(), record)
            prepare.assert_called_once_with(self.prefix, mock.ANY)

    def test_full_replacement_removes_old_files_and_preserves_config(self):
        self.make_current()
        stage, record = self.transaction()
        remote.preserve_configuration(remote.current_release(), stage)
        release.seal(stage)
        self.replace(stage, record)
        remote.recover_transaction()
        self.assertFalse(self.prefix.is_symlink())
        self.assertEqual((self.prefix / 'share/aviator/config/system.yaml').read_text(), 'field-config')
        self.assertFalse((self.prefix / 'obsolete-file').exists())
        self.assertFalse(remote.WORK.exists())
        self.assertTrue(release.verify(self.prefix)['verified'])

    def test_install_preserves_all_config_paths_and_adds_new_files(self):
        old = self.make_current(legacy=True)
        # Field edits deliberately make the old checksum manifest stale.
        edits = {'share/aviator/config/system.yaml': 'field edit after sealing',
                 'share/aviator/config/site/custom.yaml': 'field-only setting',
                 remote.CONFIG_PATHS[1]: 'field monitor',
                 remote.CONFIG_PATHS[2]: 'field serial port'}
        for name, value in edits.items():
            path = old / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(value)
        package = self.make_release('package', 'local defaults')
        for name in (*remote.CONFIG_PATHS[1:], 'share/aviator/config/new-feature.yaml'):
            path = package / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('new default')
        release.seal(package)
        archive = self.root / 'runtime.tar.gz'
        with tarfile.open(archive, 'w:gz') as tar:
            tar.add(package, arcname='aviator')
        account = SimpleNamespace(pw_uid=1000)
        with mock.patch.object(remote.pwd, 'getpwnam', return_value=account), \
                mock.patch.object(remote, 'setup_dependencies'), \
                mock.patch.object(remote, 'prepare_python'), \
                mock.patch.object(remote, 'check_runtime') as check, \
                mock.patch.object(remote, 'desktop_entries'), mock.patch.object(remote, 'ensure_idle'):
            remote.install(SimpleNamespace(archive=archive, sha256=remote.digest(archive), user='operator'))
            self.assertEqual(check.call_count, 2)
        for name, value in edits.items():
            self.assertEqual((self.prefix / name).read_text(), value)
        self.assertEqual((self.prefix / 'share/aviator/config/new-feature.yaml').read_text(), 'new default')
        self.assertFalse((self.prefix / 'obsolete-file').exists())
        self.assertFalse(self.prefix.is_symlink())
        self.assertFalse(old.exists())
        self.assertFalse(remote.WORK.exists())
        self.assertTrue(release.verify(self.prefix)['verified'])

    def test_install_merges_defaults_before_check_and_does_not_run_value_migrations(self):
        old = self.make_current()
        name = 'share/aviator/config/system.yaml'
        field = {'startup': {'auto_home': False},
                 'photoelectric_emergency': {'enabled': True, 'timeout_ms': 150},
                 'robot': 'field.yaml'}
        (old / name).write_text(yaml.safe_dump(field))
        package = self.make_release('package', yaml.safe_dump({
            'startup': {'auto_home': True},
            'photoelectric_emergency': {'enabled': True, 'timeout_ms': 500, 'channel': 'X1'},
            'robot': 'robot.yaml', 'added': 12}))
        directory = package / 'share/aviator/deploy'
        directory.mkdir()
        shutil.copy2(ROOT / 'deploy/merge_config_defaults.py', directory)
        for script in ('migrate_icd1120.py', 'migrate_grasp_config.py',
                       'migrate_photoelectric_config.py', 'migrate_startup_config.py'):
            (directory / script).write_text('raise RuntimeError("must not run")\n')
        release.seal(package)
        archive = self.root / 'runtime.tar.gz'
        with tarfile.open(archive, 'w:gz') as tar:
            tar.add(package, arcname='aviator')
        expected = {**field, 'added': 12,
                    'photoelectric_emergency': {**field['photoelectric_emergency'], 'channel': 'X1'}}

        def run_merge(account, command):
            self.assertEqual(Path(command[1]).name, 'merge_config_defaults.py')
            config_merge.merge(command[2], command[3], command[4])

        def check_config(root, account):
            self.assertEqual(yaml.safe_load((root / name).read_text()), expected)

        with mock.patch.object(remote.pwd, 'getpwnam', return_value=SimpleNamespace(pw_uid=1000)), \
                mock.patch.object(remote, 'setup_dependencies') as setup, \
                mock.patch.object(remote, 'prepare_python'), \
                mock.patch.object(remote, 'user_run', side_effect=run_merge) as execute, \
                mock.patch.object(remote, 'check_runtime', side_effect=check_config) as check, \
                mock.patch.object(remote, 'desktop_entries'), mock.patch.object(remote, 'ensure_idle'):
            remote.install(SimpleNamespace(archive=archive, sha256=remote.digest(archive),
                                           user='operator', offline=True))
            self.assertEqual(execute.call_count, 1)
            self.assertEqual(check.call_count, 2)
            self.assertTrue(setup.call_args.kwargs['skip_apt'])
        record = json.loads((self.prefix / 'deployment.json').read_text())
        self.assertEqual(record['configuration_policy'], 'preserve-existing-add-missing')
        additions = json.loads((self.prefix / 'configuration-update.json').read_text())
        self.assertEqual(set(additions['files'][0]['added_keys']), {'added', 'photoelectric_emergency.channel'})
        self.assertTrue(release.verify(self.prefix)['verified'])
        self.assertFalse(remote.WORK.exists())

    def test_invalid_preserved_yaml_aborts_install_without_changing_current_files(self):
        old = self.make_current()
        name = 'share/aviator/config/system.yaml'
        invalid = 'enabled: false\nenabled: true\n'
        (old / name).write_text(invalid)
        before = {p.relative_to(old): p.read_bytes() for p in old.rglob('*') if p.is_file()}
        package = self.make_release('package', 'enabled: true\nadded: 2\n')
        directory = package / 'share/aviator/deploy'
        directory.mkdir()
        shutil.copy2(ROOT / 'deploy/merge_config_defaults.py', directory)
        release.seal(package)
        archive = self.root / 'runtime.tar.gz'
        with tarfile.open(archive, 'w:gz') as tar:
            tar.add(package, arcname='aviator')
        with mock.patch.object(remote.pwd, 'getpwnam', return_value=SimpleNamespace(pw_uid=1000)), \
                mock.patch.object(remote, 'setup_dependencies'), \
                mock.patch.object(remote, 'user_run',
                    side_effect=lambda account, command: config_merge.merge(command[2], command[3], command[4])), \
                mock.patch.object(remote, 'check_runtime') as check:
            with self.assertRaisesRegex(ValueError, 'Duplicate YAML key'):
                remote.install(SimpleNamespace(archive=archive, sha256=remote.digest(archive),
                                               user='operator', offline=True))
            check.assert_not_called()
        self.assertEqual(before, {p.relative_to(self.prefix): p.read_bytes()
                                 for p in self.prefix.rglob('*') if p.is_file()})
        self.assertFalse(remote.WORK.exists())

    def test_first_install_keeps_packaged_defaults(self):
        stage, _ = self.transaction()
        remote.preserve_configuration(None, stage)
        self.assertEqual((stage / 'share/aviator/config/system.yaml').read_text(), 'new-config')
        self.assertTrue(release.verify(stage)['verified'])

    def test_config_symlinks_rejected_without_modifying_old_installation(self):
        old = self.make_current()
        stage, _ = self.transaction()
        outside = self.root / 'outside.yaml'
        outside.write_text('untouched')
        for root in (old, stage):
            with self.subTest(root=root):
                link = root / 'share/aviator/config/link.yaml'
                link.symlink_to(outside)
                with self.assertRaisesRegex(RuntimeError, 'symlink'):
                    remote.preserve_configuration(old, stage)
                link.unlink()
                self.assertEqual(outside.read_text(), 'untouched')
                self.assertEqual((old / 'share/aviator/config/system.yaml').read_text(), 'field-config')

    def test_config_type_conflict_retains_original(self):
        old = self.make_current()
        stage, _ = self.transaction()
        target = stage / 'share/aviator/config/system.yaml'
        target.unlink()
        target.mkdir()
        with self.assertRaisesRegex(RuntimeError, 'conflict'):
            remote.preserve_configuration(old, stage)
        remote.recover_transaction()
        self.assertEqual((old / 'share/aviator/config/system.yaml').read_text(), 'field-config')

    def test_failed_final_check_restores_old_directory_and_config(self):
        self.make_current()
        stage, record = self.transaction()
        with self.assertRaises(RuntimeError):
            self.replace(stage, record, RuntimeError('Python import failed'))
        remote.recover_transaction()
        self.assertFalse(self.prefix.is_symlink())
        self.assertEqual((self.prefix / 'share/aviator/config/system.yaml').read_text(), 'field-config')
        self.assertTrue((self.prefix / 'obsolete-file').exists())
        self.assertFalse(remote.WORK.exists())

    def test_initial_install_failure_leaves_no_partial_installation(self):
        stage, record = self.transaction()
        with self.assertRaises(RuntimeError):
            self.replace(stage, record, RuntimeError('Missing library'))
        remote.recover_transaction()
        self.assertFalse(self.prefix.exists())
        self.assertFalse(remote.WORK.exists())

    def test_legacy_link_migrated_and_all_managed_versions_removed(self):
        self.make_current(legacy=True)
        self.make_release('older', 'older-config')
        logs = remote.DATA / 'logs'
        logs.mkdir(parents=True)
        (logs / 'recording.mcap').write_text('user recording')
        stage, record = self.transaction()
        self.replace(stage, record)
        remote.recover_transaction()
        self.assertFalse(self.prefix.is_symlink())
        self.assertFalse(self.releases.exists())
        self.assertEqual((logs / 'recording.mcap').read_text(), 'user recording')

    def test_failed_migration_restores_legacy_link_and_keeps_versions(self):
        old = self.make_current(legacy=True)
        stage, record = self.transaction()
        with self.assertRaises(RuntimeError):
            self.replace(stage, record, RuntimeError('final check'))
        remote.recover_transaction()
        self.assertTrue(self.prefix.is_symlink())
        self.assertEqual(self.prefix.resolve(), old)
        self.assertTrue(old.exists())

    def test_interruption_after_moving_old_directory_is_recovered(self):
        self.make_current()
        stage, record = self.transaction()
        record['phase'] = 'replacing'
        remote.write_transaction(record)
        self.prefix.rename(remote.WORK / 'previous')
        remote.recover_transaction()
        self.assertEqual((self.prefix / 'share/aviator/config/system.yaml').read_text(), 'field-config')
        self.assertFalse(remote.WORK.exists())

    def test_preparation_failure_does_not_touch_old_directory(self):
        self.make_current()
        self.transaction()
        remote.recover_transaction()
        self.assertEqual((self.prefix / 'share/aviator/config/system.yaml').read_text(), 'field-config')

    def test_unrelated_files_in_legacy_store_are_retained(self):
        self.make_current(legacy=True)
        (self.releases / 'unrelated').mkdir()
        (self.releases / 'notes.txt').write_text('keep')
        stage, record = self.transaction()
        self.replace(stage, record)
        remote.recover_transaction()
        self.assertEqual((self.releases / 'notes.txt').read_text(), 'keep')
        self.assertTrue((self.releases / 'unrelated').is_dir())
        self.assertFalse((self.releases / 'old').exists())

    def test_unmanaged_directory_never_replaced(self):
        self.prefix.mkdir()
        (self.prefix / 'precious').write_text('keep')
        with self.assertRaises(RuntimeError):
            remote.current_release()
        self.assertEqual((self.prefix / 'precious').read_text(), 'keep')

    def test_interruption_after_new_directory_arrives_restores_old(self):
        self.make_current()
        stage, record = self.transaction()
        record['phase'] = 'replacing'
        remote.write_transaction(record)
        self.prefix.rename(remote.WORK / 'previous')
        stage.rename(self.prefix)
        remote.recover_transaction()
        self.assertEqual((self.prefix / 'share/aviator/config/system.yaml').read_text(), 'field-config')
        self.assertFalse(remote.WORK.exists())

    def test_failed_directory_move_restores_backup(self):
        self.make_current()
        stage, record = self.transaction()
        replace = remote.os.replace
        def fail_new(source, target):
            if source == stage:
                raise OSError('rename failed')
            return replace(source, target)
        with mock.patch.object(remote.os, 'replace', side_effect=fail_new):
            with self.assertRaises(OSError):
                self.replace(stage, record)
        remote.recover_transaction()
        self.assertEqual((self.prefix / 'share/aviator/config/system.yaml').read_text(), 'field-config')

    def test_fixed_directory_is_recognized_for_next_update(self):
        self.make_current()
        self.assertEqual(remote.current_release(), self.prefix)


class Icd1120MigrationTest(unittest.TestCase):
    def test_field_settings_and_idempotence(self):
        migration = module('icd1120_migration', ROOT / 'deploy/migrate_icd1120.py')
        old = {'keyboard': {'roll_speed': .5, 'pitch_speed': 2, 'pitch_limit': .5},
               'rs422': {'profile': 'aviator-bench-v1', 'channel_a': '/dev/field-a', 'switch_max_step': 100},
               'wheel_initial': {'angle': .1, 'displacement': -.085}, 'invert_pitch': True}
        new = migration.migrate(old)
        self.assertEqual(new['keyboard'], dict(roll_speed_deg_s=25, pitch_speed_mm_s=150,
                                              roll_limit_deg=50, pitch_min_mm=-40, pitch_max_mm=35))
        self.assertEqual(new['rs422']['channel_a'], '/dev/field-a')
        self.assertEqual(new['rs422']['switch_max_roll_deg'], 5)
        self.assertEqual(new['rs422']['switch_max_pitch_mm'], 7.5)
        self.assertEqual(new['wheel_initial'], dict(angle=.1, displacement=-.080))
        self.assertTrue(new['invert_pitch'])
        self.assertEqual(migration.migrate(new), new)
        self.assertEqual(old['wheel_initial']['displacement'], -.085)
        with self.assertRaises(ValueError):
            migration.migrate({'keyboard': {'roll_speed': 1, 'pitch_speed_mm_s': 75}})
        with self.assertRaises(ValueError):
            migration.migrate({'wheel_initial': {'displacement': -.160}})

    def test_offline_missing_dependency_never_calls_apt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            manifest = root / 'share/aviator/deploy/manifest.json'
            manifest.parent.mkdir(parents=True)
            manifest.write_text(json.dumps(dict(ubuntu='22.04', architecture='x86_64',
                                               apt_packages=['missing-library'])))
            with mock.patch.object(remote.subprocess, 'run', return_value=SimpleNamespace(returncode=1, stdout='')) as query, \
                 mock.patch.object(remote, 'run') as run:
                with self.assertRaisesRegex(RuntimeError, 'Offline deployment requires'):
                    remote.setup_dependencies(root, SimpleNamespace(), skip_apt=True)
                self.assertEqual(query.call_args.args[0][0], 'dpkg-query')
                run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
