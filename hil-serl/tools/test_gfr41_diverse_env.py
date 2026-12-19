"""CPU-only GFR41 protocol tests with synthetic files and simulator boundaries."""
from collections import Counter
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import weakref
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import torch

import tools
from tools import gfr40_bounded_reg_sac as g40
from tools import gfr41_diverse_env_sac as g41
from tools.test_gfr39_smooth_barrier import historical, states
from tools.test_gfr40_bounded_reg import baseline, seeded_cpu


def paths():
    return [Path(f'traj_{i:04d}.npz') for i in range(400)]


def test_allocation():
    source = paths()
    groups = g41.allocate_trajectories(source)
    assert groups == g41.allocate_trajectories(reversed(source))
    assert groups != g41.allocate_trajectories(source, seed=1)
    assert list(groups) == [f'train_{i:02d}' for i in range(32)]
    for i, group in enumerate(groups.values()):
        assert len(group) == len(set(group)) == 4
        if i < 8:
            assert group[:2] == source[:2]
        else:
            assert set(group) <= set(source[2:])
    counts = Counter(p for group in groups.values() for p in group)
    assert counts.pop(source[0]) == counts.pop(source[1]) == 8
    assert len(counts) == 112 and set(counts.values()) == {1}
    indices = sorted(source.index(p) for p in counts)
    assert (indices[0], indices[-1]) == (2, 399)
    assert max(np.diff(indices)) <= 4
    with pytest.raises(ValueError):
        g41.allocate_trajectories(source[:113])
    with pytest.raises(ValueError):
        g41.allocate_trajectories(source[1:])


def test_schedule_across_installations_and_trajectories():
    records = [dict(model=m, case=f'{m}/{p.stem}', trajectory_signature=p.name)
               for m, group in g41.allocate_trajectories(paths()).items() for p in group]
    before = copy.deepcopy(records)
    schedules = []
    for seed in (11, 23, 47):
        order = g41.diverse_episode_schedule(records, seed)
        assert order == g41.diverse_episode_schedule(records, seed)
        assert records == before
        assert sorted(r['case'] for r in order) == sorted(r['case'] for r in records)
        models = [r['model'] for r in order[:32]]
        assert len(set(models)) == len({r['trajectory_signature'] for r in order[:32]}) == 32
        assert [r['model'] for r in order] == models * 4
        schedules.append(tuple(models))
    assert len(set(schedules)) == 3


def test_schedule_with_filtered_starts():
    # A must yield its shared trajectory to B. C has two remaining choices.
    records = [dict(model=m, trajectory_signature=t, case=f'{m}/{t}')
               for m, t in [('A', '1'), ('A', '2'), ('B', '1'), ('C', '3'), ('C', '2')]]
    for seed in range(10):
        order = g41.diverse_episode_schedule(records, seed)
        assert {r['case'] for r in order[:3]} == {'A/2', 'B/1', 'C/3'}
        assert {r['case'] for r in order[3:]} == {'A/1', 'C/2'}


@pytest.mark.parametrize('key', g41.SIGNATURES)
def test_leakage_is_fail_closed(key):
    record = dict(geometry_signature='train-g', trajectory_signature='train-t')
    excluded = dict(geometry_signature={'dev-g'}, trajectory_signature={'dev-t'})
    g41.verify_no_leakage([record], excluded)
    with pytest.raises(ValueError, match=key):
        g41.verify_no_leakage([record, {**record, key: next(iter(excluded[key]))}], excluded)
    with pytest.raises(ValueError, match=key):
        g41.verify_no_leakage([{**record, key: None}], excluded)
    with pytest.raises(ValueError, match=key):
        g41.verify_no_leakage([record], {**excluded, key: []})


def dump(path, value):
    path.write_text(json.dumps(value, allow_nan=False))


@pytest.fixture
def prepared(tmp_path, monkeypatch):
    """Exercise actual GFR2 XML perturbation and GFR1 trajectory hashing without MuJoCo."""
    base = tmp_path / 'reference/rocos-mujoco/model/aviator.xml'
    base.parent.mkdir(parents=True)
    bases, handles = ('left', 'right'), ('lh', 'rh')
    nodes = ''.join(f'<body name="{name}" pos="1 0 0" quat="1 0 0 0"/>'
                    for name in ('steering_wheel', *bases, *handles))
    base.write_text(f'<mujoco><compiler/><worldbody>{nodes}</worldbody></mujoco>')
    dataset = tmp_path / 'original/gfr_shared_distill_gpu_20261126/dataset'
    dataset.mkdir(parents=True)
    for i in range(8):
        (dataset / f'train_{i:02d}.xml').write_text(f'original-{i}')
    trajs = tmp_path / 'hil-serl/data/aviator/trajectory_source/trajs'
    for split, values in [('rl_train', range(400)), ('val', [500, 501]), ('test', [600, 601])]:
        folder = trajs / split
        folder.mkdir(parents=True)
        for i, value in enumerate(values):
            np.savez(folder / f'traj_{i:04d}.npz', t=[0., .01], x=[value, value + 1])
    for split in ('development', 'heldout'):
        rec = dict(model=split, geometry_signature=split, trajectory_signature=split + '-path')
        dump(dataset / f'{split}.json', dict(records=[rec]))
    dev_model = tmp_path / 'paired.xml'
    dev_model.write_text('paired')
    dev = [dict(case=f'dev/{i}', model=str(dev_model), true_model=str(dev_model), valid=True,
                trajectory_path=str(trajs / 'rl_train' / f'traj_{40+i%2:04d}.npz')) for i in range(16)]
    paired = tmp_path / 'paired'
    paired.mkdir()
    dump(paired / 'records.json', dev)

    class Env:
        def __init__(self, lookup, xml, source):
            assert xml == str(base) and Path(source) == trajs.parent
            self.fk = SimpleNamespace()

        def _set_model(self, model):
            self.fk.model = Path(model).stem

        def reset(self, **kwargs):
            return np.zeros(128, np.float32), {}

        def close(self):
            pass

    def initialize(env, trajectories, models):
        ((name, model, level),) = models
        env._set_model(model)
        return [dict(case=f'{name}/{p.stem}', trajectory_path=str(p), model=str(model),
                     valid=not (name == 'train_30' and i == 1)) for i, p in enumerate(trajectories)]

    g2 = historical(dict(gfr2_prepare_shared='perturb_model', gfr1_prepare_shared_remount='trajectory_signature'),
                    ROOT=tmp_path, BASES=bases, HANDLES=handles, Rotation=Rotation, ET=ET, np=np)
    g2.__file__ = Path(g41.__file__).with_name('gfr2_prepare_shared.py')
    g2.SharedProposalEnv, g2.initialize, g2.dump = Env, initialize, dump
    g2.geometry_signature = lambda model: model
    monkeypatch.setattr(tools, 'gfr2_prepare_shared', g2, raising=False)
    monkeypatch.setattr(g41, 'ROOT', tmp_path)
    out = tmp_path / 'out'
    args = ['--out', str(out), '--paired', str(paired)]
    g41.main(['prepare', *args, '--original', str(tmp_path / 'original')])
    return out, args, g2


def test_prepare_signatures_paths_and_input_integrity(prepared, tmp_path):
    out, args, g2 = prepared
    path = out / 'pool/train_pool.json'
    pool = json.loads(path.read_text())
    assert pool['leakage_verified'] is True and pool['pool_seed'] == 20261220
    assert pool['stats']['candidates'] == 128 and len(pool['models']) == 32
    assert pool['stats']['valid'] == len(pool['records']) == 127
    assert all(r['valid'] and r['model'] == r['true_model'] == r['estimated_model'] for r in pool['records'])
    assert len(pool['stats']['invalid_cases']) == 1
    assert not {r['case'] for r in pool['records']}.intersection(pool['stats']['invalid_cases'])
    assert all(Path(p).is_absolute() and p in pool['source_hashes'] for p in pool['models'])
    assert not (out / 'pool/train_00.xml').exists()
    compiler = ET.parse(out / 'pool/train_31.xml').find('compiler')
    assert compiler.get('meshdir') == str(tmp_path / 'reference/rocos-mujoco/model/aviator_meshes')
    scales = ([.0005]*3 + [np.deg2rad(.1)]*3)*3 + [np.deg2rad(.25), *[np.deg2rad(.1)]*3]*2
    expected = np.random.default_rng(20261220).uniform(-1, 1, (24, 26)) * scales
    np.testing.assert_array_equal(pool['parameters'], expected)
    excluded = pool['excluded_signatures']
    assert set(excluded['geometry_signature']) == {'development', 'heldout', 'paired'}
    trajs = tmp_path / 'hil-serl/data/aviator/trajectory_source/trajs'
    sources = [*trajs.glob('val/*.npz'), *trajs.glob('test/*.npz'), *trajs.glob('rl_train/traj_004[01].npz')]
    assert set(excluded['trajectory_signature']) == {'development-path', 'heldout-path',
                                                      *(g2.trajectory_signature(p) for p in sources)}
    train = g41.arguments(['train', *args])
    order = g41.training_records(train)
    assert len(order) == 127
    assert len({r['trajectory_signature'] for r in order[:32]}) == 32
    for key in g41.SIGNATURES:
        leaked = dict(pool['records'][0], **{key: excluded[key][0]})
        dump(path, dict(pool, records=[leaked, *pool['records'][1:]]))
        with pytest.raises(ValueError, match=key):
            g41.training_records(train)
    dump(path, dict(pool, records=pool['records'][:60]))
    with pytest.raises(ValueError, match='25 distinct'):
        g41.training_records(train)
    dump(path, dict(pool, leakage_verified=False))
    with pytest.raises(ValueError, match='Unverified'):
        g41.training_records(train)
    dump(path, pool)
    Path(pool['models'][0]).write_text('changed')
    with pytest.raises(ValueError, match='input changed'):
        g41.training_records(train)


def test_smoke_training_and_geometry_lifetime(prepared, baseline, monkeypatch):
    out, args, _ = prepared
    old, root = baseline
    initial = g40.load_training(old, root, 'cpu', 11)[0].actor
    x = states(1).float()[0].numpy()
    obs = x[:128].copy()
    actions, loaded, live = [], [], weakref.WeakSet()

    class Geometry:
        def __init__(self, model):
            assert not live
            live.add(self)
            self.model = model
            loaded.append(Path(model).stem)
            self.cycle = self  # requires explicit collection at the next switch

    def step(env, geo, act):
        assert geo.model == env._model_records[0]['model']
        actions.append(act.copy())
        if len(actions) == 2:
            return obs, -10., True, {}, False
        return obs, .01, len(actions) % 20 == 0, {}, True

    def teacher(env, geo, state, current, step):
        assert step == 2
        return (np.zeros(2, np.float32), obs, .01, False, obs), dict(evaluations=1)

    def rollout(env, geo, actor, device):
        assert geo.model == env._model_records[0]['model'] and actor.scale.shape[-1] == 128
        return dict(accepted=1, full_task_complete=True, first_rejection=None)

    old.require_memory_limit = old.install_guards = lambda: None
    old.cuda_device = lambda: torch.device('cpu')
    old.dump = dump
    old.make_env = lambda rec: SimpleNamespace(reset=lambda **kw: (obs, {}), close=lambda: None,
                                              _traj={'x': list(range(11))})
    old.feature, old.pack_state = lambda *args: x, lambda env: obs
    old.LocalGeometry, old.single_step, old.query_teacher, old.rollout = Geometry, step, teacher, rollout
    monkeypatch.setattr(tools, 'gfr27_seed_pair', old, raising=False)
    monkeypatch.setattr(torch.cuda, 'get_device_name', lambda: 'cpu')
    fork = torch.random.fork_rng
    monkeypatch.setattr(torch.random, 'fork_rng', lambda devices: fork(devices=[]))
    g41.main(['train', *args, '--baseline', str(root), '--smoke'])
    result = out / 'smoke/seed_11'
    design = old.read(result / 'design.json')
    assert design['initial_actor'] == old.fingerprint(initial)
    assert design['actor_features'] == 128 and design['online_installations'] == 32
    assert design['unique_installations'] == 8 and design['online_cases'] == 127
    assert design['gamma'] == .99 and design['q_limits'] == [-10.5, 12.]
    assert (design['actor_weight_decay'], design['install_noise_std'], design['state_noise_std']) == (.001, .25, .01)
    assert len(actions) == 200
    np.testing.assert_array_equal(actions[0], initial(torch.from_numpy(obs)).detach().numpy())
    assert loaded == [case.split('/')[0] for case in design['episode_schedule'][:10]] + ['paired']*2
    assert len(set(loaded[:10])) == 10
    rows = [json.loads(s) for s in (result / 'learning.jsonl').read_text().splitlines()]
    assert [(r['student_steps'], r['unique_installs_visited'], r['unique_cases_visited'])
            for r in rows] == [(1, 1, 1), (100, 5, 5), (200, 10, 10)]
    assert old.read(result / 'status.json') == dict(phase='finished', **rows[-1])
    assert rows[-1]['takeovers'] == rows[-1]['handbacks'] == 1
    assert rows[-1]['updates_each'] == 200
    assert [r['case'] for r in old.read(result / 'eval_00200.json')] == ['dev/0', 'dev/1']
    for name, n in [('student', 200), ('teacher', 1)]:
        with np.load(result / f'{name}_00200.npz') as buf:
            assert buf['obs'].shape == (n, 253)
    actor = torch.load(result / 'B_00200.pt', map_location='cpu', weights_only=True)['state_dict']
    sac = torch.load(result / 'SAC_00200.pt', map_location='cpu', weights_only=True)
    initial.load_state_dict(sac['actor'], strict=True)
    assert actor.keys() == {k for k in sac['actor'] if not k.startswith('log_std.')}
    deployed = old.Actor(np.zeros(128), np.ones(128))
    deployed.load_state_dict(actor, strict=True)
    batch = torch.zeros(3, 128)
    assert deployed(batch).shape == (3, 2)
    assert torch.equal(deployed(batch), initial(batch))


def test_three_way_report(tmp_path):
    out, prior, base = (tmp_path / name for name in ('new', 'g40', 'g27'))
    argv = ['report', '--out', str(out), '--gfr40', str(prior), '--baseline', str(base)]
    for folder, count, offsets in [(out, 3, [0]*16), (prior, 2, [-2]*9 + [0]*4 + [1]*3),
                                   (base, 1, [-1]*5 + [0]*3 + [3]*8)]:
        rows = []
        for i, delta in enumerate(offsets):
            accepted = 100 + i + delta
            score = dict(accepted=accepted, full_task_complete=i < count,
                         first_rejection=None if i < count else accepted + 1)
            rows.append(dict(case=f'case_{i}', B=score, A={}))
        for seed in (11, 23, 47):
            root = folder / f'seed_{seed}'
            root.mkdir(parents=True)
            for step in (10000, 20000, 40000):
                dump(root / f'eval_{step}.json', rows if folder == out else rows[::-1])
    g41.main(argv)
    report = (out / 'report.md').read_text()
    assert 'GFR41 完成/16 | GFR40 完成/16 | GFR27 B 完成/16' in report
    for seed in (11, 23, 47):
        for step in (10000, 20000, 40000):
            assert f'| {step} | {seed} | 3 | 2 | 1 | 9 | 4 | 3 | +2.0 | 5 | 3 | 8 | -1.5 |' in report
    assert report.count('| case_1 | 终点 | 终点 | 101 |') == 3
    assert report.count('| case_15 | 116 | 117 | 119 |') == 3
    path = prior / 'seed_11/eval_10000.json'
    data = json.loads(path.read_text())
    data[0]['case'] = 'wrong'
    dump(path, data)
    with pytest.raises(ValueError, match='Mismatched cases'):
        g41.main(argv)


def test_default_protocol_and_reference_isolation():
    args = g41.arguments(['train'])
    assert args.steps == 40000 and args.eval_steps == [10000, 20000, 40000]
    assert args.baseline == g40.BASELINE and args.out == g41.OUTPUT
    for command in ('prepare', 'train', 'report'):
        for reference in (g40.BASELINE, g40.OUTPUT):
            with pytest.raises(SystemExit):
                g41.arguments([command, '--out', str(reference / 'new')])
