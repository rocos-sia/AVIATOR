"""CPU protocol tests. Exercise historical Python executors without importing MuJoCo."""
import ast
from collections import Counter
from contextlib import contextmanager
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import weakref
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import torch

import tools
from tools import gfr42_eval_benchmark as bench
from tools.test_gfr39_smooth_barrier import historical


def rules():
    tree = ast.parse(Path(__file__).with_name('gfr1_remount_evaluate.py').read_text())
    return next(ast.literal_eval(n.value) for n in tree.body
                if isinstance(n, ast.Assign) and n.targets[0].id == 'RULES')


class Clock:
    ns = 0

    def add(self, ms):
        self.ns += ms * 1_000_000

    def perf_counter_ns(self):
        return self.ns


class Geometry:
    def __init__(self, model):
        self.model = model

    def error(self, x, q):
        return np.zeros(12)

    def check(self, x, q):
        return .012, False

    def extract(self, *args):
        pytest.fail('Lite-A must never extract wall features')


@pytest.fixture
def simulator(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(bench, 'time', clock)
    events = Counter()
    active = dict(combined=False)

    class Commit:
        def step(self, raw, precomputed):
            assert precomputed['accepted']['feasible']
            clock.add(3)
            return self.finish('commit', 1.)

    class Repair(Commit):
        def step(self, raw):
            clock.add(7)
            return self.finish('repair', .5)

    class Pilot(Repair):
        r_max = 1.5
        dt = traj_dt = .005
        feasible = True
        _previous_n = None
        _geometry_features = np.zeros(24)
        _last_lift_basis = np.zeros((14, 2))
        lookup = SimpleNamespace(joint_lower=-np.ones(14), joint_upper=np.ones(14))

        def __init__(self, *args):
            self._set_model('estimate')
            self.reset()

        def _set_model(self, model):
            self.model_path = str(model)
            self.fk = Geometry(self.model_path)

        def reset(self, **kw):
            if hasattr(self, '_model_records'):
                rec, = self._model_records
                assert 'true_model' not in rec and rec['model'] == self.model_path
            self._repair_cycle = self._u = 0
            self._r_prev = np.array([3., -.75])
            self._x, self._q = np.zeros(2), np.zeros(14)
            self._traj = {'x': np.zeros((2, 2))}
            return self._get_obs(), {}

        def _get_obs(self):
            obs = np.zeros(98, np.float32)
            obs[39] = .25
            return obs

        def _path_state(self, u):
            return np.zeros(2), np.zeros(2)

        def _candidate(self, x, q, xd, r, beta, previous_n, *, structured):
            assert beta == 1. and not structured
            events['trial'] += 1
            self.trial = r.copy()
            clock.add(2)
            return dict(feasible=self.feasible, joint_limit_margin_rad=-.01), None

        def _json_safe_candidate(self, candidate):
            return dict(candidate)

        def finish(self, kind, beta):
            events[kind] += 1
            self._u += 1
            self._q += .001
            return self._get_obs(), 0., True, False, dict(beta_executed=beta, termination='end')

        def legacy_qp_step(self):
            clock.add(11)
            return self.finish('qp', .75), None

        def previous_action_step(self, direct):
            raise AssertionError

        def close(self):
            events['closed'] += 1

    g1 = historical(dict(gfr1_same_state_diagnosis='safe', gfr1_remount_pilot='closure_errors',
                         validate_branch_connector='swept_clearance',
                         gfr1_remount_evaluate='EvaluationEnv audit_motion dump'),
                    np=np, RULES=rules(), PilotEnv=Pilot, GFRManifoldEnv=Commit,
                    RepairedGFRManifoldEnv=Repair, Path=Path, json=json)
    direct = historical(dict(gfr1_direct_only_env='DirectOnlyEnv', gfr2_shared_env='SharedProposalEnv'),
                        np=np, SharedRemountEnv=g1.EvaluationEnv, GFRManifoldEnv=Commit)
    # Exercise the original 128-D _get_obs and DirectOnlyEnv.action_step.
    direct.SharedProposalEnv.__init__ = Pilot.__init__
    direct.SharedProposalEnv._set_model = Pilot._set_model
    for name, module in [('gfr1_remount_evaluate', g1), ('gfr1_direct_only_env', direct),
                         ('gfr2_shared_env', direct)]:
        monkeypatch.setitem(sys.modules, 'tools.' + name, module)

    def matrices(geo, x, q):
        events['geo', geo.model] += 1
        clock.add(1)
        return np.zeros(12), np.eye(12, 14), np.zeros((12, 2))

    monkeypatch.setattr(tools, 'gfr27_seed_pair', SimpleNamespace(analytic_constraint_matrices=matrices),
                        raising=False)

    @contextmanager
    def projector(name):
        assert name == 'combined'
        active['combined'] = True
        try:
            yield
        finally:
            active['combined'] = False

    class Audit(Geometry):
        def check(self, x, q):
            assert active['combined']
            events['check', self.model] += 1
            clock.add(100)  # prohibit any audit cost from leaking into timing
            return super().check(x, q)

    api = SimpleNamespace(env=bench.bench_class(), geo=Geometry, fk=Geometry, audit=Audit,
                          projector=projector, rules=g1.RULES, g1=g1, clock=clock, events=events)
    monkeypatch.setattr(bench, 'backend', lambda: api)
    return api


@pytest.mark.parametrize('method,feasible,parts,branch', [
    ('A', True, (0, 0, 11), 'qp'), ('B', True, (0, 0, 7), 'repair'),
    ('C', True, (0, 5, 0), 'commit'), ('C', False, (0, 2, 7), 'repair'),
    ('D', True, (4, 0, 7), 'repair'), ('E', True, (4, 5, 0), 'commit'),
    ('E', False, (4, 2, 7), 'repair'), ('E_direct', True, (4, 5, 0), 'commit'),
    ('E_direct', False, (4, 2, 0), None)])
def test_dispatch_and_wall_clock(simulator, method, feasible, parts, branch):
    env = simulator.env()
    env.feasible = feasible
    before = env._q.copy()
    obs128 = env._get_obs()
    original = env._get_obs

    def observe():
        if env._u == 0 and not simulator.events['trial']:
            simulator.clock.add(1)
        return original()

    env._get_obs = observe

    def actor(features):
        assert features.shape == (170,) and torch.is_inference_mode_enabled()
        np.testing.assert_array_equal(features[:128], obs128)
        simulator.clock.add(2)
        return torch.tensor([.25, -.25])

    policy = bench.frozen_policy(actor, Geometry('estimate'), torch.device('cpu'))
    result, direct, first, costs = bench.timed_step(env, method, policy)
    assert tuple(costs[k] for k in bench.COMPONENTS) == parts
    assert costs['total_ms'] == sum(parts)
    assert simulator.events['trial'] == int(method in ('C', 'E', 'E_direct'))
    assert simulator.events['geo', 'estimate'] == int(method in bench.NETWORK)
    if method == 'C':
        np.testing.assert_array_equal(env.trial, [1.5, -.75])
    if method in ('C', 'E', 'E_direct'):
        assert direct == feasible == first['feasible']
    else:
        assert direct is first is None
    if branch:
        assert simulator.events[branch] == 1 and env._u == 1
        if branch == 'commit':
            assert env._repair_cycle == 1
            np.testing.assert_allclose(env._repair_previous_raw, env.trial/env.r_max)
    else:
        assert result[-1]['termination'] == 'direct_rejected' and result[-1]['beta_executed'] == 0
        assert not simulator.events['repair'] and not simulator.events['commit']
        np.testing.assert_array_equal(env._q, before)
        assert env._u == env._repair_cycle == 0


def test_pairs_cluster_interval_and_deduplication():
    methods = ['A', 'C', 'D', 'E', 'E_direct']
    jobs = list(bench.schedule(methods, [11, 23, 47], 0))
    assert Counter(m for m, s in jobs) == dict(A=1, C=1, D=3, E=3, E_direct=3)
    assert list(bench.schedule(methods, [11, 23, 47], 1))[0] == ('C', None)
    assert [bench.schedule(methods, [11, 23, 47], i)[0] for i in range(len(jobs))] == jobs
    rows = [dict(method=m, seed=s, case=i, installation=i, group='dev', completed=True,
                 total_ms={'A': 15 + 10*i, 'C': 11, 'D': 8+(s or 0), 'E': 10, 'E_direct': 10}[m])
            for i in range(2) for m, s in jobs]
    assert bench.paired(rows, 'A') == dict(pairs=6, installations=2, median_saved_ms=10.,
                                            ci95_ms=[5., 15.], speedup=2.)
    assert bench.paired(rows, 'C')['ci95_ms'] == [1., 1.]
    assert bench.paired(rows, 'D')['median_saved_ms'] == 21
    for r in rows:
        if r['method'] == 'E' and r['seed'] != 11:
            r['completed'] = False
    assert bench.paired(rows, 'D')['pairs'] == 2
    assert bench.paired(rows, 'D')['speedup'] == 1.9
    assert bench.bootstrap_median([[1, 9, 50]]) == (9., [9., 9.])
    assert bench.bootstrap_median([]) == (None, None)
    assert bench.cycle_stats([1, 5, 7, 9])['over_5ms_rate'] == .5


def test_ladder_envelopes():
    tiers = dict(bench.ladder_parameters([1, 2, 4, 6, 10], True, 8, 20261221))
    expected = np.array(([.0005]*3 + [np.deg2rad(.1)]*3)*3 +
                        [np.deg2rad(.25), *([np.deg2rad(.1)]*3)]*2)
    raw = np.random.default_rng(20261221).uniform(-1, 1, (8, 26))
    for m in [1, 2, 4, 6, 10]:
        values = tiers.pop(f'{m}x')
        np.testing.assert_allclose(values, raw*expected*m)
        assert np.all(np.abs(values) <= expected*m)
    for name, axes, maxima in [('trans_2mm', [0], [.002]), ('rot_0.5deg', [5], [np.deg2rad(.5)]),
                               ('base_diff_2mm', [6, 12], [.001, -.001])]:
        values = tiers.pop(name)
        np.testing.assert_array_equal(np.flatnonzero(values.any(axis=0)), axes)
        np.testing.assert_allclose(values[:, axes], raw[:, :1] * maxima)
    assert not tiers


def test_independent_true_audit(simulator):
    env = simulator.env()
    x0, q0 = env._x.copy(), env._q.copy()
    env._q[0] = .005
    estimate = Geometry('estimate')
    old = simulator.g1.audit_motion(env, estimate, x0, q0)
    same = bench.audit_true_motion(env, estimate, env.fk, x0, q0)
    assert same['violations'] == []
    for k in old:
        np.testing.assert_array_equal(same[k], old[k])

    class TrueAudit:
        def check(self, x, q):
            inside = .001 < q[0] < .004
            return (.003 if inside else .009), inside

    class TrueFK:
        def error(self, x, q):
            return np.r_[.0008, 0., 0., 0., 0., np.deg2rad(.4), np.zeros(6)]

    bad = bench.audit_true_motion(env, TrueAudit(), TrueFK(), x0, q0)
    assert bad['endpoint_clearance_m'] == .009 and bad['swept_clearance_m'] == .003
    assert bad['contact'] and not bad['endpoint_contact']
    assert set(bad['violations']) == {'clearance', 'contact', 'closure_geometry'}
    assert max(bad['closure_translation_m']) == .0008
    assert max(bad['closure_rotation_deg']) == pytest.approx(.4)
    env._q[0] = 1.1
    bad = bench.audit_true_motion(env, TrueAudit(), TrueFK(), x0, q0)
    assert bad['joint_limit'] and bad['joint_speed']


@pytest.fixture
def workspace(simulator, tmp_path, monkeypatch):
    """Real GFR2 XML composition, GFR1 signatures and frozen GFR42 actors."""
    base = tmp_path / 'reference/rocos-mujoco/model/aviator.xml'
    base.parent.mkdir(parents=True)
    names = ('steering_wheel', 'left', 'right', 'lh', 'rh')
    nodes = ''.join(f'<body name="{name}" pos="1 0 0" quat="1 0 0 0"/>' for name in names)
    base.write_text(f'<mujoco><compiler/><worldbody>{nodes}</worldbody></mujoco>')
    data = tmp_path / 'data'
    test = data / 'trajectory_source/trajs/test'
    test.mkdir(parents=True)
    for i in range(6):
        np.savez(test / f'traj_{i:04d}.npz', t=[0., .005], x=[i, i+1])
    monkeypatch.setattr(bench, 'BASE', base)
    monkeypatch.setattr(bench, 'DATA', data)
    g2 = historical(dict(gfr2_prepare_shared='perturb_model',
                         gfr1_prepare_shared_remount='trajectory_signature'),
                    ET=ET, Rotation=Rotation, np=np, ROOT=tmp_path, BASES=names[1:3], HANDLES=names[3:])
    g2.dump = simulator.g1.dump
    g2.geometry_signature = lambda model: Path(model).stem
    simulator.g2 = g2

    def record(model, path, valid=True):
        return dict(case=f'{model.stem}/{path.stem}', trajectory_path=str(path),
                    true_model=str(model), estimated_model=str(model), model=str(model),
                    initial_x=[0.]*2, initial_q=[0.]*14, valid=valid, initial_clearance_m=.012,
                    geometry_signature=model.stem, trajectory_signature=g2.trajectory_signature(path))

    def initialize(env, paths, models):
        ((name, model, _),) = models
        env._set_model(model)
        simulator.events['initialize'] += 1
        return [record(model, path, not (name.endswith('_00') and i == 0))
                for i, path in enumerate(paths)]

    g2.initialize = initialize
    for group, size, filename in [('dev', 16, 'records'), ('held', 8, 'heldout'),
                                  ('development', 8, 'development'), ('train', 2, 'train_pool')]:
        rows = []
        for i in range(size):
            model = tmp_path / f'{group}_{i//2}.xml'
            # Already perturbed, so composing against BASE would lose 3 mm.
            g2.perturb_model(base, model, np.r_[.003, np.zeros(25)])
            j = i % 2 + (0 if group == 'held' else 4)
            rows.append(record(model, test / f'traj_{j:04d}.npz'))
        g2.dump(tmp_path / f'{filename}.json', rows if group == 'dev' else dict(records=rows))

    for seed in [11, 23]:
        root = tmp_path / f'seed_{seed}'
        root.mkdir()
        actor = bench.g42.LiteAGaussianActor(np.zeros(128), np.ones(128))
        torch.save(dict(state_dict=actor.state_dict(), **bench.g42.ACTOR_CONFIG), root / 'B_40000.pt')
    args = ['--model-dir', str(tmp_path), '--dataset', str(tmp_path), '--seeds', '11', '23']
    return args


def run_cli(command, workspace, tmp_path, *extra):
    out = tmp_path / command
    bench.main([command, *workspace, '--out', str(out), *extra])
    result = json.loads((out / f'{command}_results.json').read_text())
    report = (out / f'{command}_report.md').read_text()
    assert report.startswith('# GFR42') and 'P95 ms' in report
    assert 'nan' not in report.lower()
    return result, report


def test_timing_end_to_end(simulator, workspace, tmp_path, monkeypatch):
    monkeypatch.setattr(bench.os, 'sched_setaffinity', lambda *a: pytest.fail('Unexpected affinity'))
    live = weakref.WeakSet()

    def geometry(model):
        assert not live, 'Geometry retained across installations'
        geo = Geometry(model)
        live.add(geo)
        return geo

    simulator.geo = geometry
    result, report = run_cli('timing', workspace, tmp_path, '--paired', str(tmp_path))
    assert not live and torch.get_num_threads() == 1
    groups = result['groups']
    assert [groups[g]['cases'] for g in ('development', 'heldout', 'combined')] == [16, 8, 24]
    assert len(result['episodes']) == 24*8
    assert simulator.events['qp'] == 50 + 24
    assert simulator.events['repair'] == 2*(50+24)
    assert simulator.events['trial'] == 5*(50+24)
    assert simulator.events['closed'] == 1
    assert sum(v for k, v in simulator.events.items() if k[0] == 'check') == 7*24*8
    stats = groups['combined']
    assert stats['methods']['A']['episodes'] == stats['methods']['C']['episodes'] == 24
    assert stats['methods']['D']['episodes'] == 48 and stats['methods']['D']['slowed_rate'] == 1.
    assert stats['methods']['E']['component_mean_ms'] == dict(policy_ms=1., direct_ms=5., fallback_ms=0.)
    assert stats['methods']['E_direct']['p'] == 1.
    assert stats['methods']['A']['cycle_ms']['max'] == 11
    assert all(p['pairs'] == 48 for p in stats['paired'].values())
    assert stats['paired']['A']['median_saved_ms'] == 5.
    assert stats['per_seed']['23']['paired']['D']['pairs'] == 24
    assert 'A/E' in report and 'D/E' in report and 'C − E' in report and '95% CI' in report


def test_direct_rejections_never_fall_back(simulator, workspace, tmp_path):
    simulator.env.feasible = False
    result, _ = run_cli('timing', workspace, tmp_path, '--paired', str(tmp_path),
                        '--max-cases', '1', '--methods', 'C', 'E', 'E_direct')
    assert simulator.events['trial'] == 5*51 and simulator.events['repair'] == 3*51
    assert simulator.events['commit'] == 0
    stats = result['groups']['combined']['methods']
    for m in ('C', 'E'):
        assert stats[m]['p'] == 0 and stats[m]['fallback_rate'] == 1.
        assert stats[m]['completion_rate'] == 1.
    direct = stats['E_direct']
    assert direct['rejection_rate'] == 1 and direct['fallback_rate'] == 0
    assert direct['audited_steps'] == 0 and direct['completed'] == 0
    assert direct['terminations'] == {'direct_rejected': 2}
    assert all(r['failure_kind'] == 'joint' for r in result['episodes'] if r['method'] == 'E_direct')


def test_ladder_end_to_end(simulator, workspace, tmp_path):
    result, report = run_cli('ladder', workspace, tmp_path, '--pool', str(tmp_path / 'train_pool.json'),
                             '--multipliers', '1', '10', '--installs-per-tier', '2', '--no-include-single-axis')
    assert simulator.events['initialize'] == 4
    assert len(result['records']) == 8 and len(result['episodes']) == 40
    assert {Path(r['trajectory_path']).stem for r in result['records']} == {'traj_0002', 'traj_0003'}
    assert len(result['signature_overlaps']) == 3
    for overlap in result['signature_overlaps'].values():
        assert overlap == dict(geometry_signature=0, trajectory_signature=0)
    for group in result['groups'].values():
        assert group['cases'] == 4
        for stats in group['methods'].values():
            assert stats['valid_rate'] == stats['completion_rate'] == .75
            assert stats['completion_given_valid'] == 1.
        assert group['per_seed']['11']['methods']['E']['valid'] == 3
        assert group['paired']['A']['pairs'] == 6
    assert all(not r['steps'] and r['termination'] == 'initialization_invalid'
               for r in result['episodes'] if not r['valid'])
    assert '3/4 (75.00%)' in report and '3/3 (100.00%)' in report and '10x' in report


def test_ladder_leakage_rejected(simulator, workspace, tmp_path):
    simulator.g2.geometry_signature = lambda model: 'train_0'
    with pytest.raises(ValueError, match='Split leakage: geometry_signature'):
        run_cli('ladder', workspace, tmp_path, '--pool', str(tmp_path / 'train_pool.json'),
                '--multipliers', '1', '--installs-per-tier', '1', '--no-include-single-axis')
    assert simulator.events['closed'] == 1 and not simulator.events['qp']


def test_all_invalid_tier_and_affinity(simulator, workspace, tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(bench.os, 'sched_setaffinity', lambda pid, cpus: calls.append((pid, cpus)))
    result, report = run_cli('ladder', workspace, tmp_path, '--pool', str(tmp_path / 'train_pool.json'),
                             '--multipliers', '10', '--installs-per-tier', '1', '--trajs-per-install', '1',
                             '--cpu', '3', '--no-include-single-axis')
    assert calls == [(0, {3})]
    for s in result['groups']['10x']['methods'].values():
        assert s['valid'] == s['completed'] == s['steps'] == 0
        assert s['completion_rate'] == 0 and s['completion_given_valid'] is None
        assert s['cycle_ms']['p95'] is s['trajectory_mean_ms'] is None
    assert '0/1 (0.00%)' in report and '0/0' not in report
    assert simulator.events['trial'] == simulator.events['qp'] == 0


def test_calib_end_to_end(simulator, workspace, tmp_path):
    class Truth(Geometry):
        def error(self, x, q):
            assert 'estimate_' not in self.model
            return np.r_[.0009 if q[0] > .0015 else 0., np.zeros(11)]

    simulator.fk = Truth
    finish = simulator.env.finish

    def move(self, kind, beta):
        if 'estimate_' in self.model_path:
            self._q += .001
        return finish(self, kind, beta)

    simulator.env.finish = move
    result, report = run_cli('calib', workspace, tmp_path, '--residual-multipliers', '0', '.2', '2')
    assert len(result['records']) == 24
    for r in result['records']:
        est, truth = r['estimated_model'], r['true_model']
        assert r['model'] == est
        assert (est == truth) == (r['group'] == '0x')
        assert simulator.events['geo', est] > 0 and simulator.events['check', truth] > 0
        if est != truth:
            assert simulator.events['check', est] == 0
            tree = ET.parse(est)
            assert Path(tree.find('compiler').get('meshdir')).is_absolute()
            pos = np.fromstring(tree.find(".//body[@name='steering_wheel']").get('pos'), sep=' ')
            np.testing.assert_allclose(pos, np.array([1.003, 0., 0.]) + r['residual'][:3])
            assert np.all(np.abs(r['residual']) <= bench.SCALES*float(r['group'][:-1]))
    for label, group in result['groups'].items():
        for s in group['methods'].values():
            assert s['completion_rate'] == float(label == '0x')
            assert s['violation_rate'] == float(label != '0x')
            assert s['max_closure_mm'] == pytest.approx(0 if label == '0x' else .9)
            assert s['min_clearance_mm'] == 12.
    assert '真实零违约完成' in report and '0.900' in report
