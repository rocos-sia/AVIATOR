"""CPU-only GFR42 tests. Use the historical torch and rollout code without simulator imports."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import weakref

import numpy as np
import pytest
import torch

import tools
from tools import gfr40_bounded_reg_sac as g40
from tools import gfr41_diverse_env_sac as g41
from tools import gfr42_lite_a_sac as g42
from tools.test_gfr39_smooth_barrier import historical
from tools.test_gfr40_bounded_reg import baseline, seeded_cpu
from tools.test_gfr41_diverse_env import dump, prepared


def observation():
    z = np.linspace(-.2, .2, 128, dtype=np.float32)
    z[:4] = [.2, .3, .1, -.2]
    z[39] = 0.
    z[100:128] = np.linspace(.002, .14, 28) / np.pi
    z[100] = z[115] = .0004 / np.pi
    return z


def matrices(geo, x, q):
    # Rectangular constraint Jacobian. Both closure and velocity terms matter.
    ref = observation().astype(float)
    np.testing.assert_allclose(x, ref[:2] * [1., .1], rtol=0, atol=1e-12)
    np.testing.assert_allclose(q, ref[4:18] * np.pi, rtol=0, atol=1e-12)
    e = np.linspace(.1, -.1, 12)
    e[1] = -.15
    ax = np.zeros((12, 2))
    ax[0, 0], ax[1, 1] = 1., 2.
    return e, np.eye(12, 14), ax


@pytest.fixture
def kinematics(monkeypatch):
    g27 = historical(dict(gfr27_seed_pair='feature'), np=np, analytic_constraint_matrices=matrices)
    monkeypatch.setattr(tools, 'gfr27_seed_pair', g27, raising=False)
    return g27


def no_extract(*args):
    pytest.fail('The Lite-A actor queried wall geometry')


def test_feature_equivalence_and_signed_margins(kinematics):
    obs = observation()
    geo = SimpleNamespace(extract=lambda row: (np.arange(40), None))
    x = kinematics.feature(obs, geo, 1606)
    geo.extract = no_extract
    online = g42.actor_obs_from_env(obs, geo)
    assert online.shape == (170,) and online.dtype == np.float32
    np.testing.assert_array_equal(online[:128], obs)
    assert (np.abs(online[128:]) < 1).all()
    assert online[128] < 0 < online[129] and online[143] < 0 < online[142]
    np.testing.assert_allclose(online[156:158], np.tanh([-.0015 / .002, .0017 / .002]), atol=1e-7)
    np.testing.assert_allclose(online[[128, 143]], np.tanh([-.0011 / .005, -.0013 / .005]), atol=1e-7)
    for batch in (x, np.tile(x, (3, 1)), np.tile(x, (2, 3, 1))):
        expected = np.broadcast_to(online, (*batch.shape[:-1], 170))
        for source in (batch, torch.from_numpy(batch)):
            result = g42.actor_obs_from_feature(source)
            assert type(result) is type(source) and result.dtype == source.dtype
            assert result.shape == expected.shape
            assert np.max(np.abs(np.asarray(result) - expected)) < 1e-5
    x[128:168] = np.nan  # Replay wall coefficients never enter the actor.
    assert np.isfinite(g42.actor_obs_from_feature(x)).all()


def test_large_slack_precision(kinematics):
    # Quantization of a large float32 post margin is amplified by 1 / .002.
    obs = observation()
    obs[100:114] = np.linspace(.5, 5., 14) / np.pi
    geo = SimpleNamespace(extract=no_extract)
    x = kinematics.feature(obs, geo, 20, {obs.tobytes(): np.zeros(40)})
    expected = g42.actor_obs_from_env(obs, geo)
    half_ulp = .5 * np.spacing(x[168:210:3])
    e, aq, ax = matrices(geo, obs[:2].astype(float) * [1., .1], obs[4:18].astype(float) * np.pi)
    drift = .005 * (np.linalg.pinv(aq, rcond=1e-10) @ (-2 * e - ax @ (obs[2:4] * [1., .1])))
    analytic = np.tanh(drift / .002)
    for rows in (x, torch.from_numpy(x)):
        actual = np.asarray(g42.actor_obs_from_feature(rows))
        assert np.max(np.abs(actual - expected)) < 1e-5
        assert (np.abs(actual[156:] - analytic) <= half_ulp / .002 + 2e-7).all()


def test_actor_normalization_and_strict_checkpoint(baseline, tmp_path):
    old, folder = baseline
    mean = torch.linspace(-1., 1., 170)
    scale = torch.linspace(.05, .2, 170)
    scale[128:] = 1e-12
    actor = g42.LiteAGaussianActor(mean, scale)
    assert torch.equal(actor.mean[:128], mean[:128]) and torch.equal(actor.scale[:128], scale[:128])
    assert (actor.mean[128:] == 0).all() and (actor.scale[128:] == 1).all()
    assert [(m.in_features, m.out_features) for m in actor.net if isinstance(m, torch.nn.Linear)] == [
        (170, 256), (256, 256), (256, 2)]
    assert (actor.log_std.weight == 0).all() and (actor.log_std.bias == -3).all()
    obs = torch.rand(8, 170)
    mu = actor(obs)
    assert mu.shape == (8, 2) and (mu.abs() < 1).all()
    assert torch.equal(actor.sample(obs, deterministic=True)[0], mu)
    action, logp = actor.sample(obs)
    assert action.shape == mu.shape and logp.shape == (8, 1) and torch.isfinite(logp).all()

    reference = g40.load_training(old, folder, 'cpu', 11)
    dump(folder / 'preflight.json', {})  # GFR27's actor hash is for 128 inputs.
    current = g42.load_training(old, folder, 'cpu', 11)
    learner = current[0]
    assert old.fingerprint(learner.actor) == old.fingerprint(g42.load_training(old, folder, 'cpu', 11)[0].actor)
    for a, b in zip(current[1:], reference[1:]):
        assert all(torch.equal(i, j) for i, j in zip(a, b))
    assert old.fingerprint(learner.qs) == old.fingerprint(reference[0].qs)
    assert old.fingerprint(learner.targets) == old.fingerprint(reference[0].targets)
    assert all(isinstance(q, g40.BoundedScheduledCritic) for q in (*learner.qs, *learner.targets))
    assert isinstance(learner.actor_opt, torch.optim.AdamW)
    for group in learner.actor_opt.param_groups:
        assert group['lr'] == 1e-4
        assert all(group['weight_decay'] == (.001 if p.ndim == 2 else 0) for p in group['params'])
    bank = old.Bank(1, 'cpu')
    g42.checkpoint(tmp_path, 200, learner, bank, bank)
    saved = torch.load(tmp_path / 'B_00200.pt', map_location='cpu', weights_only=True)
    assert (saved['actor_dim'], saved['margin_scale'], saved['drift_scale']) == (170, .005, .002)
    actor.load_state_dict(saved['state_dict'], strict=True)
    assert torch.equal(actor(obs), learner.actor(obs))


@pytest.mark.parametrize('width', [128, 170])
def test_jitter_mask_and_normalized_std(width):
    obs = torch.rand(8192, 170)
    scale = torch.linspace(.05, .3, width)
    scale[41] = 0.
    before = obs.clone()
    result = g42.jitter_lite_a_obs(obs, scale)
    assert torch.equal(before, obs)
    assert torch.equal(result[:, 41], obs[:, 41])
    assert torch.equal(result[:, 100:128], obs[:, 100:128])
    assert torch.equal(result[:, 128:], obs[:, 128:])
    noise = (result[:, :100] - obs[:, :100]) / scale[:100]
    for start, stop, std in [(0, 40, .01), (40, 41, .25), (42, 64, .25), (64, 100, .01)]:
        assert noise[:, start:stop].std().item() == pytest.approx(std, rel=.03)


def test_adapter_forward_and_sample(kinematics):
    geo = SimpleNamespace(extract=no_extract)
    actor = g42.LiteAGaussianActor(np.zeros(128), np.ones(128))
    adapter = g42.GeoActorAdapter(actor, geo, 'cpu')
    obs = observation()
    other = obs.copy()
    other[100] += .002
    batch = torch.tensor(np.stack([obs, other]))
    direct = torch.tensor(np.stack([g42.actor_obs_from_env(z, geo) for z in (obs, other)]))
    assert torch.equal(adapter(batch[0]), actor(direct[0]))
    assert torch.equal(adapter(batch), actor(direct))
    assert torch.equal(adapter.sample(batch, deterministic=True)[0], actor(direct))
    torch.manual_seed(77)
    action, logp = adapter.sample(batch)
    torch.manual_seed(77)
    expected, lp = actor.sample(direct)
    assert torch.equal(action, expected) and torch.equal(logp, lp)
    assert len(adapter.infer_ms) == 4 and min(adapter.infer_ms) > 0
    assert np.isfinite(adapter.infer_ms).all()


def test_update_clean_targets_and_unchanged_physics(baseline, monkeypatch):
    old, folder = baseline
    learner, demo, _, fit, anchors = g42.load_training(old, folder, 'cpu', 11)
    bank = old.Bank(128, 'cpu')
    monkeypatch.setattr(bank, 'draw', lambda n: demo)
    x, _, _, nxt, _ = old.combine([demo, demo])
    samples, means, physics = [], [], []
    sample = learner.actor.sample

    def capture(obs):
        samples.append(obs.clone())
        return sample(obs)

    monkeypatch.setattr(learner.actor, 'sample', capture)
    learner.actor.register_forward_pre_hook(lambda _, args: means.append(args[0].clone()))
    for q in (*learner.qs, *learner.targets):
        q.base.register_forward_pre_hook(lambda _, args: physics.append(args[0].clone()))
    scale = g40.observation_scales(demo[0], learner.actor.scale[:128])
    metrics = g42.update(old, learner, demo, bank, fit, anchors, [], g40.SmoothBarrier(), True, scale)
    assert all(math.isfinite(v) for v in metrics.values())
    assert torch.equal(samples[0], g42.actor_obs_from_feature(nxt))
    for noisy, source in [(samples[1], x), (means[0], demo[0])]:
        clean = g42.actor_obs_from_feature(source)
        assert not torch.equal(noisy[:, 40:62], clean[:, 40:62])
        assert torch.equal(noisy[:, 62:], clean[:, 62:])
    full = [v for v in physics if len(v) == 256]
    assert len(full) == 6
    for actual, source in zip(full, [nxt, nxt, x, x, x, x]):
        assert torch.equal(actual, source[:, :252])


def test_pool_with_custom_filename_and_integrity(prepared, tmp_path):
    pool_root, _, _ = prepared
    path = tmp_path / 'shared.json'
    path.write_bytes((pool_root / 'pool/train_pool.json').read_bytes())
    args = g42.arguments(['train', '--pool', str(path), '--paired', str(tmp_path / 'paired'), '--seed', '23'])
    pool = json.loads(path.read_text())
    assert g42.training_records(args) == g41.diverse_episode_schedule(pool['records'], 23)
    dump(path, dict(pool, trajs_per_install=3))
    with pytest.raises(ValueError, match='32 installations'):
        g42.training_records(args)
    for key in g41.SIGNATURES:
        first = dict(pool['records'][0], **{key: pool['excluded_signatures'][key][0]})
        dump(path, dict(pool, records=[first, *pool['records'][1:]]))
        with pytest.raises(ValueError, match=key):
            g42.training_records(args)
    dump(path, dict(pool, paired_sha256='changed'))
    with pytest.raises(ValueError, match='Paired cases'):
        g42.training_records(args)
    dump(path, pool)
    Path(pool['records'][0]['trajectory_path']).write_bytes(b'changed')
    with pytest.raises(ValueError, match='input changed'):
        g42.training_records(args)


@pytest.mark.parametrize('smoke', [True, False], ids=['smoke', 'mid_run_probes'])
def test_training_and_audited_rollout(prepared, baseline, kinematics, monkeypatch, tmp_path, smoke):
    pool_root, _, _ = prepared
    old, folder = baseline
    initial = g42.load_training(old, folder, 'cpu', 11)[0].actor
    obs = observation()
    obs[100:128] = .02 / np.pi
    loaded, actions, audits, restores = [], [], [], []
    live = weakref.WeakSet()

    class Geometry:
        def __init__(self, model):
            assert not live
            live.add(self)
            self.model = model
            self.cycle = self
            loaded.append(Path(model).stem)

        def extract(self, row):
            if self.model == str(tmp_path / 'paired.xml'):
                assert not smoke and env._u == 9.  # Probe critic input only.
            return np.tile([6., 0., .1, .1, 0.], 8), None

    class Env:
        _traj = {'x': np.arange(11)}
        dt, traj_dt = .005, .01
        closed = False

        def reset(self, **kwargs):
            self._x, self._q, self._u = obs[:2], obs[4:18], 0
            return obs.copy(), {}

        def _candidate(self, action, beta, structured):
            assert beta == 1 and structured is False and np.isfinite(action).all()
            return dict(joint_limit_margin_rad=.02, d_actual_m=.011)

        def step(self, action):
            self._last_direct_candidate = self._candidate(action, 1, structured=False)
            dev = self._model_records[0]['case'].startswith('dev/')
            if not dev:
                actions.append(action.copy())
            self._last_direct_accepted = dev or len(actions) != 2
            if self._last_direct_accepted:
                self._u += .5
            done = self._u == 10 or not self._last_direct_accepted
            info = dict(projection_calls=0, governor_calls=0, recovery_calls=0,
                        termination='end' if self._u == 10 else 'rejected')
            return obs.copy(), 1. if self._last_direct_accepted else -1000., done, False, info

        def close(self):
            self.closed = True

    def audit(env, geo, x, q):
        assert geo.model == env._model_records[0]['model']
        audits.append(env._model_records[0]['case'])
        return dict(violations=[])

    def teacher(env, geo, state, current, step):
        assert step == 2 and env._u == .5
        env._u += .5
        return (np.zeros(2, np.float32), obs, .01, False, np.array([env._u])), dict(evaluations=1)

    def restore(env, state):
        env._u = float(state[0])
        restores.append(env._u)
        return obs.copy()

    # Run the original one-candidate guard and full rollout against the fake simulator.
    real = historical(dict(gfr11_critic_repair='single_step', gfr22_recovery_imitation='rollout',
                           gfr27_seed_pair='probe'), np=np, audit_motion=audit,
                      unpack_state=restore, feature=kinematics.feature)
    env = Env()
    old.require_memory_limit = old.install_guards = lambda: None
    old.cuda_device = lambda: torch.device('cpu')
    old.dump = dump
    old.make_env = lambda rec: env
    old.pack_state = lambda env: np.array([env._u])
    old.unpack_state, old.probe = restore, real.probe
    old.feature = kinematics.feature
    old.analytic_constraint_matrices = matrices
    old.LocalGeometry, old.single_step = Geometry, real.single_step
    old.query_teacher, old.rollout = teacher, real.rollout
    monkeypatch.setattr(tools, 'gfr27_seed_pair', old)
    pool = pool_root / 'pool/train_pool.json'
    out = tmp_path / 'g42'
    argv = ['train', '--pool', str(pool), '--paired', str(tmp_path / 'paired'),
            '--baseline', str(folder), '--out', str(out)]
    if not smoke:
        monkeypatch.chdir(tmp_path)
        states = Path('outputs/gfr_critic_repair_gpu_20261127_r2/baseline')
        states.mkdir(parents=True)
        for i in (0, 2, 4, 6):
            np.savez(states / f'dev__{i}.npz', states=[[9.]])
        g42.main([*argv, '--steps', '3', '--eval-steps', '1'])
        scores = old.read(out / 'seed_11/eval_00001.json')
        assert len(scores) == 16 and len(actions) == 3 and env.closed
        assert [i for i, r in enumerate(scores) if 'critic_branches' in r] == [0, 2, 4, 6]
        assert all(len(scores[i]['critic_branches']) == 3 for i in (0, 2, 4, 6))
        assert restores == [9.] * 16 + [.5]
        assert all(r['B']['lite_a_infer_count'] == 20 for r in scores)
        assert old.read(out / 'seed_11/status.json')['lite_a_infer_count'] == 320
        return
    g42.main([*argv, '--smoke'])
    root = out / 'smoke/seed_11'
    design = old.read(root / 'design.json')
    assert design['initial_actor'] == old.fingerprint(initial)
    assert design['pool_sha256'] == g41._sha(pool)
    assert (design['actor_features'], design['online_installations'], design['online_cases']) == (170, 32, 127)
    assert design['gamma'] == .99 and design['q_limits'] == [-10.5, 12.]
    assert [design['barrier'][k + '_weight'] for k in ('joint', 'wall', 'speed')] == [.5, .4, .02]
    assert loaded == [case.split('/')[0] for case in design['episode_schedule'][:10]] + ['paired'] * 2
    assert len(actions) == 200 and env.closed
    assert len(audits) == 199 + 40 and audits[-40:] == ['dev/0'] * 20 + ['dev/1'] * 20
    expected = initial(torch.tensor(g42.actor_obs_from_env(obs, SimpleNamespace(extract=no_extract))))
    np.testing.assert_array_equal(actions[0], expected.detach().numpy())
    logs = [json.loads(s) for s in (root / 'learning.jsonl').read_text().splitlines()]
    assert [(r['student_steps'], r['unique_installs_visited'], r['unique_cases_visited'])
            for r in logs] == [(1, 1, 1), (100, 5, 5), (200, 10, 10)]
    assert all(math.isfinite(x) for r in logs for x in r.values() if isinstance(x, float))
    status = old.read(root / 'status.json')
    assert status['phase'] == 'finished' and status['updates_each'] == 200
    assert status['takeovers'] == status['failures'] == status['handbacks'] == 1
    scores = old.read(root / 'eval_00200.json')
    assert [r['case'] for r in scores] == ['dev/0', 'dev/1']
    assert all(r['B']['accepted'] == 20 and r['B']['full_task_complete'] for r in scores)
    for stats, count in [(status, 40), (scores[0]['B'], 20), (scores[1]['B'], 20)]:
        assert stats['lite_a_infer_count'] == count
        for key in ('lite_a_infer_ms_mean', 'lite_a_infer_ms_p95'):
            assert 0 < stats[key] < math.inf
    for name, n in [('student', 200), ('teacher', 1)]:
        with np.load(root / f'{name}_00200.npz') as bank:
            assert bank['obs'].shape == (n, 253)
            assert all(np.isfinite(bank[k]).all() for k in bank.files)
    saved = torch.load(root / 'B_00200.pt', map_location='cpu', weights_only=True)
    sac = torch.load(root / 'SAC_00200.pt', map_location='cpu', weights_only=True)
    initial.load_state_dict(saved['state_dict'], strict=True)
    assert old.fingerprint(initial) != design['initial_actor']
    assert all(torch.equal(v, sac['actor'][k]) for k, v in initial.state_dict().items())
    assert all(torch.isfinite(v).all() for part in ('actor', 'critics', 'target') for v in sac[part].values())


def test_four_way_report(tmp_path):
    out, g41_dir, g40_dir, base = (tmp_path / name for name in ('new', 'g41', 'g40', 'g27'))
    argv = ['report', '--out', str(out), '--gfr41', str(g41_dir), '--gfr40', str(g40_dir),
            '--baseline', str(base)]
    for folder, count, offsets in [(out, 4, [0] * 16), (g41_dir, 3, [-2] * 9 + [0] * 4 + [1] * 3),
                                   (g40_dir, 2, [-1] * 5 + [0] * 3 + [3] * 8), (base, 1, [-4] * 16)]:
        rows = []
        for i, delta in enumerate(offsets):
            accepted = 100 + i + delta
            candidate = dict(joint_limit_margin_rad=-.0001 if i % 4 in (0, 2) else .01,
                             d_actual_m=.0049 if i % 4 in (1, 2) else .006)
            score = dict(accepted=accepted, full_task_complete=i < count,
                         first_rejection=None if i < count else accepted + 1,
                         rejected_candidate=None if i < count else candidate)
            rows.append(dict(case=f'case_{i}', B=score, A={}))
        for seed in (11, 23, 47):
            root = folder / f'seed_{seed}'
            root.mkdir(parents=True)
            for step in (10000, 20000, 40000):
                dump(root / f'eval_{step}.json', rows if folder == out else rows[::-1])
    g42.main(argv)
    report = (out / 'report.md').read_text()
    assert 'GFR42 完成/16 | GFR41 完成/16 | GFR40 完成/16 | GFR27 B 完成/16' in report
    for step in (10000, 20000, 40000):
        for seed in (11, 23, 47):
            assert f'| {step} | {seed} | 4 | 3 | 2 | 1 | 9 | 4 | 3 | +2.0 | 5 | 3 | 8 | -1.5 | 16 | 0 | 0 | +4.0 |' in report
        assert f'| {step} | GFR42 | 48 | 36 | 9 | 9 | 9 | 9 |' in report
        assert f'| {step} | GFR41 | 48 | 39 | 9 | 9 | 9 | 12 |' in report
    assert report.count('| case_2 | 终点 | 终点 | 102 | 99 |') == 3
    assert report.count('| case_15 | 116 | 117 | 119 | 112 |') == 3
    path = g41_dir / 'seed_11/eval_10000.json'
    data = json.loads(path.read_text())
    data[0]['case'] = 'wrong'
    dump(path, data)
    with pytest.raises(ValueError, match='Mismatched cases'):
        g42.main(argv)


def test_default_protocol_and_isolation():
    args = g42.arguments(['train'])
    assert args.steps == 40000 and args.eval_steps == [10000, 20000, 40000]
    assert args.pool == g41.OUTPUT / 'pool/train_pool.json' and args.paired == g41.PAIRED
    assert args.baseline == g40.BASELINE and args.out == Path('outputs/gfr42_lite_a_40k')
    for command in ('train', 'report'):
        for reference in (g40.BASELINE, g40.OUTPUT, g41.OUTPUT, g41.PAIRED):
            with pytest.raises(SystemExit):
                g42.arguments([command, '--out', str(reference / 'new')])
