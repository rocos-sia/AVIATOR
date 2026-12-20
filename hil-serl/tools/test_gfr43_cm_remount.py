"""CPU-only GFR43 checks. Synthetic simulator boundary, real learner and benchmark loader."""
from collections import Counter
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import torch

import tools
from tools import gfr41_diverse_env_sac as g41
from tools import gfr42_eval_benchmark as benchmark
from tools import gfr43_cm_remount_sac as g43
from tools.test_gfr39_smooth_barrier import historical
from tools.test_gfr40_bounded_reg import baseline, seeded_cpu
from tools.test_gfr41_diverse_env import dump, paths, prepared
from tools.test_gfr42_lite_a import matrices, observation


def test_scales_and_59_sigma_regression():
    np.testing.assert_array_equal(g43.tier_scales()['1x'], benchmark.SCALES)
    for cm in (.5, 1., 1.5, 2.):
        scales = g43.cm_scales(cm)
        assert scales.shape == (26,)
        np.testing.assert_allclose(scales[:3], .01 * cm)
        np.testing.assert_allclose(np.rad2deg(scales[3:6]), .5 * cm)
        bases = scales[6:18].reshape(2, 6)
        np.testing.assert_allclose(bases[:, :3], .001 * cm)
        np.testing.assert_allclose(np.rad2deg(bases[:, 3:]), .2 * cm)
        grips = np.rad2deg(scales[18:].reshape(2, 4))
        np.testing.assert_allclose(grips[:, 0], .5 * cm)
        np.testing.assert_allclose(grips[:, 1:], .2 * cm)

    mean = np.linspace(-.2, .2, 128)
    scale = np.linspace(.05, .23, 128)
    # GFR2 expresses translation in 5 mm units. A 2 cm offset is 4 units.
    scale[40] = 4 / 59
    offsets = np.repeat([-.1, .1, -1, 1, -2, 2, -3, 3, -4, 4], [8, 8] + [4] * 8)
    starts = np.tile(mean[40:64], (len(offsets), 1))
    starts[:, 0] += offsets
    starts[:, 1] += offsets * .5 + .2
    before = [v.copy() for v in (mean, scale, starts)]
    wide_mean, wide_scale, peak = g43.compute_wide_normalization(mean, scale, starts)
    assert np.max(abs((starts[:, 0] - mean[40]) / scale[40])) == pytest.approx(59.)
    normalized = (starts - wide_mean[40:64]) / wide_scale[40:64]
    assert np.max(abs(normalized)) == pytest.approx(peak)
    assert peak < 5 and np.max(abs(normalized[:16])) < .25
    np.testing.assert_allclose(wide_mean[40:64], .5 * (mean[40:64] + starts.mean(0)))
    np.testing.assert_allclose(wide_scale[40:64], np.maximum(scale[40:64], np.maximum(.05, starts.std(0))))
    for block in (slice(0, 40), slice(64, 128)):
        np.testing.assert_array_equal(wide_mean[block], mean[block])
        np.testing.assert_array_equal(wide_scale[block], scale[block])
    for v, original in zip((mean, scale, starts), before):
        np.testing.assert_array_equal(v, original)
    for bad in (np.empty((0, 24)), np.full((1, 24), np.nan), np.zeros((3, 128))):
        with pytest.raises(ValueError):
            g43.compute_wide_normalization(mean, scale, bad)


def test_stratified_matching_and_filtered_starts():
    allocation = g41.allocate_trajectories(paths(), extra_installs=40)
    records = [dict(tier=tier, model=m, trajectory_signature=p.name, case=f'{m}/{p.stem}')
               for tier, (m, group) in zip(g43.INSTALL_TIERS, allocation.items()) for p in group]
    for seed in (11, 23, 47):
        order = g43.stratified_episode_schedule(records, seed)
        assert order == g43.stratified_episode_schedule(records, seed)
        assert Counter(r['case'] for r in order) == Counter(r['case'] for r in records)
        assert [r['tier'] for r in order[:160]] == list(g43.TIERS) * 32
        for key in ('model', 'trajectory_signature'):
            assert len({r[key] for r in order[:30]}) == 30
    assert order != g43.stratified_episode_schedule(records, 11)
    with pytest.raises(ValueError, match='30 distinct'):
        g43.stratified_episode_schedule(records[:-12], 11)


@pytest.mark.parametrize('width,std', [(128, .05), (170, .05), (128, .02), (170, 0.)])
def test_jitter_exact_units_and_clean_tail(width, std):
    obs = torch.randn(256, 170, dtype=torch.float64)
    scale = torch.linspace(.05, 3., width, dtype=obs.dtype)
    scale[40:64] = 2.
    before = obs.clone()
    rng = torch.get_rng_state()
    noisy = g43.jitter_cm_obs(obs, scale) if std == .05 else g43.jitter_cm_obs(obs, scale, std)
    torch.set_rng_state(rng)
    noise = torch.randn_like(obs[:, :128])
    for block, amplitude in [(slice(40), .01), (slice(40, 64), std), (slice(64, 100), .01)]:
        expected = noise[:, block] * scale[block] * amplitude
        torch.testing.assert_close(noisy[:, block] - obs[:, block], expected, rtol=0, atol=1e-15)
    assert torch.equal(obs, before) and torch.equal(noisy[:, 100:], obs[:, 100:])


def test_cosine_before_first_and_last_updates(baseline):
    old, folder = baseline
    learner = g43.load_training(old, folder, 'cpu', 11, np.zeros(128), np.ones(128))[0]
    for step, fraction in [(1, 1.), (51, .55), (101, .1)]:
        pair = g43.set_learning_rates(learner, step, 101, .1)
        for optimizer, lr, initial in zip((learner.actor_opt, learner.q_opt), pair, (1e-4, 3e-4)):
            assert lr == pytest.approx(initial * fraction, abs=1e-15)
            assert all(g['lr'] == lr for g in optimizer.param_groups)
        assert learner.alpha_opt.param_groups[0]['lr'] == 1e-4
    for lr in (1e-4, 3e-4):
        assert g43.cosine_lr(1, 60000, lr) == lr
        assert g43.cosine_lr(60000, 60000, lr) == .1 * lr
        assert g43.cosine_lr(1, 1, lr) == lr
        assert np.all(np.diff([g43.cosine_lr(i, 200, lr) for i in range(1, 201)]) < 0)


def test_checkpoint_wide_buffers_and_benchmark(baseline, tmp_path):
    old, folder = baseline
    mean, scale = torch.zeros(128), torch.ones(128)
    mean[40:64] = .25
    scale[40:64] = 2.
    learner = g43.load_training(old, folder, 'cpu', 11, mean, scale)[0]
    for q in (*learner.qs, *learner.targets):
        assert torch.equal(q.base.base.mean, mean) and torch.equal(q.base.base.scale, scale)
    g43.checkpoint(tmp_path, 200, learner, old.Bank(1, 'cpu'), old.Bank(1, 'cpu'))
    path = tmp_path / 'B_00200.pt'
    data = torch.load(path, map_location='cpu', weights_only=True)
    data.pop('state_dict')
    assert data == dict(actor_dim=170, margin_scale=.005, drift_scale=.002)
    actor = benchmark.load_actor(path, 'cpu')
    assert torch.equal(actor.mean[:128], mean) and torch.equal(actor.scale[:128], scale)
    assert (actor.mean[128:] == 0).all() and (actor.scale[128:] == 1).all()
    x = torch.randn(8, 170)
    assert torch.equal(learner.actor(x), actor(x))


def installation(rec):
    i = int(Path(rec['model']).stem.split('_')[-1])
    return (-1 if i % 2 else 1) * (.1 if i < 16 else (i // 8 - 1))


@pytest.fixture
def cm_pool(prepared, baseline, tmp_path, monkeypatch):
    _, _, g2 = prepared
    _, folder = baseline
    monkeypatch.chdir(tmp_path)
    train = tmp_path / 'hil-serl/data/aviator/trajectory_source/trajs/rl_train'
    extras = [g43.EXTRA, tmp_path / 'additional.json']
    for path, i in zip(extras, (2, 399)):
        path.parent.mkdir(parents=True, exist_ok=True)
        signature = g2.trajectory_signature(train / f'traj_{i:04d}.npz')
        if path == g43.EXTRA:
            dump(path, dict(records=[dict(geometry_signature=f'bench{i}', trajectory_signature=signature,
                                          valid=False)]))
        else:
            dump(path, dict(geometry_signatures=[f'bench{i}'], trajectory_signatures=[signature]))

    def reset(env, **kwargs):
        obs = observation()
        obs[40:64] = installation(env._model_records[0])
        return obs, {}

    monkeypatch.setattr(g2.SharedProposalEnv, 'reset', reset)
    out = tmp_path / 'g43'
    args = ['--out', str(out), '--paired', str(tmp_path / 'paired'), '--baseline', str(folder)]
    pool = g43.main(['prepare', *args, '--original', str(tmp_path / 'original'),
                     '--extra-exclude', str(extras[1])])
    assert pool == json.loads((out / 'pool/train_pool.json').read_text())
    return out, args, pool


def test_prepare_disjoint_all_candidates_and_integrity(cm_pool, tmp_path):
    out, argv, pool = cm_pool
    stats = pool['stats']
    assert stats['candidates'] == 192 and stats['valid'] == 191
    assert stats['invalid_cases'] == [pool['invalid_records'][0]['case']]
    assert stats['invalid_cases'][0].startswith('train_30/')
    assert stats['tier_installs'] == dict(zip(g43.TIERS, (16, 8, 8, 8, 8)))
    assert len(pool['parameters']) == 40
    for tier, theta in zip(g43.INSTALL_TIERS[8:], pool['parameters']):
        assert np.all(np.abs(theta) <= g43.tier_scales()[tier])
    all_rows = pool['records'] + pool['invalid_records']
    assert len({r['geometry_signature'] for r in all_rows}) == 48
    assert {'bench2', 'bench399'} <= set(pool['excluded_signatures']['geometry_signature'])
    names = Counter(Path(r['trajectory_path']).stem for r in all_rows)
    assert names.pop('traj_0000') == names.pop('traj_0001') == 8
    assert len(names) == 176 and set(names.values()) == {1}
    assert not set(names).intersection({'traj_0002', 'traj_0040', 'traj_0041', 'traj_0399'})
    for i, model in enumerate(pool['models']):
        rows = [r for r in all_rows if r['model'] == model]
        assert len(rows) == 4 and {r['tier'] for r in rows} == {g43.INSTALL_TIERS[i]}
        if i < 8:
            assert Path(model).is_relative_to(tmp_path / 'original')
            assert [Path(r['trajectory_path']).stem for r in rows[:2]] == ['traj_0000', 'traj_0001']
        else:
            assert Path(model).parent == out / 'pool'
    starts = np.array([installation(r) for r in pool['records']])
    np.testing.assert_allclose(pool['wide_mean'][40:64], .5 * starts.mean(), atol=1e-8)
    np.testing.assert_allclose(pool['wide_scale'][40:64], starts.std())
    assert pool['pool_install_abs_max'] == pytest.approx(np.max(abs(starts - .5 * starts.mean())) / starts.std())
    args = g43.arguments(['train', *argv])
    order, _ = g43.training_pool(args)
    assert len(order) == 191
    for key in g41.SIGNATURES:
        rec = pool['invalid_records'][0]
        original = rec[key]
        rec[key] = pool['excluded_signatures'][key][0]
        dump(args.pool, pool)
        with pytest.raises(ValueError, match=key):
            g43.training_pool(args)
        rec[key] = original
    dump(args.pool, pool)
    demo = args.baseline / 'demonstrations.npz'
    original = demo.read_bytes()
    demo.write_bytes(b'changed')
    with pytest.raises(ValueError, match='Demonstrations have changed'):
        g43.training_pool(args)
    demo.write_bytes(original)
    dump(g43.EXTRA, [])
    with pytest.raises(ValueError, match='input changed'):
        g43.training_pool(args)


def test_smoke_train_eval_and_report(cm_pool, baseline, monkeypatch):
    out, argv, pool = cm_pool
    old, _ = baseline
    visits = []

    class Env:
        _traj = {'x': np.arange(11)}
        dt, traj_dt = .005, .01
        closed = False

        def reset(self, **kwargs):
            rec = self._model_records[0]
            self.obs = observation()
            self.obs[100:128] = .02 / np.pi
            if 'tier' in rec:
                self.obs[40:64] = installation(rec)
                visits.append(rec['tier'])
            self._x, self._q, self._u = self.obs[:2], self.obs[4:18], 0.
            return self.obs.copy(), {}

        def _candidate(self, action):
            assert np.isfinite(action).all()
            return dict(joint_limit_margin_rad=.02, d_actual_m=.011)

        def step(self, action):
            self._last_direct_candidate = self._candidate(action)
            self._last_direct_accepted = True
            self._u += .5
            info = dict(projection_calls=0, governor_calls=0, recovery_calls=0, termination='end')
            return self.obs.copy(), 1., self._u == 10., False, info

        def close(self):
            self.closed = True

    def audit(env, geo, x, q):
        assert geo.model == env._model_records[0]['model']
        return dict(violations=[])

    real = historical(dict(gfr11_critic_repair='single_step', gfr22_recovery_imitation='rollout',
                           gfr27_seed_pair='feature'), np=np, audit_motion=audit,
                      analytic_constraint_matrices=matrices)
    env = Env()
    old.require_memory_limit = old.install_guards = lambda: None
    old.cuda_device = lambda: torch.device('cpu')
    old.dump, old.make_env = dump, lambda rec: env
    old.pack_state = lambda env: np.array([env._u])
    old.feature, old.analytic_constraint_matrices = real.feature, matrices
    old.LocalGeometry = lambda model: SimpleNamespace(
        model=model, extract=lambda obs: (np.tile([6., 0., .1, .1, 0.], 8), None))
    old.single_step, old.rollout = real.single_step, real.rollout
    monkeypatch.setattr(tools, 'gfr27_seed_pair', old, raising=False)

    g43.main(['train', *argv, '--smoke'])
    root = out / 'smoke/seed_11'
    assert env.closed and visits == list(g43.TIERS) * 2
    logs = [json.loads(line) for line in (root / 'learning.jsonl').read_text().splitlines()]
    assert [(r['student_steps'], r['tier'], r['unique_tiers_visited'], r['unique_installs_visited'])
            for r in logs] == [(1, '1x', 1, 1), (100, 'cm2.0', 5, 5), (200, 'cm2.0', 5, 10)]
    for row in logs:
        for key, lr in [('actor_lr', 1e-4), ('critic_lr', 3e-4)]:
            assert row[key] == g43.cosine_lr(row['student_steps'], 200, lr)
        assert np.isfinite(row['q_loss']) and np.isfinite(row['policy_loss'])
    status = old.read(root / 'status.json')
    assert status['phase'] == 'finished' and status['updates_each'] == 200
    eval_rows = old.read(root / 'eval_00200.json')
    assert [r['case'] for r in eval_rows] == ['dev/0', 'dev/1']
    assert all(r['B']['full_task_complete'] and r['B']['lite_a_infer_count'] == 20 for r in eval_rows)
    actor = benchmark.load_actor(root / 'B_00200.pt', 'cpu')
    assert old.fingerprint(actor) != old.read(root / 'design.json')['initial_actor']
    state = torch.load(root / 'SAC_00200.pt', map_location='cpu', weights_only=True)
    for name in ('mean', 'scale'):
        expected = torch.tensor(pool['wide_' + name], dtype=torch.float32)
        assert torch.equal(getattr(actor, name)[:128], expected)
        for heads in ('critics', 'target'):
            for i in range(2):
                assert torch.equal(state[heads][f'{i}.base.base.{name}'], expected)
    with np.load(root / 'student_00200.npz') as bank:
        assert bank['obs'].shape == (200, 253)
        order = g43.stratified_episode_schedule(pool['records'], 11)
        expected = np.array([installation(r) for r in order[:10]], np.float32)
        np.testing.assert_array_equal(bank['obs'][::20, 40], expected)
    g43.main(['report', '--out', str(out)])
    report = (out / 'report.md').read_text()
    assert 'Smoke' in report and '| 200 | 11 | 2/2 | 100.00%' in report


def test_paired_40k_and_standalone_60k(tmp_path):
    out, g42, g41_dir, base = [tmp_path / k for k in ('new', '42', '41', '27')]
    args = ['report', '--out', str(out), '--gfr42', str(g42), '--gfr41', str(g41_dir),
            '--baseline', str(base)]
    for folder, count, delta in [(out, 12, 0), (g42, 10, -2), (g41_dir, 8, 0), (base, 5, 3)]:
        root = folder / 'seed_11'
        root.mkdir(parents=True)
        rows = []
        for i in range(16):
            candidate = dict(joint_limit_margin_rad=-.001 if i % 4 in (0, 2) else .02,
                             d_actual_m=.004 if i % 4 in (1, 2) else .02)
            score = dict(accepted=100 + i + delta, full_task_complete=i < count,
                         rejected_candidate=None if i < count else candidate)
            rows.append(dict(case=f'dev/{i}', B=score))
        for step in (g43.MILESTONES if folder == out else (40000,)):
            dump(root / f'eval_{step}.json', rows if folder == out else rows[::-1])
    g43.main(args)
    report = (out / 'report.md').read_text()
    assert 'GFR43 完成/16 | GFR42 完成/16 | GFR41 完成/16 | GFR27 B 完成/16' in report
    assert '| 40000 | 11 | 12 | 10 | 8 | 5 | 16 | 0 | 0 | +2.0 | 0 | 16 | 0 | +0.0 | 0 | 0 | 16 | -3.0 |' in report
    for step in g43.MILESTONES:
        assert f'| {step} | 11 | 12/16 | 75.00% | 1 | 1 | 1 | 1 |' in report
    path = g42 / 'seed_11/eval_40000.json'
    rows = json.loads(path.read_text())
    rows[0]['case'] = 'wrong'
    dump(path, rows)
    with pytest.raises(ValueError, match='Mismatched cases'):
        g43.main(args)


def test_protocol_and_output_isolation():
    args = g43.arguments(['train'])
    assert args.out == Path('outputs/gfr43_cm_remount_60k') and args.pool == args.out / 'pool/train_pool.json'
    assert args.steps == 60000 and args.eval_steps == [20000, 40000, 60000]
    assert args.install_noise_std == .05 and args.min_lr_ratio == .1
    for command in ('prepare', 'train', 'report'):
        for folder in (g43.g40.BASELINE, g41.OUTPUT, g43.g42.OUTPUT, g41.PAIRED, g43.EXTRA.parent):
            with pytest.raises(SystemExit):
                g43.arguments([command, '--out', str(folder / 'new')])
    for flag, value in [('--steps', '0'), ('--eval-steps', '60001'), ('--min-lr-ratio', '1.1'),
                        ('--install-noise-std', 'nan')]:
        with pytest.raises(SystemExit):
            g43.arguments(['train', flag, value])
