"""CPU-only GFR40 checks. No simulator imports or external datasets."""
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest
import torch
from torch import nn

from tools import gfr40_bounded_reg_sac as g40
from tools.test_gfr39_smooth_barrier import historical, isolated, states


@pytest.fixture(autouse=True)
def seeded_cpu():
    threads, rng = torch.get_num_threads(), np.random.get_state()
    try:
        torch.set_num_threads(1)
        with torch.random.fork_rng(devices=[]):
            torch.random.default_generator.manual_seed(123)
            yield
    finally:
        torch.set_num_threads(threads)
        np.random.set_state(rng)


class Raw(nn.Module):
    def forward(self, obs, action):
        return obs[:, :1]


@pytest.mark.parametrize('dtype', [torch.float32, torch.float64])
def test_bound_center_slope_and_saturation(dtype):
    x = states(5).to(dtype)
    x[:, 0] = torch.tensor([-1e4, -2., .75, 6., 1e4])
    x.requires_grad_()
    a = x.new_zeros((len(x), 2))
    q = g40.BoundedScheduledCritic(Raw())
    values = q(x, a).ravel()
    assert ((values > -10.5) & (values < 12.)).all()
    assert torch.all(values.diff() > 0)
    assert values[2].item() == .75
    grad = torch.autograd.grad(values.sum(), x)[0][:, 0]
    assert grad[2].item() == 1. and torch.isfinite(grad).all()
    torch.testing.assert_close(values[1:4], .75 + 11.25 * torch.tanh((x[1:4, 0] - .75) / 11.25))
    assert torch.equal(g40.actor_bounded_q(q, x, a).ravel(), values)


def test_schedule_bounds_only_continuation_before_mixing():
    x = states(4)
    x[:, 0] = 1e4
    x[0, 39] = .99  # known terminal success
    x[1, 129] = -8.  # rejected
    x[2, 129] = -6.  # both gates at half
    x[3, 129] = -5.5  # sharp TD gate open, actor gate 75% open
    a = x.new_zeros(4, 2)
    q = g40.BoundedScheduledCritic(Raw())
    reject, goal = -10.0001, 1.0999
    mid = (reject + 12) / 2
    torch.testing.assert_close(q(x, a).ravel(), x.new_tensor([goal, reject, mid, 12]))
    torch.testing.assert_close(g40.actor_bounded_q(q, x, a).ravel(),
                               x.new_tensor([goal, reject, mid, .25 * reject + 9]))


@pytest.mark.parametrize('gamma', [.99, .4])
def test_td_target_clamps_and_masks_terminals(gamma):
    x = states(7)
    x[:, 0] = torch.tensor([-1e4, 1e4, 2., 1e4, -1e4, 1., -1.])
    a = x.new_zeros(len(x), 2)
    logp = x.new_tensor([0., 0., -2., 0., 0., -1e6, 1e6])[:, None]
    reward = x.new_tensor([-1e4, 1e4, .5, 1., -10., 0., 0.])[:, None]
    terminal = x.new_tensor([0, 0, 0, 1, 1, 0, 0])[:, None]
    alpha = x.new_tensor(math.log(.1), requires_grad=True)
    q = g40.BoundedScheduledCritic(Raw())
    other = lambda obs, act: q(obs, act) - .5
    kwargs = {} if gamma == .99 else {'gamma': gamma}
    y = g40.td_target([q, other], x, a, logp, alpha, reward, terminal, **kwargs)
    assert not y.requires_grad and y.shape == reward.shape
    assert (y >= -10.5).all() and (y <= 12.).all()
    assert torch.equal(y[3:5], reward[3:5])
    expected = .5 + gamma * (.75 + 11.25 * math.tanh(1.25 / 11.25) - .5 + .2)
    torch.testing.assert_close(y.ravel(), x.new_tensor([-10.5, 12., expected, 1., -10., 12., -10.5]))


@pytest.mark.parametrize('kind,width', [('joint', .002), ('wall', .001), ('speed', .05)])
@pytest.mark.parametrize('fraction', [-.5, -1e-4, 1e-4, .5])
def test_actor_gate_gradient(kind, width, fraction):
    x, a, normal = isolated(kind, 1, fraction * width)
    x[:, 0] = .75
    q = g40.BoundedScheduledCritic(Raw())
    value = g40.actor_bounded_q(q, x, a)
    grad = torch.autograd.grad(value.sum(), a)[0]
    p = .5 + .5 * fraction
    cost = .0001 * (1 + a.square().sum())
    expected = (.75 + 10 + cost) * .5 / width * normal - (1 - p) * .0002 * a
    assert torch.isfinite(grad).all() and grad.norm() < 200
    torch.testing.assert_close(grad, expected, rtol=1e-8, atol=1e-8)


@pytest.mark.parametrize('install,state', [(.25, .01), (.25, 0.), (0., .01), (0., 0.)])
def test_jitter_masks_scales_and_no_mutation(install, state):
    obs = torch.randn(64, 128, dtype=torch.float64)
    scale = torch.linspace(.01, 3., 128, dtype=obs.dtype)
    scale[[0, 42, 127]] = 0
    scale[[39, 63, 64]] = 1e-6
    before, original_scale = obs.clone(), scale.clone()
    rng = torch.get_rng_state()
    noisy = g40.jitter_actor_obs(obs, scale, install, state)
    assert torch.equal(obs, before) and torch.equal(scale, original_scale)
    if install == state == 0:
        assert torch.equal(rng, torch.get_rng_state()) and torch.equal(noisy, obs)
    torch.set_rng_state(rng)
    noise = torch.randn_like(obs) * scale
    noise[:, scale <= 1e-6] = 0.
    noise[:, :40] *= state
    noise[:, 40:64] *= install
    noise[:, 64:] *= state
    torch.testing.assert_close(noisy, obs + noise, rtol=0, atol=1e-15)
    assert torch.equal(noisy[:, scale <= 1e-6], obs[:, scale <= 1e-6])


def test_constant_install_features_survive_scale_floor():
    x = states(8)
    x[:, 40:62] = torch.arange(8)[:, None] * .001
    scale = torch.full((128,), .05)
    jitter_scale = g40.observation_scales(x, scale)
    assert torch.equal(jitter_scale[40:62], scale[40:62])
    assert not jitter_scale[62:64].any()
    assert (scale == .05).all()


def test_adamw_groups():
    model = nn.Sequential(nn.Linear(5, 4), nn.LayerNorm(4), nn.Linear(4, 2), nn.LayerNorm((2, 2)))
    groups = g40.actor_param_groups(model, .004)
    ids = [id(p) for group in groups for p in group['params']]
    assert len(ids) == len(set(ids)) == len(list(model.parameters()))
    decay = {id(p): group['weight_decay'] for group in groups for p in group['params']}
    for name, p in model.named_parameters():
        assert decay[id(p)] == (.004 if name in ('0.weight', '2.weight') else 0.)


@pytest.fixture
def baseline(tmp_path):
    # GFR39's source loader extracts only the torch definitions from historical
    # modules whose top-level imports would otherwise require the simulator.
    old = historical(dict(gfr2_train_shared_bc='Actor', gfr3_sac='GaussianActor Critic',
                          gfr3_train_sac_demo='fingerprint',
                          gfr14_collision_features='action_features GeometricCritic',
                          gfr19_continuation_fit='JointCritic', gfr20_structured_advantage='ScheduledCritic',
                          gfr27_seed_pair='Bank init_pair combine select'), np=np)
    old.read = lambda path: json.loads(path.read_text())
    root = tmp_path / 'baseline'
    root.mkdir()
    mean, scale = np.zeros(128, np.float32), np.ones(128, np.float32)
    torch.manual_seed(11)
    preflight = dict(matched_random_actor_hash={'11': old.fingerprint(old.GaussianActor(mean, scale))})
    (root / 'preflight.json').write_text(json.dumps(preflight))
    x = states(128).float()
    x[:, 128], x[:, 130] = 1., 1.
    x[:, 40:62] = (torch.arange(128) % 8)[:, None] * .01
    x[0, 129] = -3.
    a = torch.full((128, 2), .1)
    r, t = torch.full((128, 1), .01), torch.zeros(128, 1)
    r[0], r[1], t[:2] = -10., 1., 1.
    np.savez(root / 'demonstrations.npz', obs=x, nxt=x + .001, act=a, reward=r, term=t,
             mean=mean, scale=scale, source=np.arange(128) % 3)
    np.savez(root / 'terminal_fit.npz', obs=x[:1], act=a[:1], reward=r[:1])
    return old, root


def test_preflight_rejects_wrong_actor(baseline):
    old, root = baseline
    (root / 'preflight.json').write_text(json.dumps(dict(matched_random_actor_hash={'11': 'wrong'})))
    with pytest.raises((AssertionError, ValueError)):
        g40.load_training(old, root, 'cpu', 11)


def test_update_uses_exact_physics_and_clean_targets(baseline, monkeypatch):
    old, root = baseline
    learner, demo, _, fit, anchors = g40.load_training(old, root, 'cpu', 11)
    actor, qs, targets, actor_opt, q_opt, *_ = learner
    pair = old.init_pair(np.zeros(128, np.float32), np.ones(128, np.float32), 'cpu', 11,
                         old.read(root / 'preflight.json'))
    for new, reference in zip((actor, qs, targets), pair[1:4]):
        assert new.state_dict().keys() == reference.state_dict().keys()
        assert old.fingerprint(new) == old.fingerprint(reference)
    assert isinstance(actor_opt, torch.optim.AdamW)
    assert [g['weight_decay'] for g in actor_opt.param_groups] == [.001, 0.]
    assert {id(p) for p in qs.parameters()} == {id(p) for p in q_opt.param_groups[0]['params']}
    assert all(isinstance(q, g40.BoundedScheduledCritic) for q in (*qs, *targets))
    bank = old.Bank(128, 'cpu')
    bank.size = 128
    for dst, src in zip(bank.rows, demo):
        dst.copy_(src)
    originals = [x.clone() for x in demo]
    monkeypatch.setattr(bank, 'draw', lambda count: bank.rows)
    x, _, _, nxt, _ = [torch.cat([v, v]) for v in originals]
    samples, means, physics = [], [], []
    sample = actor.sample

    def capture_sample(obs):
        samples.append(obs.clone())
        return sample(obs)

    monkeypatch.setattr(actor, 'sample', capture_sample)
    actor.register_forward_pre_hook(lambda _, args: means.append(args[0].clone()))
    for q in (*qs, *targets):
        q.base.register_forward_pre_hook(lambda _, args: physics.append(args[0].clone()))

    class CheckedBarrier(g40.SmoothBarrier):
        def __call__(self, features, action, diagnostics=False):
            assert torch.equal(features, x)
            return super().__call__(features, action, diagnostics)

    metrics = g40.update(old, learner, demo, bank, fit, anchors, [0], CheckedBarrier(), logging=True)
    assert all(math.isfinite(v) for v in metrics.values())
    assert -10.5 < metrics['q_min'] <= metrics['q_mean'] <= metrics['q_max'] < 12.
    assert metrics['grad_norm_barrier'] > 0 and metrics['actor_weight_l2'] > 0
    assert all(old.fingerprint(new) != old.fingerprint(ref)
               for new, ref in zip((actor, qs, targets), pair[1:4]))
    assert all(p.requires_grad for p in qs.parameters())
    assert not any(p.requires_grad for p in targets.parameters())
    assert torch.equal(samples[0], nxt[:, :128])
    for noisy, clean in [(samples[1], x[:, :128]), (means[0], originals[0][:, :128])]:
        assert all(not torch.equal(noisy[:, s], clean[:, s])
                   for s in (slice(40), slice(40, 64), slice(64, 128)))
    full = [features for features in physics if len(features) == 256]
    assert len(full) == 6
    for actual, expected in zip(full, [nxt, nxt, x, x, x, x]):
        assert torch.equal(actual, expected[:, :252])
    for a, b, original in zip(demo, bank.rows, originals):
        assert torch.equal(a, original) and torch.equal(b, original)


def test_cli():
    args = g40.arguments(['train', '--seed', '47'])
    assert args.steps == 40000 and args.eval_steps == [10000, 20000, 40000]
    assert (args.gamma, args.actor_weight_decay, args.install_noise_std, args.state_noise_std) == (
        .99, .001, .25, .01)
    assert (args.joint_weight, args.wall_weight, args.speed_weight) == (.5, .4, .02)
    args = g40.arguments(['train', '--steps', '300', '--eval-steps', '300', '100',
                          '--gamma', '.9', '--install-noise-std', '0', '--actor-weight-decay', '.002'])
    assert args.eval_steps == [100, 300] and args.gamma == .9
    assert args.install_noise_std == 0 and args.actor_weight_decay == .002
    for option, invalid in [('--gamma', '1.1'), ('--state-noise-std', '-.1'),
                            ('--install-noise-std', 'inf'), ('--actor-weight-decay', 'nan')]:
        with pytest.raises(SystemExit):
            g40.arguments(['train', option, invalid])


def test_smoke_training_logs_and_rollout(baseline, tmp_path, monkeypatch):
    """Exercise all 200 updates and file outputs with a one-step synthetic env."""
    import tools

    old, root = baseline
    args = g40.arguments(['train', '--out', str(tmp_path / 'out'), '--smoke',
                          '--paired', str(tmp_path), '--baseline', str(root)])
    assert args.steps == 200 and args.eval_steps == [200]
    model = 'test'
    records = [dict(case=f'dev/{i}', valid=True, model=model, true_model=model) for i in range(16)]
    (tmp_path / 'records.json').write_text(json.dumps(records))
    x = states(1).float()[0].numpy()
    obs = x[:128].copy()
    initial = g40.load_training(old, root, 'cpu', 11)[0].actor
    expected = initial(torch.from_numpy(obs)).detach().numpy()
    actions = []

    def step(env, geo, act):
        actions.append(act.copy())
        return obs, 1., True, {}, True

    old.require_memory_limit = old.install_guards = lambda: None
    old.cuda_device = lambda: torch.device('cpu')
    old.dump = lambda path, value: path.write_text(json.dumps(value, allow_nan=False))
    old.training_records = lambda args: records
    old.make_env = lambda rec: SimpleNamespace(reset=lambda **kw: (obs, {}), close=lambda: None,
                                              _traj={'x': [0, 1]})
    old.feature = lambda *args: x
    old.pack_state = lambda env: obs
    old.LocalGeometry = lambda model: object()
    old.single_step = step
    old.rollout = lambda env, geo, actor, device: dict(accepted=1, full_task_complete=True, first_rejection=None)
    monkeypatch.setattr(tools, 'gfr27_seed_pair', old, raising=False)
    monkeypatch.setattr(torch.cuda, 'get_device_name', lambda: 'cpu')
    fork = torch.random.fork_rng
    monkeypatch.setattr(torch.random, 'fork_rng', lambda devices: fork(devices=[]))
    g40.train(args)
    assert len(actions) == 200
    np.testing.assert_array_equal(actions[0], expected)
    out = args.out / 'smoke' / 'seed_11'
    design = old.read(out / 'design.json')
    assert design['unique_installations'] == 8 and design['active_install_dims'] == 22
    assert [r['case'] for r in old.read(out / 'eval_00200.json')] == ['dev/0', 'dev/1']
    assert (out / 'SAC_00200.pt').is_file()
    with np.load(out / 'student_00200.npz') as bank:
        np.testing.assert_array_equal(bank['obs'], np.tile(x, (200, 1)))
    lines = [json.loads(line) for line in (out / 'learning.jsonl').read_text().splitlines()]
    assert [row['student_steps'] for row in lines] == [1, 100, 200]
    fields = set('q_loss q_mean q_max q_min bc_loss policy_loss barrier_loss barrier_active_frac oob_frac '
                 'grad_norm_policy grad_norm_barrier grad_norm_bc actor_weight_l2 alpha failures takeovers '
                 'unassisted_ends assisted_ends'.split())
    assert all(fields <= row.keys() and all(math.isfinite(row[k]) for k in fields) for row in lines)
    assert lines[-1]['unassisted_ends'] == 200
    assert old.read(out / 'status.json') == dict(phase='finished', **lines[-1])


def test_three_way_report(tmp_path):
    args = g40.arguments(['report', '--out', str(tmp_path / 'new'), '--baseline', str(tmp_path / 'base'),
                          '--gfr39', str(tmp_path / 'prior')])
    for folder, delta, count in [(args.out, [0] * 16, 3),
                                 (args.gfr39, [-2] * 9 + [0] * 4 + [1] * 3, 2),
                                 (args.baseline, [-1] * 5 + [0] * 3 + [3] * 8, 1)]:
        rows = []
        for i, diff in enumerate(delta):
            accepted = 100 + i + diff
            scores = dict(accepted=accepted, full_task_complete=i < count,
                          first_rejection=None if i < count else accepted + 1)
            rows.append(dict(case=f'case_{i}', A={}, B=scores))
        for seed in (11, 23, 47):
            for step in (10000, 20000, 40000):
                path = folder / f'seed_{seed}' / f'eval_{step}.json'
                path.parent.mkdir(exist_ok=True, parents=True)
                path.write_text(json.dumps(rows if folder == args.out else rows[::-1]))
    g40.report(args)
    text = (args.out / 'report.md').read_text()
    assert 'GFR40 完成/16 | GFR39 完成/16 | GFR27 B 完成/16' in text
    for seed in (11, 23, 47):
        for step in (10000, 20000, 40000):
            assert f'| {step} | {seed} | 3 | 2 | 1 | 9 | 4 | 3 | +2.0 | 5 | 3 | 8 | -1.5 |' in text
    assert text.count('| case_1 | 终点 | 终点 | 101 |') == 3
    assert text.count('| case_15 | 116 | 117 | 119 |') == 3
    path = args.gfr39 / 'seed_11' / 'eval_10000.json'
    data = json.loads(path.read_text())
    path.unlink()
    g40.report(args)
    assert '缺少 GFR39' in (args.out / 'report.md').read_text()
    data[0]['case'] = 'different'
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='Mismatched cases'):
        g40.report(args)
    data[0]['case'] = data[1]['case']
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='16 unique'):
        g40.report(args)
