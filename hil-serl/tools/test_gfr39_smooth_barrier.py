"""CPU tests using only PyTorch, pytest and this source tree."""
import ast
import copy
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import torch

from tools import gfr39_smooth_barrier_sac as g39


BARRIER = g39.SmoothBarrier()
GROUPS = [('joint', 28, .020, .001, .5), ('wall', 8, .002, .001, .4),
          ('speed', 28, .15, .05, .02)]


def states(n):
    x = torch.zeros(n, 253, dtype=torch.float64)
    x[:, 252] = 100
    x[:, 100:128] = .5 / math.pi
    x[:, 128:168:5] = 6.  # 6 mm above the safety line
    x[:, 168:252:3] = .5
    return x


def isolated(kind, count, margin):
    """One active plane per row, with a known non-axis-aligned inward normal."""
    x = states(count)
    a = torch.tensor([.2, -.1], dtype=x.dtype).repeat(count, 1).requires_grad_()
    direction = x.new_tensor([.6, -.8])
    inward = []
    for i in range(count):
        if kind == 'wall':
            w = x[i, 128:168].reshape(8, 5)
            w[i, 0] = 1.
            w[i, 2:4] = direction
            w[i, 1] = margin / .001 - w[i, 0] - direction @ a[i].detach()
            inward.append(direction * .001)
            continue
        j = i % 14
        sign = 1 if i < 14 else -1
        coeff = x[i, 168:252].reshape(28, 3)
        motion = .0075 * direction
        x[i, 64:92].reshape(14, 2)[j] = direction
        coeff[j, 1:] = motion
        coeff[j + 14, 1:] = -motion
        if kind == 'joint':
            # Start inside even on a rejecting transition. Keep speed feasible.
            start = max(.002, margin + .001)
            x[i, 100 + i] = start / math.pi
            displacement = sign * (margin - 1e-9 - start)
            inward.append(sign * motion)
        else:
            displacement = sign * (margin - 1.50002) * .005
            inward.append(sign * motion / .005)
        drift = displacement - motion @ a[i].detach()
        coeff[:, 0] = x[i, 100:128] * math.pi
        coeff[j, 0] += drift
        coeff[j + 14, 0] -= drift
    return x, a, torch.stack(inward)


@pytest.mark.parametrize('kind,count,warn,ramp,weight', GROUPS)
@pytest.mark.parametrize('zone', ['violation', 'warning', 'safe'])
def test_all_plane_gradients(kind, count, warn, ramp, weight, zone):
    margin = dict(violation=-2 * ramp, warning=.5 * warn, safe=1.5 * warn)[zone]
    x, a, inward = isolated(kind, count, margin)
    margins = g39.physical_margins(x, a)
    assert [m.shape[1] for m in margins] == [28, 8, 28]
    selected = margins[['joint', 'wall', 'speed'].index(kind)].diagonal()
    torch.testing.assert_close(selected, torch.full_like(selected, margin), atol=1e-13, rtol=0)
    loss, active, oob = BARRIER(x, a, diagnostics=True)
    descent = -torch.autograd.grad(loss, a)[0]
    assert torch.isfinite(loss) and torch.isfinite(descent).all()
    assert active.item() == float(zone != 'safe')
    assert oob.item() == float(zone == 'violation')
    if zone == 'safe':
        assert loss.item() == 0 and torch.count_nonzero(descent) == 0
    else:
        assert loss.item() > 0 and ((descent * inward).sum(1) > 0).all()
        multiplier = 10 if zone == 'violation' else .5
        torch.testing.assert_close(descent, inward * (multiplier * weight / warn / count))


@pytest.mark.parametrize('kind,count,warn,ramp,weight', GROUPS)
def test_c1_both_joins_and_linear_tail(kind, count, warn, ramp, weight):
    eps = min(warn, ramp) * 1e-6
    for center, expected, slope in [(warn, 0., 0.), (0., .5 * weight, -weight / warn),
                                    (-ramp, weight * (.5 + 5.5 * ramp / warn), -10 * weight / warn)]:
        m = torch.tensor([center - eps, center, center + eps], dtype=torch.float64, requires_grad=True)
        y = g39.penalty(m, warn, ramp, weight)
        grad = torch.autograd.grad(y.sum(), m)[0]
        assert torch.isfinite(y).all() and torch.isfinite(grad).all()
        assert y[1].item() == pytest.approx(expected, abs=1e-14)
        assert grad[1].item() == pytest.approx(slope, abs=1e-12)
        assert (y - expected).abs().max() <= 11 * weight / warn * eps
        for derivative in (grad, y.diff() / eps):
            assert (derivative - slope).abs().max() < 2e-5 * weight / warn
        if center == warn:
            assert y[1].item() == grad[1].item() == 0.


def test_unclipped_wall_and_additive_gradients():
    # Both a retreating endpoint and one far beyond gfr14's -20 mm clamp.
    x, a, normals = isolated('wall', 8, -.050)
    far = BARRIER(x, a)
    torch.testing.assert_close(-torch.autograd.grad(far, a)[0],
                               (10 * BARRIER.wall_weight / BARRIER.wall_warn) * normals / 8)
    x, a, normals = isolated('wall', 8, .0015)
    # Start is closer than endpoint. A min(start,end) gate would kill the gradient.
    one = BARRIER(x, a)
    g = torch.autograd.grad(one, a)[0]
    assert ((-g * normals).sum(1) > 0).all()
    wall = x[:, 128:168].reshape(8, 8, 5)
    idx = torch.arange(8)
    wall[idx, (idx + 1) % 8] = wall[idx, idx]
    two = BARRIER(x, a)
    torch.testing.assert_close(two, 2 * one)
    torch.testing.assert_close(torch.autograd.grad(two, a)[0], 2 * g)


def historical(definitions, **scope):
    """Load only named definitions. The original module imports require MuJoCo."""
    scope.update(torch=torch, nn=torch.nn, F=torch.nn.functional, math=math,
                 PAIRS_PER_ARM=4, COEFFICIENTS=40, GAMMA=.999, copy=copy, hashlib=hashlib)
    for filename, names in definitions.items():
        path = Path(__file__).with_name(filename + '.py')
        tree = ast.parse(path.read_text(), filename=str(path))
        tree.body = [node for node in tree.body if getattr(node, 'name', None) in names.split()]
        assert len(tree.body) == len(names.split())
        exec(compile(tree, str(path), 'exec'), scope)
    return SimpleNamespace(**scope)


def test_td_matches_original_scheduled_critic_bit_for_bit():
    class Continuation(torch.nn.Module):
        def __init__(self, scale):
            super().__init__()
            self.scale = scale

        def forward(self, obs, action):
            return self.scale * action[:, :1] + .4

    scheduled = historical(dict(gfr14_collision_features='action_features',
                                gfr20_structured_advantage='ScheduledCritic'), np=math).ScheduledCritic
    twins = [scheduled(Continuation(k)) for k in (-1., 2.)]
    n = states(6)
    n[0, 39] = .99  # scheduled goal
    n[1, 129] = -7.  # wall violation
    n[2, 129] = -6.  # gate midpoint
    n[3, 168] += .005 * 1.6  # speed violation
    n[4, 128] = 1.  # active warning with p=1
    action = torch.tensor([[.2, .1], [-.1, 0.]] * 3, dtype=n.dtype, requires_grad=True)
    reward = torch.arange(6, dtype=n.dtype)[:, None]
    terminal = torch.zeros_like(reward)
    terminal[-1] = 1
    logp = reward - 2
    log_alpha = torch.tensor(-4., requires_grad=True)
    assert BARRIER(n, action).item() > 0
    with torch.no_grad():
        q1, q2 = (q(n, action) for q in twins)
        expected = reward + .999 * (1 - terminal) * (torch.minimum(q1, q2) - log_alpha.exp() * logp)
    actual = g39.td_target(twins, n, action, logp, log_alpha, reward, terminal)
    assert not actual.requires_grad and torch.equal(actual, expected)
    assert actual[-1] == reward[-1]


def test_paired_update_preserves_critic_and_rng():
    # Additional integration check with the real Adam updates and actor. Only
    # this test needs NumPy, which is used by gfr27's live anchor sampler.
    np = pytest.importorskip('numpy')
    old = historical(dict(gfr2_train_shared_bc='Actor', gfr3_sac='GaussianActor Critic',
                          gfr3_train_sac_demo='fingerprint',
                          gfr14_collision_features='action_features GeometricCritic',
                          gfr19_continuation_fit='JointCritic', gfr20_structured_advantage='ScheduledCritic',
                          gfr27_seed_pair='Bank init_pair combine select update_pair'), np=np)
    previous_threads, numpy_state = torch.get_num_threads(), np.random.get_state()
    try:
        torch.set_num_threads(1)
        with torch.random.fork_rng(devices=[]):
            compare_update(old, np)
    finally:
        np.random.set_state(numpy_state)
        torch.set_num_threads(previous_threads)


def compare_update(old, np):
    mean, scale = np.zeros(128, np.float32), np.ones(128, np.float32)
    torch.manual_seed(11)
    actor_hash = old.fingerprint(old.GaussianActor(mean, scale))
    preflight = dict(matched_random_actor_hash={'11': actor_hash})
    pair = old.init_pair(mean, scale, 'cpu', 11, preflight)
    other = old.init_pair(mean, scale, 'cpu', 11, preflight)
    learner = g39.Learner(*other[1:4], *other[5:])
    bank = old.Bank(128, 'cpu')
    bank.size = 128
    x, a, r, n, t = bank.rows
    x.copy_(states(128))
    x[:, 128] = 1.
    x[:, 130] = 1.
    x[0, 129] = -3.
    n.copy_(x)
    a.fill_(.1)
    r.fill_(.01)
    r[0], r[1] = -10., 1.
    t.zero_()
    t[:2] = 1.
    anchors = [torch.tensor([i]) for i in (0, 1)]
    batch = (bank.rows, bank, bank.rows[:3], anchors, [0])
    torch.manual_seed(2011)
    np.random.seed(2011)
    expected = old.update_pair(pair, *batch)
    rng = torch.get_rng_state()
    torch.manual_seed(2011)
    np.random.seed(2011)
    actual = g39.update(old, learner, *batch, BARRIER, logging=True)
    assert torch.equal(torch.get_rng_state(), rng)
    for key, original in [('q_loss', 'q'), ('bc_loss', 'B_bc'), ('alpha', 'alpha')]:
        assert actual[key] == expected[original]
    assert math.isfinite(actual['policy_loss'])
    assert old.fingerprint(pair[2]) == old.fingerprint(learner.qs)
    assert old.fingerprint(pair[3]) == old.fingerprint(learner.targets)
    assert old.fingerprint(pair[1]) != old.fingerprint(learner.actor)
    assert all(math.isfinite(value) for value in actual.values())
    assert actual['grad_norm_barrier'] > 0


def test_smoke_and_paired_report(tmp_path):
    args = g39.arguments(['train', '--smoke'])
    assert args.steps == 200 and args.eval_steps == [200]
    assert g39.arguments(['train']).eval_steps == [10000, 20000, 40000]
    args = g39.arguments(['report', '--out', str(tmp_path / 'new'), '--baseline', str(tmp_path / 'old')])
    for folder, delta in [(args.baseline, [0] * 16), (args.out, [2] * 9 + [0] * 4 + [-1] * 3)]:
        path = folder / 'seed_23' / 'eval_20000.json'
        path.parent.mkdir(parents=True)
        rows = []
        for i, diff in enumerate(delta):
            accepted = 100 + i + diff
            complete = i == 0 and diff > 0
            rows.append(dict(case=f'case_{i}', B=dict(accepted=accepted, full_task_complete=complete,
                                                       first_rejection=None if complete else accepted + 1)))
        path.write_text(json.dumps(rows if folder == args.baseline else rows[::-1]))
    g39.report(args)
    text = (args.out / 'report.md').read_text()
    assert '| 20000 | 23 | 1 | 0 | 9 | 4 | 3 | +2.0 |' in text
    assert '| case_0 | 终点 | 101 |' in text
    assert '| case_15 | 115 | 116 |' in text
