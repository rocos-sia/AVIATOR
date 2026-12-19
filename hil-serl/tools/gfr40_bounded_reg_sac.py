"""GFR40: bounded scheduled SAC with actor-only observation jitter and AdamW."""
import argparse
from dataclasses import asdict
from functools import lru_cache
import gc
import json
import math
from pathlib import Path
from statistics import median
from types import SimpleNamespace

import torch
from torch import nn
from torch.nn import functional as F

if not __package__:  # Also support python hil-serl/tools/gfr40_bounded_reg_sac.py
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import gfr39_smooth_barrier_sac as g39
from tools.gfr39_smooth_barrier_sac import (
    BASELINE, MILESTONES, SEEDS, Learner, SmoothBarrier, checkpoint, evaluate,
    grad_norm, physical_margins, read_scores, rejection,
)

OUTPUT = Path('outputs/gfr40_bounded_reg_40k')
Q_MIN, Q_MAX = -10.5, 12.
CENTER, HALF = (Q_MIN + Q_MAX) / 2, (Q_MAX - Q_MIN) / 2
GAMMA = .99
ACTOR_WEIGHT_DECAY = 1e-3
INSTALL_NOISE_STD, STATE_NOISE_STD = .25, .01


@lru_cache(None)
def _interior(dtype):
    # tanh can round to +/-1. Cache the nearest representable interior points
    # as scalars so no CPU/GPU synchronization is needed in the training loop.
    endpoints = torch.tensor([Q_MIN, Q_MAX], dtype=dtype, device='cpu')
    return torch.nextafter(endpoints, torch.zeros_like(endpoints)).tolist()


def bounded_value(raw):
    value = CENTER + HALF * torch.tanh((raw - CENTER) / HALF)
    return value.clamp(*_interior(raw.dtype))


def _scheduled_q(q, x, action, joint_gate, wall_gate_mm, speed_gate):
    """Share GFR39's exact schedule and mix only after bounding continuation."""
    def continuation(obs, a):
        raw = q.base(obs, a).ravel()
        return bounded_value(raw)

    scheduled = g39.actor_scheduled_q(SimpleNamespace(base=continuation), x, action,
                                      joint_gate, wall_gate_mm, speed_gate)
    return scheduled.clamp(*_interior(scheduled.dtype))


def actor_bounded_q(q, x, action, joint_gate=.002, wall_gate_mm=1., speed_gate=.05):
    """Use GFR39's wider gates for policy gradients on clean physical features."""
    return _scheduled_q(q, x, action, joint_gate, wall_gate_mm, speed_gate)


class BoundedScheduledCritic(nn.Module):
    """Same base.* keys and sharp TD gates as GFR20's ScheduledCritic."""
    def __init__(self, base):
        super().__init__()
        self.base = base
        self.base.physics = False

    def forward(self, x, action):
        return _scheduled_q(self, x, action, joint_gate=1e-5, wall_gate_mm=.01, speed_gate=.005)


@torch.no_grad()
def td_target(targets, nxt, action, logp, log_alpha, reward, terminal, gamma=GAMMA):
    q = torch.minimum(targets[0](nxt, action), targets[1](nxt, action))
    bootstrap = gamma * (q - log_alpha.exp() * logp)
    # Mask even a nonfinite prediction on a terminal successor.
    return torch.where(terminal.bool(), reward, reward + bootstrap).clamp(Q_MIN, Q_MAX)


def actor_param_groups(actor, weight_decay=ACTOR_WEIGHT_DECAY):
    decay, exempt = [], []
    for module in actor.modules():
        for name, param in module.named_parameters(recurse=False):
            if not param.requires_grad:
                continue
            matrix = param.ndim >= 2 and name != 'bias' and not isinstance(module, nn.LayerNorm)
            (decay if matrix else exempt).append(param)
    return [dict(params=decay, weight_decay=weight_decay), dict(params=exempt, weight_decay=0.)]


def jitter_actor_obs(obs, scale, install_noise_std=INSTALL_NOISE_STD, state_noise_std=STATE_NOISE_STD):
    """Perturb only a 128-wide actor input, in units of its normalization scale."""
    if obs.shape[-1] != 128 or scale.shape[-1] != 128:
        raise ValueError('Expected 128 actor features')
    if install_noise_std == state_noise_std == 0:
        return obs
    std = torch.full_like(scale, state_noise_std)
    std[..., 40:64] = install_noise_std
    std = torch.where(scale > 1e-6, std * scale, 0.)
    return obs + torch.randn_like(obs) * std


def observation_scales(static_obs, scale):
    """GFR27 floors scale at .05, so detect constant features before jitter."""
    low, high = torch.aminmax(static_obs[:, :128], dim=0)
    return torch.where(high > low, scale, 0.)


def load_training(g27, baseline, device, seed, actor_weight_decay=ACTOR_WEIGHT_DECAY):
    # Includes init_pair and the matched_random_actor_hash preflight check.
    learner, static, ids, fit, anchors = g39.load_training(g27, baseline, device, seed)
    # Reuse the SAME JointCritics, preserving optimizer references, RNG, target
    # freezing and state_dict names. Only the parameterless wrappers change.
    for heads in (learner.qs, learner.targets):
        for i, head in enumerate(heads):
            heads[i] = BoundedScheduledCritic(head.base)
    groups = actor_param_groups(learner.actor, actor_weight_decay)
    learner = learner._replace(actor_opt=torch.optim.AdamW(groups, lr=1e-4))
    return learner, static, ids, fit, anchors


def update(g27, learner: Learner, demo, online, fit, anchor_ids, failures, barrier, logging,
           gamma=GAMMA, install_noise_std=INSTALL_NOISE_STD, state_noise_std=STATE_NOISE_STD,
           jitter_scale=None):
    import numpy as np

    actor, qs, targets, actor_opt, q_opt, log_alpha, alpha_opt = learner
    x, a, r, n, t = g27.combine([demo, online.draw(128)])
    with torch.no_grad():
        nxt, logp = actor.sample(n[:, :128])
        y = td_target(targets, n, nxt, logp, log_alpha, r, t, gamma)
    supervised = [g27.select(fit, indices, 32) for indices in anchor_ids]
    if failures:
        inds = np.random.choice(failures, 16)
        supervised.append([online.rows[i][inds] for i in (0, 1, 2)])
    fx, fa, fr = g27.combine(supervised)
    predictions = [q(x, a) for q in qs]
    qloss = sum(F.mse_loss(pred, y) + F.mse_loss(q(fx, fa), fr) for pred, q in zip(predictions, qs))
    q_opt.zero_grad(set_to_none=True)
    qloss.backward()
    nn.utils.clip_grad_norm_(qs.parameters(), 10., error_if_nonfinite=True)
    q_opt.step()

    scale = actor.scale if jitter_scale is None else jitter_scale
    qs.requires_grad_(False)
    try:
        action, logp = actor.sample(jitter_actor_obs(x[:, :128], scale, install_noise_std, state_noise_std))
        q_actor = torch.minimum(*(actor_bounded_q(q, x, action, barrier.actor_joint_gate) for q in qs))
        policy = (log_alpha.exp().detach() * logp - q_actor).mean()
        demo_obs = jitter_actor_obs(demo[0][:, :128], scale, install_noise_std, state_noise_std)
        imitation = F.mse_loss(actor(demo_obs), demo[1])
        actor_opt.zero_grad(set_to_none=True)
        if logging:
            safety, active, oob = barrier(x, action, diagnostics=True)
            values = torch.cat([p.detach() for p in predictions])
            metrics = dict(q_loss=qloss.detach(), q_mean=values.mean(), q_max=values.max(), q_min=values.min(),
                           bc_loss=imitation.detach(), policy_loss=policy.detach(),
                           barrier_loss=safety.detach(), barrier_active_frac=active, oob_frac=oob,
                           grad_norm_policy=grad_norm(policy, actor), grad_norm_barrier=grad_norm(safety, actor),
                           grad_norm_bc=grad_norm(imitation, actor))
        else:
            safety = barrier(x, action)
        (policy + imitation + safety).backward()
        nn.utils.clip_grad_norm_(actor.parameters(), 1., error_if_nonfinite=True)
        actor_opt.step()
    finally:
        qs.requires_grad_(True)

    alpha_opt.zero_grad(set_to_none=True)
    (-(log_alpha * (logp.detach() - 4.)).mean()).backward()
    alpha_opt.step()
    with torch.no_grad():
        log_alpha.clamp_(math.log(1e-5), math.log(.1))
        for src, dst in zip(qs.parameters(), targets.parameters()):
            dst.lerp_(src, .005)
        if logging:
            metrics['actor_weight_l2'] = torch.stack([p.norm() for p in actor.parameters() if p.ndim >= 2]).norm()
            metrics['alpha'] = log_alpha.exp()
            return dict(zip(metrics, torch.stack(list(metrics.values())).tolist()))


def train(args):
    import numpy as np

    barrier = SmoothBarrier(**{key: getattr(args, key) for key in asdict(SmoothBarrier())})
    for name in ('preflight.json', 'demonstrations.npz', 'terminal_fit.npz'):
        if not (args.baseline / name).is_file():
            raise FileNotFoundError(args.baseline / name)
    # Only training needs the full simulator, MuJoCo, and CUDA.
    from tools import gfr27_seed_pair as g27

    g27.require_memory_limit()
    g27.install_guards()
    device = g27.cuda_device()
    seed = args.seed
    root = (args.out / 'smoke' if args.smoke else args.out) / f'seed_{seed}'
    learner, static, ids, fit, anchors = load_training(
        g27, args.baseline, device, seed, args.actor_weight_decay)
    jitter_scale = observation_scales(static[0], learner.actor.scale)
    installations = torch.unique(static[0][:, 40:64].cpu(), dim=0)
    torch.manual_seed(seed + 2000)
    np.random.seed(seed + 2000)
    online = g27.Bank(args.steps, device)
    teacher = g27.Bank(args.steps, device)
    failures = []
    records = g27.training_records(args)
    dev = g27.read(args.paired / 'records.json')
    assert len(records) == len(dev) == 16
    if args.smoke:
        dev = dev[:2]
    order = np.random.default_rng(seed).permutation(len(records))
    root.mkdir(parents=True, exist_ok=False)
    g27.dump(root / 'design.json', dict(
        seed=seed, arm='B_bounded_reg', smoke=args.smoke, baseline=str(args.baseline),
        initial_actor=g27.fingerprint(learner.actor), random_critics=[g27.fingerprint(q) for q in learner.qs],
        supervised_failure_rows=len(anchors[0]), supervised_goal_rows=len(anchors[1]),
        shared_static_demo_rows=[len(i) for i in ids], shared_bc_weight=1, steps_per_seed=args.steps,
        timepoints=args.eval_steps, actor_lr=1e-4, critic_lr=3e-4, alpha_lr=1e-4, gamma=args.gamma,
        q_limits=[Q_MIN, Q_MAX], q_statistics='both heads, replay TD batch before update',
        actor_weight_decay=args.actor_weight_decay, actor_weight_l2='matrix norm after update',
        install_noise_std=args.install_noise_std, state_noise_std=args.state_noise_std,
        unique_installations=len(installations), active_install_dims=int((jitter_scale[40:64] > 1e-6).sum()),
        rollout='deterministic mean, clean observations',
        barrier=asdict(barrier), ramp_depths_SI=[.001, .001, .05], max_slope_multiplier=10,
        fractions='any active or violated endpoint plane per sampled action, over 256 rows',
        gradient_norms='actor parameter L2 before global clipping, policy excludes barrier and BC',
        demo_batch='80 static + 16 recovery + 16 braking + 16 live teacher (static until takeover)',
        q_batch='128 demo + 128 student, anchors 32 failures + 32 goals + 16 live failures when present',
        dev_cases=[rec['case'] for rec in dev], device=torch.cuda.get_device_name()))
    env = g27.make_env(records[order[0]])
    geo = None
    episode = 0
    reset = True
    handback = False
    counters = dict(failures=0, takeovers=0, no_teacher=0, handbacks=0, assisted_ends=0,
                    unassisted_ends=0, teacher_ends=0)
    try:
        with (root / 'takeovers.jsonl').open('x', buffering=1) as log, \
                (root / 'learning.jsonl').open('x', buffering=1) as learning:
            for step in range(1, args.steps + 1):
                if reset:
                    rec = records[order[episode % len(order)]]
                    env._model_records = [rec]
                    obs, _ = env.reset(seed=seed, options={'trajectory_index': 0})
                    if geo is None or model != rec['model']:
                        del geo
                        gc.collect()
                        geo = g27.LocalGeometry(rec['true_model'])
                        model = rec['model']
                    length = 2 * (len(env._traj['x']) - 1)
                    x = g27.feature(obs, geo, length)
                    episode += 1
                    reset = False
                    assisted = False
                if handback:
                    np.testing.assert_array_equal(obs, teacher_obs)
                    np.testing.assert_allclose(g27.pack_state(env), teacher_state, rtol=0, atol=1e-10)
                    counters['handbacks'] += 1
                    handback = False
                state = g27.pack_state(env)
                with torch.no_grad():
                    act = learner.actor(torch.as_tensor(obs, device=device)).cpu().numpy()
                nxt, r, done, _, ok = g27.single_step(env, geo, act)
                nx = g27.feature(nxt, geo, length) if not done else np.r_[nxt, x[128:]].astype(np.float32)
                live_id = online.append(x, act, r, nx, done)
                if not ok:
                    assert done and r < -9
                    failures.append(live_id)
                    counters['failures'] += 1
                    result, diag = g27.query_teacher(env, geo, state, obs, step)
                    event = dict(step=step, case=rec['case'], state=state, student_action=act,
                                 student_reward=r, student_terminal=done, teacher_checks=diag['evaluations'],
                                 intervened=result is not None)
                    if result is None:
                        counters['no_teacher'] += 1
                        reset = True
                    else:
                        ta, teacher_obs, tr, td, teacher_state = result
                        tx = (g27.feature(teacher_obs, geo, length) if not td
                              else np.r_[teacher_obs, x[128:]].astype(np.float32))
                        teacher.append(x, ta, tr, tx, td)
                        event.update(teacher_action=ta, teacher_reward=tr, teacher_terminal=td,
                                     teacher_state=teacher_state)
                        obs, x = teacher_obs, tx
                        reset = td
                        handback = not td
                        assisted = True
                        counters['takeovers'] += 1
                        counters['teacher_ends'] += int(td)
                        counters['assisted_ends'] += int(td)
                    log.write(json.dumps(event, default=lambda v: v.tolist()) + '\n')
                else:
                    reset = done
                    if done:
                        counters['assisted_ends' if assisted else 'unassisted_ends'] += 1
                    obs, x = nxt, nx

                parts = [g27.select(static, idx, n) for idx, n in zip(ids, (80, 16, 16))]
                parts.append(teacher.draw(16) if teacher.size else g27.select(static, ids[0], 16))
                evaluating = step in args.eval_steps
                logging = step in (1, args.steps) or step % 100 == 0 or evaluating
                metrics = update(g27, learner, g27.combine(parts), online, fit, anchors, failures,
                                 barrier, logging, gamma=args.gamma, jitter_scale=jitter_scale,
                                 install_noise_std=args.install_noise_std, state_noise_std=args.state_noise_std)
                if logging:
                    row = dict(seed=seed, student_steps=step, updates_each=step, episode=episode,
                               **counters, **metrics)
                    learning.write(json.dumps(row, allow_nan=False) + '\n')
                    g27.dump(root / 'status.json', dict(phase='training', **row))
                if evaluating:
                    checkpoint(root, step, learner, online, teacher)
                    g27.dump(root / 'status.json', dict(phase='unassisted_evaluation', **row))
                    saved = g27.pack_state(env)
                    del geo
                    evaluate(g27, root, step, learner, dev, env, device, args.smoke)
                    env._model_records = [rec]
                    env.reset(seed=seed, options={'trajectory_index': 0})
                    if not reset:
                        np.testing.assert_allclose(g27.unpack_state(env, saved), obs, rtol=0, atol=1e-6)
                    geo = g27.LocalGeometry(rec['true_model'])
            g27.dump(root / 'status.json', dict(phase='finished', **row))
    finally:
        env.close()


def paired_stats(new, reference):
    delta = [new[k]['accepted'] - reference[k]['accepted'] for k in new]
    return [sum(d > 0 for d in delta), delta.count(0), sum(d < 0 for d in delta), f'{median(delta):+.1f}']


def report(args):
    sources = {'GFR40': args.out, 'GFR39': args.gfr39, 'GFR27 B': args.baseline}
    headers = ['训练步', '种子', *(f'{label} 完成/16' for label in sources)]
    for ref in ('GFR39', 'GFR27 B'):
        headers.extend(f'对 {ref} {stat}' for stat in ('多走', '相等', '少走', '配对中位步数差'))

    def row(cells):
        return '| ' + ' | '.join(map(str, cells)) + ' |'

    lines = ['# GFR40、GFR39 与 GFR27 的无教师配对评测', '',
             '按训练步、种子和案例名配对。步数差为 GFR40 的连续通过步数减去对应参照组的步数。', '',
             row(headers), row(['---'] * len(headers))]
    tables, missing = [], []
    cases = None
    for step in MILESTONES:
        pairs = {}
        for seed in SEEDS:
            rel = Path(f'seed_{seed}') / f'eval_{step:05}.json'
            if not (args.out / rel).is_file():
                continue
            absent = [name for name, folder in sources.items() if not (folder / rel).is_file()]
            if absent:
                missing.append(f'- 缺少 {"、".join(absent)} 的 `{rel}`')
                continue
            scores = [read_scores(folder / rel) for folder in sources.values()]
            if cases is None:
                cases = list(scores[0])
            if any(s.keys() != set(cases) for s in scores):
                raise ValueError(f'Mismatched cases for {rel}')
            pairs[seed] = scores
            counts = [sum(r['full_task_complete'] for r in s.values()) for s in scores]
            lines.append(row([step, seed, *counts, *paired_stats(scores[0], scores[1]),
                              *paired_stats(scores[0], scores[2])]))
        if pairs:
            columns = ['案例'] + [f'{name} {seed}' for seed in pairs for name in sources]
            tables.extend(['', f'## {step} 步的首次拒绝步（从 1 起）', '',
                           row(columns), row(['---'] * len(columns))])
            for case in cases:
                tables.append(row([case, *(rejection(s[case]) for group in pairs.values() for s in group)]))
    if not tables:
        lines.extend(['', '尚无可配对的完整评测。'])
    if missing:
        lines.extend(['', '## 跳过的评测', '', *missing])
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / 'report.md'
    path.write_text('\n'.join(lines + tables) + '\n', encoding='utf-8')
    print(path)


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    run = commands.add_parser('train')
    compare = commands.add_parser('report')
    for sub in (run, compare):
        sub.add_argument('--out', type=Path, default=OUTPUT)
        sub.add_argument('--baseline', type=Path, default=BASELINE)
    compare.add_argument('--gfr39', type=Path, default=g39.OUTPUT)
    run.add_argument('--gamma', type=float, default=GAMMA)
    run.add_argument('--actor-weight-decay', type=float, default=ACTOR_WEIGHT_DECAY)
    run.add_argument('--install-noise-std', type=float, default=INSTALL_NOISE_STD)
    run.add_argument('--state-noise-std', type=float, default=STATE_NOISE_STD)
    run.add_argument('--seed', type=int, choices=SEEDS, default=11)
    run.add_argument('--steps', type=int, default=40000)
    run.add_argument('--smoke', action='store_true', help='200 steps, first two dev cases, under OUT/smoke')
    run.add_argument('--eval-steps', nargs='+', type=int)
    run.add_argument('--original', type=Path, default=Path('/home/sun/Documents/GitHub/AVIATOR/outputs'))
    run.add_argument('--paired', type=Path, default=Path('outputs/gfr_recovery_imitation_gpu_20261130'))
    for key, default in asdict(SmoothBarrier()).items():
        unit = dict(joint='rad', wall='m above 5 mm', speed='rad/s', actor='rad')[key.split('_')[0]]
        run.add_argument('--' + key.replace('_', '-'), type=float, default=default,
                         help=f'default {default} {unit if key.endswith(("warn", "gate")) else "loss units"}')
    args = parser.parse_args(argv)
    for reference in (args.baseline, getattr(args, 'gfr39', g39.OUTPUT)):
        if args.out.resolve().is_relative_to(reference.resolve()):
            parser.error('output must be outside the read-only references')
    if args.command == 'train':
        if not 0 <= args.gamma <= 1:
            parser.error('--gamma must be in [0, 1]')
        for key in ('actor_weight_decay', 'install_noise_std', 'state_noise_std'):
            value = getattr(args, key)
            if not math.isfinite(value) or value < 0:
                parser.error(f'--{key.replace("_", "-")} must be finite and nonnegative')
        if args.smoke:
            args.steps, args.eval_steps = 200, [200]
        if args.steps < 1:
            parser.error('--steps must be positive')
        if args.eval_steps is None:
            args.eval_steps = [s for s in MILESTONES if s < args.steps] + [args.steps]
        if any(s < 1 or s > args.steps for s in args.eval_steps):
            parser.error('evaluation steps must be within the training run')
        args.eval_steps = sorted(set(args.eval_steps))
    return args


if __name__ == '__main__':
    args = arguments()
    if args.command == 'train':
        train(args)
    else:
        report(args)
