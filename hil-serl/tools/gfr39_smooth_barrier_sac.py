"""GFR39: gfr27 B with an actor-only physical barrier. Run from the worktree root."""
import argparse
from dataclasses import asdict, dataclass
import gc
import json
import math
from pathlib import Path
from statistics import median
import time
from typing import NamedTuple

import torch
from torch.nn import functional as F


BASELINE = Path('outputs/gfr27_scratch_teacher_40k')
OUTPUT = Path('outputs/gfr39_smooth_barrier_40k')
SEEDS = (11, 23, 47)
MILESTONES = (10000, 20000, 40000)
GAMMA = .999


def physical_margins(x, action):
    """28 lower/upper rad, 8 clearances in m above 5 mm, 28 signed rad/s slacks."""
    c = x[:, 168:252].reshape(-1, 28, 3)
    joint = c[..., 0] + (c[..., 1:] * action[:, None, :]).sum(-1)
    # Use raw lower margins before applying gfr20's joint numerical tolerance.
    velocity = (joint[:, :14] - x[:, 100:114] * math.pi) / .005
    speed = torch.cat((1.50002 + velocity, 1.50002 - velocity), dim=1)

    # gfr14 columns 0 and 3 of action_features are the start and endpoint in
    # mm. The linear sweep has its minimum at one of these two points. The
    # start is fixed and already accepted. Penalize the controllable endpoint
    # even when moving away, without the critic's min or +/-20 mm clipping.
    wall = x[:, 128:168].reshape(-1, 8, 5)
    delta = wall[..., 2] * action[:, None, 0] + wall[..., 3] * action[:, None, 1]
    clearance = .001 * (wall[..., 0] + wall[..., 1] + delta)
    return joint + 1e-9, clearance, speed


def penalty(margin, warn, ramp, weight):
    """C1 cost per plane. Slope magnitude rises from w/h to 10w/h outside."""
    depth = (-margin).relu()
    huber = F.smooth_l1_loss(depth, torch.zeros_like(depth), beta=ramp, reduction='none')
    inside = .5 * (1 - margin.clamp_min(0) / warn).relu().square()
    outside = .5 + (depth + 9 * huber) / warn
    return weight * torch.where(margin >= 0, inside, outside)


@dataclass(frozen=True)
class SmoothBarrier:
    joint_warn: float = .020
    wall_warn: float = .002
    speed_warn: float = .15
    # Calibrated on real 200-step RTX 5080 smoke runs so barrier grad norm is
    # ~0.05-0.15 alongside policy (~0.2-0.5) and BC (~0.2-0.4).
    joint_weight: float = .5
    wall_weight: float = .4
    speed_weight: float = .02
    # Actor-only joint gate transition width (rad) replacing gfr20's 1e-5 rad
    # cliff that caused 15x-50x gradient spikes and clip-crushing of BC/barrier.
    actor_joint_gate: float = .002

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')

    def __call__(self, x, action, diagnostics=False):
        joint, wall, speed = physical_margins(x, action)
        groups = ((joint, self.joint_warn, .001, self.joint_weight),
                  (wall, self.wall_warn, .001, self.wall_weight),
                  (speed, self.speed_warn, .05, self.speed_weight))
        # Sum planes, average states. Never divide rare signals by 64.
        loss = sum(penalty(*group).sum(1) for group in groups).mean()
        if not diagnostics:
            return loss
        active = torch.cat([m < h for m, h, _, _ in groups], 1).any(1)
        oob = torch.cat([m < 0 for m, *_ in groups], 1).any(1)
        return loss, active.float().mean(), oob.float().mean()


def actor_scheduled_q(q, x, action, joint_gate=.002, wall_gate_mm=1.0, speed_gate=.05):
    """Differentiable Actor-side ScheduledCritic without 1e-5 cliff spikes.

    Critic TD updates still call unmodified ScheduledCritic.forward; only the
    Actor policy objective smooths the razor-thin joint (1e-5 rad), wall
    (0.01 mm), and speed (0.005 rad/s) gates so single near-boundary samples
    cannot spike gradients by 50,000x and crush BC/barrier via grad clipping.
    Pure PyTorch (no mujoco import needed).
    """
    obs = x[:, :252]
    c = obs[:, 168:].reshape(-1, 28, 3)
    joint = c[:, :, 0] + (c[:, :, 1:] * action[:, None, :]).sum(-1)
    wc = obs[:, 128:168].reshape(-1, 8, 5)
    delta = wc[..., 2] * action[:, None, 0] + wc[..., 3] * action[:, None, 1]
    wall0 = wc[..., 0].clamp(-20., 20.)
    wall3 = (wc[..., 0] + wc[..., 1] + delta).clamp(-20., 20.)
    w = torch.minimum(wall0, wall3).amin(1) / wall_gate_mm
    j = (joint.amin(1) + 1e-9) / joint_gate
    speed = (1.50002 - ((joint[:, :14] - obs[:, 100:114] * math.pi) / .005).abs().amax(1)) / speed_gate
    p = (.5 + .5 * torch.minimum(w, torch.minimum(j, speed))).clamp(0, 1)
    length = x[:, 252].clamp_min(1.)
    cycle = torch.round(obs[:, 39] * length)
    goal = (x[:, 252] > 0) & (cycle + 1 >= length)
    cost = .0001 * (1 + (action - obs[:, 33:35]).square().sum(-1))
    terminal_success = 1 + 10 * (length - cycle).clamp(0, 1) / length - cost
    continuation = torch.where(goal, terminal_success, q.base(obs, action).ravel())
    return ((1 - p) * (-10. - cost) + p * continuation)[:, None]


class Learner(NamedTuple):
    actor: torch.nn.Module
    qs: torch.nn.ModuleList
    targets: torch.nn.ModuleList
    actor_opt: torch.optim.Optimizer
    q_opt: torch.optim.Optimizer
    log_alpha: torch.Tensor
    alpha_opt: torch.optim.Optimizer


@torch.no_grad()
def td_target(targets, nxt, action, logp, log_alpha, reward, terminal):
    """Exact gfr27 Bellman path. Both heads are unmodified ScheduledCritics."""
    q = torch.minimum(targets[0](nxt, action), targets[1](nxt, action))
    return reward + GAMMA * (1 - terminal) * (q - log_alpha.exp() * logp)


def grad_norm(loss, actor):
    # BC does not touch the log_std head. Never populate .grad during logging.
    grads = torch.autograd.grad(loss, tuple(actor.parameters()), retain_graph=True, allow_unused=True)
    return torch.stack([g.norm() for g in grads if g is not None]).norm()


def update(g27, learner, demo, online, fit, anchor_ids, failures, barrier, logging):
    import numpy as np

    actor, qs, targets, actor_opt, q_opt, log_alpha, alpha_opt = learner
    x, a, r, n, t = g27.combine([demo, online.draw(128)])
    with torch.no_grad():
        nxt, logp = actor.sample(n[:, :128])
        y = td_target(targets, n, nxt, logp, log_alpha, r, t)
    supervised = [g27.select(fit, indices, 32) for indices in anchor_ids]
    if failures:
        inds = np.random.choice(failures, 16)
        supervised.append([online.rows[i][inds] for i in (0, 1, 2)])
    fx, fa, fr = g27.combine(supervised)
    qloss = sum(F.mse_loss(q(x, a), y) + F.mse_loss(q(fx, fa), fr) for q in qs)
    q_opt.zero_grad(set_to_none=True)
    qloss.backward()
    torch.nn.utils.clip_grad_norm_(qs.parameters(), 10., error_if_nonfinite=True)
    q_opt.step()

    qs.requires_grad_(False)
    action, logp = actor.sample(x[:, :128])
    q_actor = torch.minimum(
        actor_scheduled_q(qs[0], x, action, barrier.actor_joint_gate),
        actor_scheduled_q(qs[1], x, action, barrier.actor_joint_gate),
    )
    policy = (log_alpha.exp().detach() * logp - q_actor).mean()
    imitation = F.mse_loss(actor(demo[0][:, :128]), demo[1])
    actor_opt.zero_grad(set_to_none=True)
    if logging:
        safety, active, oob = barrier(x, action, diagnostics=True)
        metrics = dict(q_loss=qloss.detach(), bc_loss=imitation.detach(), policy_loss=policy.detach(),
                       barrier_loss=safety.detach(), barrier_active_frac=active, oob_frac=oob,
                       grad_norm_policy=grad_norm(policy, actor), grad_norm_barrier=grad_norm(safety, actor),
                       grad_norm_bc=grad_norm(imitation, actor))
    else:
        safety = barrier(x, action)
    (policy + imitation + safety).backward()
    torch.nn.utils.clip_grad_norm_(actor.parameters(), 1., error_if_nonfinite=True)
    actor_opt.step()
    qs.requires_grad_(True)
    alpha_opt.zero_grad(set_to_none=True)
    (-(log_alpha * (logp.detach() - 4.)).mean()).backward()
    alpha_opt.step()
    with torch.no_grad():
        log_alpha.clamp_(np.log(1e-5), np.log(.1))
        for src, dst in zip(qs.parameters(), targets.parameters()):
            dst.lerp_(src, .005)
        if logging:
            metrics['alpha'] = log_alpha.exp()
            return dict(zip(metrics, torch.stack(list(metrics.values())).tolist()))


def load_training(g27, baseline, device, seed):
    import numpy as np

    preflight = g27.read(baseline / 'preflight.json')
    with np.load(baseline / 'demonstrations.npz') as z:
        # Reuse the exact initializer and discard the unused A copy and optimizer.
        pair = g27.init_pair(z['mean'], z['scale'], device, seed, preflight)
        learner = Learner(*pair[1:4], *pair[5:])
        del pair
        if g27.fingerprint(learner.actor) != preflight['matched_random_actor_hash'][str(seed)]:
            raise ValueError('Random actor does not match the gfr27 preflight')
        static = [torch.as_tensor(z[k], dtype=torch.float32, device=device).reshape(-1, width)
                  for k, width in zip(('obs', 'act', 'reward', 'nxt', 'term'), (253, 2, 1, 253, 1))]
        source = torch.tensor(z['source'], device=device)
        ids = [torch.where(source == i)[0] for i in range(3)]
    with np.load(baseline / 'terminal_fit.npz') as z:
        fit = [torch.tensor(z[k], dtype=torch.float32, device=device).reshape(-1, width)
               for k, width in zip(('obs', 'act', 'reward'), (253, 2, 1))]
    goal = torch.where((static[4].ravel() > 0) & (static[2].ravel() > 0))[0]
    fit = g27.combine([fit, [static[i][goal] for i in (0, 1, 2)]])
    anchors = [torch.where(fit[2].ravel() < -9)[0], torch.where(fit[2].ravel() > 0)[0]]
    if not all(len(idx) for idx in ids + anchors):
        raise ValueError('Missing demonstration or anchor stratum')
    return learner, static, ids, fit, anchors


def checkpoint(root, step, learner, online, teacher):
    import numpy as np

    actor = learner.actor.state_dict()
    torch.save(dict(state_dict={k: v for k, v in actor.items() if not k.startswith('log_std.')}),
               root / f'B_{step:05}.pt')
    torch.save(dict(actor=actor, critics=learner.qs.state_dict(), target=learner.targets.state_dict(),
                    log_alpha=learner.log_alpha.detach()), root / f'SAC_{step:05}.pt')
    for label, bank in [('student', online), ('teacher', teacher)]:
        keys = ('obs', 'act', 'reward', 'next_obs', 'terminal')
        np.savez_compressed(root / f'{label}_{step:05}.npz',
                            **{k: v[:bank.size].cpu().numpy() for k, v in zip(keys, bank.rows)})


def evaluate(g27, root, step, learner, records, env, device, smoke):
    import numpy as np

    scores = []
    with torch.random.fork_rng(devices=[device.index or 0]):
        for idx, rec in enumerate(records):
            env._model_records = [rec]
            assert rec['valid'] and rec['model'] == rec['true_model']
            env.reset(seed=11, options={'trajectory_index': 0})
            geo = g27.LocalGeometry(rec['true_model'])
            now = time.perf_counter()
            result = g27.rollout(env, geo, learner.actor, device)
            result['audited_wall_s'] = time.perf_counter() - now
            row = dict(case=rec['case'], B=result)
            if not smoke and idx in (0, 2, 4, 6):
                path = Path('outputs/gfr_critic_repair_gpu_20261127_r2/baseline')
                with np.load(path / (rec['case'].replace('/', '__') + '.npz')) as d:
                    state = d['states'][min(10, len(d['states']) - 1)]
                row['critic_branches'] = g27.probe(env, geo, learner.actor, learner.qs, learner.log_alpha,
                                                   device, state, 2 * (len(env._traj['x']) - 1), 1200 + idx)
            scores.append(row)
            del geo
    g27.dump(root / f'eval_{step:05}.json', scores)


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
    assert GAMMA == g27.GAMMA
    seed = args.seed
    root = (args.out / 'smoke' if args.smoke else args.out) / f'seed_{seed}'
    learner, static, ids, fit, anchors = load_training(g27, args.baseline, device, seed)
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
        seed=seed, arm='B_barrier', smoke=args.smoke, baseline=str(args.baseline),
        initial_actor=g27.fingerprint(learner.actor), random_critics=[g27.fingerprint(q) for q in learner.qs],
        supervised_failure_rows=len(anchors[0]), supervised_goal_rows=len(anchors[1]),
        shared_static_demo_rows=[len(i) for i in ids], shared_bc_weight=1, steps_per_seed=args.steps,
        timepoints=args.eval_steps, actor_lr=1e-4, critic_lr=3e-4, alpha_lr=1e-4, gamma=GAMMA,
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
                    act = learner.actor.sample(torch.tensor(obs, device=device)[None])[0][0].cpu().numpy()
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
                metrics = update(g27, learner, g27.combine(parts), online, fit, anchors, failures, barrier, logging)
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


def read_scores(path):
    rows = json.loads(path.read_text())
    scores = {row['case']: row['B'] for row in rows}
    if len(rows) != 16 or len(scores) != 16:
        raise ValueError(f'Expected 16 unique development cases in {path}')
    return scores


def rejection(row):
    if row['full_task_complete']:
        return '终点'
    return str(row['first_rejection']) if row['first_rejection'] is not None else '未拒绝，未完成'


def report(args):
    lines = ['# GFR39 与 GFR27 的无教师配对评测', '',
             '按种子、训练步和案例名配对。步数差为 B_barrier 减去 GFR27 B 的连续通过步数。', '',
             '| 训练步 | 种子 | B_barrier 完成/16 | GFR27 B 完成/16 | 多走 | 相等 | 少走 | 配对中位步数差 |',
             '| --- | --- | --- | --- | --- | --- | --- | --- |']
    tables = []
    missing = []
    for step in MILESTONES:
        pairs = {}
        for seed in SEEDS:
            rel = Path(f'seed_{seed}') / f'eval_{step:05}.json'
            if not (args.out / rel).is_file():
                continue
            if not (args.baseline / rel).is_file():
                missing.append(f'- 缺少基线 `{rel}`')
                continue
            new, old = (read_scores(folder / rel) for folder in (args.out, args.baseline))
            if new.keys() != old.keys() or (pairs and new.keys() != next(iter(pairs.values()))[0].keys()):
                raise ValueError(f'Mismatched cases for {rel}')
            pairs[seed] = (new, old)
            delta = [new[k]['accepted'] - old[k]['accepted'] for k in new]
            wins, ties = sum(v > 0 for v in delta), delta.count(0)
            counts = [sum(row['full_task_complete'] for row in scores.values()) for scores in (new, old)]
            lines.append(f'| {step} | {seed} | {counts[0]} | {counts[1]} | {wins} | {ties} | '
                         f'{len(delta) - wins - ties} | {median(delta):+.1f} |')
        if pairs:
            headers = ['案例'] + [f'{label} {seed}' for seed in pairs for label in ('B_barrier', 'GFR27 B')]
            tables.extend(['', f'## {step} 步的首次拒绝步（从 1 起）', '',
                           '| ' + ' | '.join(headers) + ' |', '| ' + '--- | ' * len(headers)])
            for case in next(iter(pairs.values()))[0]:
                cells = [rejection(scores[case]) for pair in pairs.values() for scores in pair]
                tables.append('| ' + ' | '.join([case, *cells]) + ' |')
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
    for sub in (run, commands.add_parser('report')):
        sub.add_argument('--out', type=Path, default=OUTPUT)
        sub.add_argument('--baseline', type=Path, default=BASELINE)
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
    if args.baseline.resolve() in (args.out.resolve(), *args.out.resolve().parents):
        parser.error('output must be outside the read-only baseline')
    if args.command == 'train':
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
