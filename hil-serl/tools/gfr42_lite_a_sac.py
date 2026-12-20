"""GFR42: GFR41's diverse B arm with high-resolution joint margins and passive drift."""
import argparse
from collections import Counter
import copy
from dataclasses import asdict
import gc
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

if not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools import gfr40_bounded_reg_sac as g40
from tools import gfr41_diverse_env_sac as g41

OUTPUT = Path('outputs/gfr42_lite_a_40k')
POOL = g41.OUTPUT / 'pool/train_pool.json'
ACTOR_DIM = 170
MARGIN_SCALE = .005
DRIFT_SCALE = .002
ACTOR_CONFIG = dict(actor_dim=ACTOR_DIM, margin_scale=MARGIN_SCALE, drift_scale=DRIFT_SCALE)


def _numpy_obs(obs, margins):
    # Match the stored post-margin precision on both paths. Form the small
    # difference in float64 so pi * current_margin is not rounded a second time.
    drift = (margins[..., :14] - obs[..., 100:114].astype(float) * np.pi).astype(obs.dtype)
    # Keep saturated tanh channels one representable value inside (-1, 1).
    bound = 1. - float(np.finfo(obs.dtype).eps) / 2
    extra = np.concatenate((margins / MARGIN_SCALE, drift / DRIFT_SCALE), axis=-1)
    lite = np.tanh(extra).clip(-bound, bound)
    return np.concatenate((obs, lite), axis=-1).astype(obs.dtype, copy=False)


def actor_obs_from_feature(x):
    """Read GFR27 replay rows, preserving batch axes, dtype and tensor device."""
    if x.shape[-1] != 253:
        raise ValueError('Expected 253 critic features')
    obs = x[..., :128]
    margins = x[..., 168:252].reshape(*x.shape[:-1], 28, 3)[..., 0]
    # Subtract in double precision. GFR27 has already rounded post margins
    # to float32 on disk, so large lower slacks can retain some quantization.
    if torch.is_tensor(x):
        drift = (margins[..., :14].double() - obs[..., 100:114].double() * math.pi).to(x.dtype)
        extra = torch.cat((margins / MARGIN_SCALE, drift / DRIFT_SCALE), dim=-1)
        bound = 1. - torch.finfo(x.dtype).eps / 2
        return torch.cat((obs, extra.tanh().clamp(-bound, bound)), dim=-1)
    return _numpy_obs(obs, margins)


def actor_obs_from_env(obs, geo):
    """Kinematics only. Do not build wall features or call LocalGeometry.extract."""
    from tools import gfr27_seed_pair as g27

    z = np.asarray(obs, dtype=float)
    if z.shape != (128,):
        raise ValueError('Expected a single 128-dimensional observation')
    e, aq, ax = g27.analytic_constraint_matrices(geo, z[:2] * [1., .1], z[4:18] * np.pi)
    drift = .005 * (np.linalg.pinv(aq, rcond=1e-10) @ (-2 * e - ax @ (z[2:4] * [1., .1])))
    margins = z[100:128] * np.pi + np.r_[drift, -drift]
    # GFR27.feature stores both slices as float32. Feeding the unrounded drift
    # directly would disagree with replay by up to ~1e-4 for multi-radian slacks.
    return _numpy_obs(z.astype(np.float32), margins.astype(np.float32))


class LiteAGaussianActor(nn.Module):
    """GFR3 GaussianActor with a wider first layer and fixed Lite-A normalization."""
    def __init__(self, mean, scale):
        super().__init__()
        mean = torch.as_tensor(mean, dtype=torch.float32)[:128]
        scale = torch.as_tensor(scale, dtype=torch.float32)[:128]
        if mean.shape != (128,) or scale.shape != (128,):
            raise ValueError('Expected at least 128 demo means and scales')
        self.register_buffer('mean', F.pad(mean, (0, ACTOR_DIM - 128)))
        self.register_buffer('scale', F.pad(scale, (0, ACTOR_DIM - 128), value=1.))
        self.net = nn.Sequential(nn.Linear(ACTOR_DIM, 256), nn.ReLU(), nn.Linear(256, 256), nn.ReLU(),
                                 nn.Linear(256, 2), nn.Tanh())
        self.log_std = nn.Linear(256, 2)
        nn.init.zeros_(self.log_std.weight)
        nn.init.constant_(self.log_std.bias, -3.)

    def forward(self, obs):
        return self.net((obs - self.mean) / self.scale)

    def sample(self, obs, deterministic=False):
        hidden = self.net[:4]((obs - self.mean) / self.scale)
        mu = self.net[4](hidden)
        if deterministic:
            return torch.tanh(mu), None
        log_std = self.log_std(hidden).clamp(-5., 1.)
        dist = torch.distributions.Normal(mu, log_std.exp())
        pre = dist.rsample()
        logp = (dist.log_prob(pre) - 2. * (math.log(2.) - pre - F.softplus(-2. * pre))).sum(-1, keepdim=True)
        return torch.tanh(pre), logp


def jitter_lite_a_obs(obs170, jitter_scale):
    """Preserve GFR40's 128-wide RNG draws and constant-feature mask."""
    if obs170.shape[-1] != ACTOR_DIM or jitter_scale.shape[-1] not in (128, ACTOR_DIM):
        raise ValueError('Expected 170 actor features and 128 or 170 scales')
    noisy = g40.jitter_actor_obs(obs170[..., :128], jitter_scale[..., :128])
    return torch.cat((noisy[..., :100], obs170[..., 100:]), dim=-1)


class GeoActorAdapter:
    """Expose GFR27's observation interface for deterministic rollouts and probes."""
    def __init__(self, actor, geo, device):
        self.actor, self.geo, self.device = actor, geo, torch.device(device)
        self.infer_ms = []

    @torch.no_grad()
    def _infer(self, obs, forward, **kwargs):
        start = time.perf_counter()
        raw = obs.detach().cpu().numpy()
        if raw.ndim == 1:
            inputs = actor_obs_from_env(raw, self.geo)
        elif raw.ndim == 2:
            inputs = np.stack([actor_obs_from_env(row, self.geo) for row in raw])
        else:
            raise ValueError('Expected a vector or batch of observations')
        result = forward(torch.as_tensor(inputs, device=self.device), **kwargs)
        if self.device.type == 'cuda':
            torch.cuda.current_stream(self.device).synchronize()
        self.infer_ms.append((time.perf_counter() - start) * 1000.)
        return result

    def __call__(self, obs):
        return self._infer(obs, self.actor)

    def sample(self, obs, deterministic=False):
        return self._infer(obs, self.actor.sample, deterministic=deterministic)


def training_records(args):
    """Use GFR41's entire verifier and scheduler, including paired and source hashes."""
    pool = args.pool.resolve()
    manifest = json.loads(pool.read_text())
    # GFR41 can also prepare smaller experiments. Check the candidate design
    # before filtering invalid starts, without requiring 128 valid episodes.
    if len(set(manifest['models'])) != 32 or manifest['trajs_per_install'] != 4:
        raise ValueError('Expected the GFR41 pool of 32 installations x 4 trajectories')
    options = SimpleNamespace(paired=args.paired, seed=args.seed, out=pool.parent.parent)
    if pool == options.out / 'pool/train_pool.json':
        return g41.training_records(options)
    # GFR41 expects a fixed relative path. Alias a custom manifest without
    # copying the pool or writing anything into either experiment directory.
    with TemporaryDirectory() as tmp:
        options.out = Path(tmp)
        (options.out / 'pool').mkdir()
        (options.out / 'pool/train_pool.json').symlink_to(pool)
        return g41.training_records(options)


def load_training(g27, baseline, device, seed):
    """Match GFR27's independent critic RNG stream and GFR39's terminal strata."""
    with np.load(baseline / 'demonstrations.npz') as z:
        torch.manual_seed(seed)
        actor = LiteAGaussianActor(z['mean'], z['scale']).to(device)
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

    torch.manual_seed(seed + 1000)
    qs = nn.ModuleList([g40.BoundedScheduledCritic(g27.JointCritic(device)).to(device) for _ in range(2)])
    for q in qs:
        q.base.base.mean.copy_(actor.mean[:128])
        q.base.base.scale.copy_(actor.scale[:128])
    targets = copy.deepcopy(qs).requires_grad_(False)
    log_alpha = torch.tensor(math.log(.01), dtype=torch.float32, device=device, requires_grad=True)
    learner = g40.Learner(actor, qs, targets, torch.optim.AdamW(g40.actor_param_groups(actor), lr=1e-4),
                          torch.optim.Adam(qs.parameters(), lr=3e-4), log_alpha,
                          torch.optim.Adam([log_alpha], lr=1e-4))
    return learner, static, ids, fit, anchors


def update(g27, learner, demo, online, fit, anchor_ids, failures, barrier, logging, jitter_scale):
    """GFR40 update with Lite-A at the three actor inputs, clean 253-D physics throughout."""
    actor, qs, targets, actor_opt, q_opt, log_alpha, alpha_opt = learner
    x, a, r, n, t = g27.combine([demo, online.draw(128)])
    with torch.no_grad():
        nxt, logp = actor.sample(actor_obs_from_feature(n))
        y = g40.td_target(targets, n, nxt, logp, log_alpha, r, t)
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

    qs.requires_grad_(False)
    try:
        action, logp = actor.sample(jitter_lite_a_obs(actor_obs_from_feature(x), jitter_scale))
        q_actor = torch.minimum(*(g40.actor_bounded_q(q, x, action, barrier.actor_joint_gate) for q in qs))
        policy = (log_alpha.exp().detach() * logp - q_actor).mean()
        demo_obs = jitter_lite_a_obs(actor_obs_from_feature(demo[0]), jitter_scale)
        imitation = F.mse_loss(actor(demo_obs), demo[1])
        actor_opt.zero_grad(set_to_none=True)
        if logging:
            safety, active, oob = barrier(x, action, diagnostics=True)
            values = torch.cat([p.detach() for p in predictions])
            metrics = dict(q_loss=qloss.detach(), q_mean=values.mean(), q_max=values.max(), q_min=values.min(),
                           bc_loss=imitation.detach(), policy_loss=policy.detach(),
                           barrier_loss=safety.detach(), barrier_active_frac=active, oob_frac=oob,
                           grad_norm_policy=g40.grad_norm(policy, actor), grad_norm_barrier=g40.grad_norm(safety, actor),
                           grad_norm_bc=g40.grad_norm(imitation, actor))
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


def checkpoint(root, step, learner, online, teacher):
    actor = learner.actor.state_dict()
    torch.save(dict(state_dict=actor, **ACTOR_CONFIG), root / f'B_{step:05}.pt')
    torch.save(dict(actor=actor, critics=learner.qs.state_dict(), target=learner.targets.state_dict(),
                    log_alpha=learner.log_alpha.detach()), root / f'SAC_{step:05}.pt')
    for label, bank in [('student', online), ('teacher', teacher)]:
        keys = ('obs', 'act', 'reward', 'next_obs', 'terminal')
        np.savez_compressed(root / f'{label}_{step:05}.npz',
                            **{k: v[:bank.size].cpu().numpy() for k, v in zip(keys, bank.rows)})


def evaluate(g27, root, step, learner, records, env, device, smoke):
    scores, timings = [], []
    devices = [device.index or 0] if device.type == 'cuda' else []
    with torch.random.fork_rng(devices=devices):
        for idx, rec in enumerate(records):
            env._model_records = [rec]
            assert rec['valid'] and rec['model'] == rec['true_model']
            env.reset(seed=11, options={'trajectory_index': 0})
            gc.collect()
            geo = g27.LocalGeometry(rec['true_model'])
            adapter = GeoActorAdapter(learner.actor, geo, device)
            now = time.perf_counter()
            result = g27.rollout(env, geo, adapter, device)
            result['audited_wall_s'] = time.perf_counter() - now
            # Snapshot only deterministic calls, before the stochastic probe.
            result.update(latency_stats(adapter.infer_ms))
            timings.extend(adapter.infer_ms)
            row = dict(case=rec['case'], B=result)
            if not smoke and idx in (0, 2, 4, 6):
                path = Path('outputs/gfr_critic_repair_gpu_20261127_r2/baseline')
                with np.load(path / (rec['case'].replace('/', '__') + '.npz')) as d:
                    state = d['states'][min(10, len(d['states']) - 1)]
                row['critic_branches'] = g27.probe(env, geo, adapter, learner.qs, learner.log_alpha,
                                                   device, state, 2 * (len(env._traj['x']) - 1), 1200 + idx)
            scores.append(row)
            del adapter, geo
    g27.dump(root / f'eval_{step:05}.json', scores)
    return latency_stats(timings)


def latency_stats(samples):
    return dict(lite_a_infer_ms_mean=float(np.mean(samples)),
                lite_a_infer_ms_p95=float(np.percentile(samples, 95)),
                lite_a_infer_count=len(samples))


def train(args):
    barrier = g40.SmoothBarrier()
    for name in ('preflight.json', 'demonstrations.npz', 'terminal_fit.npz'):
        if not (args.baseline / name).is_file():
            raise FileNotFoundError(args.baseline / name)
    from tools import gfr27_seed_pair as g27

    g27.require_memory_limit()
    g27.install_guards()
    device = g27.cuda_device()
    seed = args.seed
    root = (args.out / 'smoke' if args.smoke else args.out) / f'seed_{seed}'
    records = training_records(args)
    dev = g27.read(args.paired / 'records.json')
    g41._check_dev(dev)
    if args.smoke:
        dev = dev[:2]
    learner, static, ids, fit, anchors = load_training(g27, args.baseline, device, seed)
    jitter_scale = g40.observation_scales(static[0], learner.actor.scale[:128])
    installations = torch.unique(static[0][:, 40:64].cpu(), dim=0)
    torch.manual_seed(seed + 2000)
    np.random.seed(seed + 2000)
    online = g27.Bank(args.steps, device)
    teacher = g27.Bank(args.steps, device)
    failures = []
    visited_models, visited_cases = set(), set()
    root.mkdir(parents=True, exist_ok=False)
    g27.dump(root / 'design.json', dict(
        seed=seed, arm='B_lite_a', smoke=args.smoke, baseline=str(args.baseline),
        pool_sha256=g41._sha(args.pool), pool=str(args.pool), online_cases=len(records),
        online_installations=len({r['model'] for r in records}), actor_features=ACTOR_DIM,
        **ACTOR_CONFIG, jitter_free_slice=[100, ACTOR_DIM],
        drift_encoding='GFR27 float32 post-margin minus current lower margin in float64',
        episode_schedule=[r['case'] for r in records],
        initial_actor=g27.fingerprint(learner.actor), random_critics=[g27.fingerprint(q) for q in learner.qs],
        supervised_failure_rows=len(anchors[0]), supervised_goal_rows=len(anchors[1]),
        shared_static_demo_rows=[len(i) for i in ids], shared_bc_weight=1, steps_per_seed=args.steps,
        timepoints=args.eval_steps, actor_lr=1e-4, critic_lr=3e-4, alpha_lr=1e-4, gamma=g40.GAMMA,
        q_limits=[g40.Q_MIN, g40.Q_MAX], q_statistics='both heads, replay TD batch before update',
        actor_weight_decay=g40.ACTOR_WEIGHT_DECAY, actor_weight_l2='matrix norm after update',
        install_noise_std=g40.INSTALL_NOISE_STD, state_noise_std=g40.STATE_NOISE_STD,
        unique_installations=len(installations), active_install_dims=int((jitter_scale[40:64] > 1e-6).sum()),
        rollout='deterministic mean, clean observations',
        barrier=asdict(barrier), ramp_depths_SI=[.001, .001, .05], max_slope_multiplier=10,
        fractions='any active or violated endpoint plane per sampled action, over 256 rows',
        gradient_norms='actor parameter L2 before global clipping, policy excludes barrier and BC',
        demo_batch='80 static + 16 recovery + 16 braking + 16 live teacher (static until takeover)',
        q_batch='128 demo + 128 student, anchors 32 failures + 32 goals + 16 live failures when present',
        dev_cases=[rec['case'] for rec in dev],
        device=torch.cuda.get_device_name() if device.type == 'cuda' else str(device)))

    env = g27.make_env(records[0])
    geo = None
    latency = {}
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
                    rec = records[episode % len(records)]
                    if geo is not None and model != rec['model']:
                        geo = None
                        gc.collect()
                    env._model_records = [rec]
                    obs, _ = env.reset(seed=seed, options={'trajectory_index': 0})
                    if geo is None:
                        model = rec['model']
                        geo = g27.LocalGeometry(model)
                    visited_models.add(model)
                    visited_cases.add(rec['case'])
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
                    inputs = actor_obs_from_env(obs, geo)
                    act = learner.actor(torch.as_tensor(inputs, device=device)).cpu().numpy()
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
                                 barrier, logging, jitter_scale)
                if logging:
                    row = dict(seed=seed, student_steps=step, updates_each=step, episode=episode,
                               case=rec['case'], unique_installs_visited=len(visited_models),
                               unique_cases_visited=len(visited_cases), **counters, **metrics)
                    learning.write(json.dumps(row, allow_nan=False) + '\n')
                    g27.dump(root / 'status.json', dict(phase='training', **row))
                if evaluating:
                    checkpoint(root, step, learner, online, teacher)
                    g27.dump(root / 'status.json', dict(phase='unassisted_evaluation', **row))
                    saved = g27.pack_state(env)
                    geo = None
                    gc.collect()
                    latency = evaluate(g27, root, step, learner, dev, env, device, args.smoke)
                    gc.collect()
                    if not reset and step < args.steps:
                        env._model_records = [rec]
                        env.reset(seed=seed, options={'trajectory_index': 0})
                        np.testing.assert_allclose(g27.unpack_state(env, saved), obs, rtol=0, atol=1e-6)
                        geo = g27.LocalGeometry(model)
            g27.dump(root / 'status.json', dict(phase='finished', **row, **latency))
    finally:
        env.close()


def failure_kind(score):
    """Classify a failed rollout from the first rejected DirectOnly candidate."""
    candidate = score.get('rejected_candidate') or {}
    margin = candidate.get('joint_limit_margin_rad')
    clearance = candidate.get('d_actual_m')
    joint = margin is not None and margin < -1e-9
    wall = ((clearance is not None and clearance < .005 - 1e-9)
            or candidate.get('endpoint_contact') or candidate.get('swept_contact'))
    if joint and wall:
        return 'both'
    if joint:
        return 'joint'
    return 'wall' if wall else 'other'


def report(args):
    sources = {'GFR42': args.out, 'GFR41': args.gfr41, 'GFR40': args.gfr40, 'GFR27 B': args.baseline}
    headers = ['训练步', '种子', *(f'{label} 完成/16' for label in sources)]
    for ref in list(sources)[1:]:
        headers.extend(f'对 {ref} {stat}' for stat in ('胜', '平', '负', '配对中位步数差'))

    def row(cells):
        return '| ' + ' | '.join(map(str, cells)) + ' |'

    lines = ['# GFR42、GFR41、GFR40 与 GFR27 的无教师配对评测', '',
             '按训练步、种子和案例名配对。胜平负按连续通过步数判定。步数差为 GFR42 减去参照组。', '',
             row(headers), row(['---'] * len(headers))]
    failures = ['', '## 失败类型拆解', '',
                '按里程碑汇总已配对的种子。以首次拒绝候选的关节余量和 5 mm 净空线或接触记录判定。'
                '两项同时违约单列，其他含无拒绝记录的未完成案例。', '',
                '| 训练步 | 组别 | 案例数 | 失败数 | 关节限位 | 碰壁 | 两者同时 | 其他 |',
                row(['---'] * 8)]
    tables, missing = [], []
    cases = None
    for step in g40.MILESTONES:
        pairs = {}
        for seed in g40.SEEDS:
            rel = Path(f'seed_{seed}') / f'eval_{step:05}.json'
            if not (args.out / rel).is_file():
                continue
            absent = [name for name, folder in sources.items() if not (folder / rel).is_file()]
            if absent:
                missing.append(f'- 缺少 {"、".join(absent)} 的 `{rel}`')
                continue
            scores = [g40.read_scores(folder / rel) for folder in sources.values()]
            if cases is None:
                cases = list(scores[0])
            if any(s.keys() != set(cases) for s in scores):
                raise ValueError(f'Mismatched cases for {rel}')
            pairs[seed] = scores
            counts = [sum(r['full_task_complete'] for r in s.values()) for s in scores]
            stats = [v for ref in scores[1:] for v in g40.paired_stats(scores[0], ref)]
            lines.append(row([step, seed, *counts, *stats]))
        if pairs:
            for i, name in enumerate(sources):
                counts = Counter(failure_kind(r) for group in pairs.values()
                                 for r in group[i].values() if not r['full_task_complete'])
                failures.append(row([step, name, len(pairs) * 16, sum(counts.values()),
                                     counts['joint'], counts['wall'], counts['both'], counts['other']]))
            columns = ['案例'] + [f'{name} {seed}' for seed in pairs for name in sources]
            tables.extend(['', f'## {step} 步的首次拒绝步（从 1 起）', '',
                           row(columns), row(['---'] * len(columns))])
            for case in cases:
                tables.append(row([case, *(g40.rejection(s[case]) for group in pairs.values() for s in group)]))
    if tables:
        lines.extend(failures)
    else:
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
        sub.add_argument('--baseline', type=Path, default=g40.BASELINE)
    run.add_argument('--paired', type=Path, default=g41.PAIRED)
    run.add_argument('--pool', type=Path, default=POOL)
    run.add_argument('--seed', type=int, choices=g40.SEEDS, default=11)
    run.add_argument('--steps', type=int, default=40000)
    run.add_argument('--eval-steps', nargs='+', type=int)
    run.add_argument('--smoke', action='store_true', help='200 steps and two dev cases under OUT/smoke')
    compare.add_argument('--gfr41', type=Path, default=g41.OUTPUT)
    compare.add_argument('--gfr40', type=Path, default=g40.OUTPUT)
    args = parser.parse_args(argv)
    for reference in (args.baseline, getattr(args, 'gfr41', g41.OUTPUT), getattr(args, 'gfr40', g40.OUTPUT),
                      getattr(args, 'paired', g41.PAIRED), g41.ORIGINAL / 'gfr_shared_distill_gpu_20261126'):
        if args.out.resolve().is_relative_to(reference.resolve()):
            parser.error('output must be outside the read-only references')
    if args.command == 'train':
        pool = args.pool.resolve()
        if pool.parent.name == 'pool' and args.out.resolve().is_relative_to(pool.parent):
            parser.error('output must be outside the training pool')
        if args.smoke:
            args.steps, args.eval_steps = 200, [200]
        if args.steps < 1:
            parser.error('--steps must be positive')
        if args.eval_steps is None:
            args.eval_steps = [s for s in g40.MILESTONES if s < args.steps] + [args.steps]
        if any(s < 1 or s > args.steps for s in args.eval_steps):
            parser.error('evaluation steps must be within the training run')
        args.eval_steps = sorted(set(args.eval_steps))
    return args


def main(argv=None):
    args = arguments(argv)
    return train(args) if args.command == 'train' else report(args)


if __name__ == '__main__':
    main()
