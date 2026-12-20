"""GFR43: stratified centimetre remounts, wide normalization and cosine Lite-A SAC.

Run prepare, train (once per seed), then report from the worktree root.
Only prepare and train import the simulator.
"""
import argparse
from collections import Counter
from dataclasses import asdict
import gc
import hashlib
from itertools import zip_longest
import json
import math
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

if not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    sys.path.insert(1, str(Path(__file__).resolve().parents[1] / 'examples'))

from tools import gfr40_bounded_reg_sac as g40
from tools import gfr41_diverse_env_sac as g41
from tools import gfr42_lite_a_sac as g42
from tools.gfr42_lite_a_sac import checkpoint, evaluate

OUTPUT = Path('outputs/gfr43_cm_remount_60k')
EXTRA = Path('outputs/gfr43_cm_remount/cm_bench/manifest.json')
MILESTONES = (20000, 40000, 60000)
TIERS = ('1x', 'cm0.5', 'cm1.0', 'cm1.5', 'cm2.0')
INSTALL_TIERS = ('1x',) * 8 + tuple(t for t in TIERS for _ in range(8))
INSTALL = slice(40, 64)
INSTALL_NOISE_STD = .05
ACTOR_LR, CRITIC_LR, MIN_LR_RATIO = 1e-4, 3e-4, .1


def cm_scales(cm):
    """Per-axis half widths in metres and radians, in GFR2.perturb_model order."""
    wheel = [cm * .01] * 3 + [np.deg2rad(.5 * cm)] * 3
    base = [cm * .001] * 3 + [np.deg2rad(.2 * cm)] * 3
    handle = [np.deg2rad(.5 * cm)] + [np.deg2rad(.2 * cm)] * 3
    return np.r_[wheel, base, base, handle, handle]


def tier_scales():
    narrow = np.r_[np.tile([.0005] * 3 + [np.deg2rad(.1)] * 3, 3),
                   np.tile([np.deg2rad(.25)] + [np.deg2rad(.1)] * 3, 2)]
    return {'1x': narrow, **{tier: cm_scales(float(tier[2:])) for tier in TIERS[1:]}}


def compute_wide_normalization(demo_mean, demo_scale, pool_install_obs):
    """Blend only the cached installation features, weighting each valid start once."""
    mean, scale = (np.array(v, dtype=float, copy=True) for v in (demo_mean, demo_scale))
    obs = np.asarray(pool_install_obs, dtype=float)
    if mean.shape != (128,) or scale.shape != (128,) or obs.ndim != 2 or obs.shape[1] != 24 or not len(obs):
        raise ValueError('Expected 128 demo statistics and a nonempty N x 24 installation array')
    if not all(np.isfinite(v).all() for v in (mean, scale, obs)) or (scale <= 0).any():
        raise ValueError('Expected finite features and positive scales')
    mean[INSTALL] = .5 * (mean[INSTALL] + obs.mean(axis=0))
    scale[INSTALL] = np.maximum(scale[INSTALL], np.maximum(obs.std(axis=0), .05))
    abs_max = np.max(np.abs((obs - mean[INSTALL]) / scale[INSTALL]))
    return mean, scale, float(abs_max)


def stratified_episode_schedule(records, seed):
    """Match within tiers, then interleave without replacement, skipping exhausted tiers."""
    groups = {tier: [] for tier in TIERS}
    for record in records:
        groups[record['tier']].append(record)
    # Only the original 1x models share trajectories. All fresh signatures are
    # globally unique by construction, so the five matchings are independent.
    rounds = [g41.diverse_episode_schedule(group, seed + i)
              for i, group in enumerate(groups.values())]
    order = [rec for row in zip_longest(*rounds) for rec in row if rec is not None]
    prefix = order[:30]
    if ([r['tier'] for r in prefix] != list(TIERS) * 6
            or len({r['model'] for r in prefix}) != 30
            or len(g41._signatures(prefix, 'trajectory_signature')) != 30):
        raise ValueError('Cannot schedule 30 distinct installations and trajectories across five tiers')
    return order


def _extra_paths(args):
    paths = list(args.extra_exclude)
    if EXTRA.is_file():
        paths.append(EXTRA)
    return sorted({p.resolve() for p in paths})


def _extra_exclusions(paths, excluded, hashes):
    """Include invalid starts as well as any separately listed benchmark signatures."""
    for path in paths:
        hashes[str(path)] = g41._sha(path)
        payload = json.loads(path.read_text())
        if isinstance(payload, list):
            payload = {'records': payload}
        rows = payload.get('records', []) + payload.get('invalid_records', [])
        for key in g41.SIGNATURES:
            values = payload.get(key + 's', [])
            if not isinstance(values, list):
                raise ValueError(f'Invalid {key} list in {path}')
            signatures = g41._signatures(rows + [{key: v} for v in values], key)
            excluded[key] = sorted(set(excluded[key]) | signatures)


def _demo_digest(path):
    """Hash the large replay archive without loading the entire file into RAM."""
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def prepare(args):
    from tools import gfr2_prepare_shared as g2

    if g2.ROOT != g41.ROOT:
        raise ValueError('GFR2 must be imported from this worktree')
    data = g41.ROOT / 'hil-serl/data/aviator'
    trajs = data / 'trajectory_source/trajs'
    base = g41.ROOT / 'reference/rocos-mujoco/model/aviator.xml'
    dataset = args.original.resolve() / 'gfr_shared_distill_gpu_20261126/dataset'
    paired = args.paired.resolve() / 'records.json'
    manifests = [dataset / 'development.json', dataset / 'heldout.json', paired]
    pool = args.out.resolve() / 'pool'
    demo = args.baseline.resolve() / 'demonstrations.npz'
    with np.load(demo) as z:
        demo_mean, demo_scale = z['mean'], z['scale']
    sources = [base, Path(__file__).resolve(), Path(g2.__file__).resolve(),
               Path(g41.__file__).resolve(), Path(__file__).with_name('gfr1_remount_pilot.py').resolve(),
               Path(__file__).with_name('gfr1_prepare_shared_remount.py').resolve()]
    hashes = {str(p): g41._sha(p) for p in sources}
    demo_sha256 = _demo_digest(demo)
    scales = tier_scales()
    rng = np.random.default_rng(args.pool_seed)
    parameters = [rng.uniform(-1, 1, 26) * scales[tier] for tier in INSTALL_TIERS[8:]]
    env = g2.SharedProposalEnv(str(data / 'manifold_phi_stale_pitch-10deg'), str(base),
                               str(data / 'trajectory_source'))
    records, models, invalid, starts = [], [], [], []
    extras = _extra_paths(args)
    try:
        excluded = g41._exclusions(g2, env, manifests, trajs, hashes)
        _extra_exclusions(extras, excluded, hashes)
        seen = set(excluded['trajectory_signature'])
        eligible = {}
        for path in sorted((trajs / 'rl_train').glob('*.npz')):
            signature = g2.trajectory_signature(path)
            if signature not in seen:
                eligible[path] = signature
                seen.add(signature)
        allocation = g41.allocate_trajectories(eligible, extra_installs=40, trajs_per_install=4,
                                               seed=args.pool_seed)
        pool.mkdir(parents=True, exist_ok=False)
        for i, (name, paths) in enumerate(allocation.items()):
            tier = INSTALL_TIERS[i]
            model = (dataset if i < 8 else pool) / f'{name}.xml'
            if i >= 8:
                g2.perturb_model(base, model, parameters[i - 8])
            hashes[str(model)] = g41._sha(model)
            models.append(str(model))
            local = g2.initialize(env, paths, [(name, model, 0.)])
            if Counter(Path(r['trajectory_path']) for r in local) != Counter(paths):
                raise ValueError(f'Incomplete initialization for {name}')
            geometry = g2.geometry_signature(env.fk.model)
            for rec in local:
                path = Path(rec['trajectory_path'])
                hashes[str(path)] = g41._sha(path)
                rec.update(tier=tier, true_model=str(model), estimated_model=str(model),
                           geometry_signature=geometry, trajectory_signature=eligible[path])
                if not rec['valid']:
                    invalid.append(rec)
                    continue
                env._model_records = [rec]
                obs, _ = env.reset(options={'trajectory_index': 0})
                if obs.shape != (128,):
                    raise ValueError('Expected 128 actor features')
                starts.append(obs[INSTALL].copy())
                records.append(rec)
            print(name, tier, 'valid', sum(r['valid'] for r in local), '/', len(local), flush=True)
    finally:
        env.close()

    _verify_candidates(records, invalid, models, excluded)
    starts = np.asarray(starts, dtype=float)
    mean, scale, peak = compute_wide_normalization(demo_mean, demo_scale, starts)
    stats = dict(candidates=len(records) + len(invalid), valid=len(records),
                 invalid_cases=[r['case'] for r in invalid], installs=len(models),
                 valid_installs=len({r['model'] for r in records}),
                 unique_trajectories=len(g41._signatures(records, 'trajectory_signature')),
                 tier_installs=dict(Counter(INSTALL_TIERS)), valid_by_tier=dict(Counter(r['tier'] for r in records)))
    payload = dict(records=records, invalid_records=invalid, models=models, stats=stats,
                   pool_seed=args.pool_seed, extra_installs=40, trajs_per_install=4,
                   scales={k: v.tolist() for k, v in scales.items()}, parameters=np.asarray(parameters).tolist(),
                   leakage_verified=True, excluded_signatures=excluded, source_hashes=hashes,
                   paired_sha256=hashes[str(paired)], demo_sha256=demo_sha256,
                   extra_exclude=list(map(str, extras)), wide_mean=mean.tolist(), wide_scale=scale.tolist(),
                   pool_install_mean=starts.mean(axis=0).tolist(), pool_install_std=starts.std(axis=0).tolist(),
                   pool_install_abs_max=peak)
    g2.dump(pool / 'train_pool.json', payload)
    print('Valid starts:', len(records), 'peak normalized installation feature:', peak)
    return payload


def _verify_candidates(records, invalid, models, excluded):
    candidates = records + invalid
    g41.verify_no_leakage(candidates, excluded)
    if (len(set(models)) != 48 or len(models) != 48
            or Counter(r['model'] for r in candidates) != {m: 4 for m in models}
            or len({r['case'] for r in candidates}) != 192):
        raise ValueError('Expected 48 installations x 4 unique cases')
    tiers = dict(zip(models, INSTALL_TIERS))
    geometry, trajectories = {}, {}
    for rec in candidates:
        model = rec['model']
        if (not model == rec['true_model'] == rec['estimated_model'] or rec['tier'] != tiers[model]
                or geometry.setdefault(model, rec['geometry_signature']) != rec['geometry_signature']):
            raise ValueError(f"Invalid model or tier: {rec['case']}")
        trajectories.setdefault(rec['trajectory_signature'], []).append(model)
    if len(set(geometry.values())) != 48:
        raise ValueError('Duplicate installation geometry')
    shared = [v for v in trajectories.values() if len(v) > 1]
    if len(trajectories) != 178 or len(shared) != 2 or any(set(v) != set(models[:8]) for v in shared):
        raise ValueError('Expected two shared originals and 176 distinct fresh trajectories')
    if any(r['valid'] is not True for r in records) or any(r['valid'] is not False for r in invalid):
        raise ValueError('Invalid training record partition')


def training_pool(args):
    pool = json.loads(args.pool.read_text())
    if pool.get('leakage_verified') is not True or pool['trajs_per_install'] != 4:
        raise ValueError('Unverified training pool')
    if pool['paired_sha256'] != g41._sha(args.paired / 'records.json'):
        raise ValueError('Paired cases have changed since prepare')
    if pool['demo_sha256'] != _demo_digest(args.baseline / 'demonstrations.npz'):
        raise ValueError('Demonstrations have changed since prepare')
    if not set(map(str, _extra_paths(args))).issubset(pool['extra_exclude']):
        raise ValueError('New exclusion manifest since prepare')
    for path, digest in pool['source_hashes'].items():
        if g41._sha(path) != digest:
            raise ValueError(f'Pool input changed since prepare: {path}')
    records = pool['records']
    _verify_candidates(records, pool['invalid_records'], pool['models'], pool['excluded_signatures'])
    for rec in records:
        if any(rec[k] not in pool['source_hashes'] for k in ('model', 'trajectory_path')):
            raise ValueError('Unverified training input')
    return stratified_episode_schedule(records, args.seed), pool


def load_training(g27, baseline, device, seed, wide_mean, wide_scale):
    """Preserve GFR42 initialization and optimizer references. Set all buffers before use."""
    bundle = g42.load_training(g27, baseline, device, seed)
    learner = bundle[0]
    mean, scale = (torch.as_tensor(v, dtype=torch.float32, device=device) for v in (wide_mean, wide_scale))
    if (mean.shape != (128,) or scale.shape != (128,) or not torch.isfinite(mean).all()
            or not torch.isfinite(scale).all() or (scale <= 0).any()):
        raise ValueError('Invalid wide normalization')
    learner.actor.mean[:128].copy_(mean)
    learner.actor.scale[:128].copy_(scale)
    for q in (*learner.qs, *learner.targets):
        q.base.base.mean.copy_(mean)
        q.base.base.scale.copy_(scale)
    return bundle


def jitter_cm_obs(obs170, jitter_scale, install_noise_std=INSTALL_NOISE_STD):
    """Noise in normalized units. Preserve joint margins and Lite-A bit for bit."""
    if obs170.shape[-1] != 170 or jitter_scale.shape[-1] not in (128, 170):
        raise ValueError('Expected 170 actor features and 128 or 170 scales')
    noisy = g40.jitter_actor_obs(obs170[..., :128], jitter_scale[..., :128], install_noise_std, .01)
    return torch.cat((noisy[..., :100], obs170[..., 100:]), dim=-1)


def cosine_lr(step, steps, initial_lr, min_lr_ratio=MIN_LR_RATIO):
    """One-based update index, including both endpoints."""
    if not 1 <= step <= steps:
        raise ValueError('Step outside training run')
    fraction = (step - 1) / max(1, steps - 1)
    return initial_lr * (min_lr_ratio + (1 - min_lr_ratio) * .5 * (1 + math.cos(math.pi * fraction)))


def set_learning_rates(learner, step, steps, min_lr_ratio):
    actor_lr = cosine_lr(step, steps, ACTOR_LR, min_lr_ratio)
    critic_lr = cosine_lr(step, steps, CRITIC_LR, min_lr_ratio)
    for optimizer, lr in ((learner.actor_opt, actor_lr), (learner.q_opt, critic_lr)):
        for group in optimizer.param_groups:
            group['lr'] = lr
    return actor_lr, critic_lr


def update(g27, learner, demo, online, fit, anchor_ids, failures, barrier, logging, jitter_scale,
           install_noise_std=INSTALL_NOISE_STD):
    """GFR42 SAC with gentler jitter on the policy and imitation inputs only."""
    actor, qs, targets, actor_opt, q_opt, log_alpha, alpha_opt = learner
    x, a, r, n, t = g27.combine([demo, online.draw(128)])
    with torch.no_grad():
        nxt, logp = actor.sample(g42.actor_obs_from_feature(n))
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
        action, logp = actor.sample(jitter_cm_obs(g42.actor_obs_from_feature(x), jitter_scale, install_noise_std))
        q_actor = torch.minimum(*(g40.actor_bounded_q(q, x, action, barrier.actor_joint_gate) for q in qs))
        policy = (log_alpha.exp().detach() * logp - q_actor).mean()
        demo_obs = jitter_cm_obs(g42.actor_obs_from_feature(demo[0]), jitter_scale, install_noise_std)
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
    records, pool = training_pool(args)
    dev = g27.read(args.paired / 'records.json')
    g41._check_dev(dev)
    if args.smoke:
        dev = dev[:2]
    learner, static, ids, fit, anchors = load_training(
        g27, args.baseline, device, seed, pool['wide_mean'], pool['wide_scale'])
    jitter_scale = g40.observation_scales(static[0], learner.actor.scale[:128])
    # A feature constant in narrow demos can vary in the centimetre pool.
    jitter_scale[INSTALL] = learner.actor.scale[INSTALL]
    torch.manual_seed(seed + 2000)
    np.random.seed(seed + 2000)
    online = g27.Bank(args.steps, device)
    teacher = g27.Bank(args.steps, device)
    failures = []
    visited_models, visited_cases, visited_tiers = set(), set(), set()
    root.mkdir(parents=True, exist_ok=False)
    g27.dump(root / 'design.json', dict(
        seed=seed, arm='B_cm_remount', smoke=args.smoke, baseline=str(args.baseline),
        pool_sha256=g41._sha(args.pool), pool=str(args.pool), online_cases=len(records),
        online_installations=len({r['model'] for r in records}), actor_features=g42.ACTOR_DIM,
        **g42.ACTOR_CONFIG, jitter_free_slice=[100, g42.ACTOR_DIM],
        drift_encoding='GFR27 float32 post-margin minus current lower margin in float64',
        episode_schedule=[r['case'] for r in records],
        initial_actor=g27.fingerprint(learner.actor), random_critics=[g27.fingerprint(q) for q in learner.qs],
        supervised_failure_rows=len(anchors[0]), supervised_goal_rows=len(anchors[1]),
        shared_static_demo_rows=[len(i) for i in ids], shared_bc_weight=1, steps_per_seed=args.steps,
        timepoints=args.eval_steps, actor_lr=ACTOR_LR, critic_lr=CRITIC_LR, alpha_lr=1e-4, gamma=g40.GAMMA,
        q_limits=[g40.Q_MIN, g40.Q_MAX], q_statistics='both heads, replay TD batch before update',
        actor_weight_decay=g40.ACTOR_WEIGHT_DECAY, actor_weight_l2='matrix norm after update',
        lr_schedule='cosine', min_lr_ratio=args.min_lr_ratio, tiers=TIERS,
        pool_install_abs_max=pool['pool_install_abs_max'],
        install_noise_std=args.install_noise_std, state_noise_std=g40.STATE_NOISE_STD,
        active_install_dims=int((jitter_scale[40:64] > 1e-6).sum()),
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
                    visited_tiers.add(rec['tier'])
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
                    inputs = g42.actor_obs_from_env(obs, geo)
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
                actor_lr, critic_lr = set_learning_rates(learner, step, args.steps, args.min_lr_ratio)
                metrics = update(g27, learner, g27.combine(parts), online, fit, anchors, failures,
                                 barrier, logging, jitter_scale, args.install_noise_std)
                if logging:
                    row = dict(seed=seed, student_steps=step, updates_each=step, episode=episode,
                               actor_lr=actor_lr, critic_lr=critic_lr, tier=rec['tier'],
                               unique_tiers_visited=len(visited_tiers),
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


def _row(cells):
    return '| ' + ' | '.join(map(str, cells)) + ' |'


def _summary(step, seed, scores):
    failed = Counter(g42.failure_kind(r) for r in scores if not r['full_task_complete'])
    total = len(scores)
    completed = total - sum(failed.values())
    return _row([step, seed, f'{completed}/{total}', f'{completed / total:.2%}',
                 failed['joint'], failed['wall'], failed['both'], failed['other']])


def report(args):
    refs = {'GFR42': args.gfr42, 'GFR41': args.gfr41, 'GFR27 B': args.baseline}
    summary_header = ['| 训练步 | 种子 | 完成数 | 完成率 | 关节限位 | 碰壁 | 两者同时 | 其他 |', _row(['---'] * 8)]
    lines = ['# GFR43 厘米级重装训练的无教师开发集评测', '',
             '## GFR43 完成率与失败类型', '',
             '按首次拒绝候选的关节余量、5 mm 净空线和接触记录分类。两者同时违约单列。'
             '60k 仅汇报 GFR43。', '', *summary_header]
    headers = ['训练步', '种子', 'GFR43 完成/16', *(f'{k} 完成/16' for k in refs)]
    headers.extend(f'对 {k} {s}' for k in refs for s in ('胜', '平', '负', '配对中位步数差'))
    paired, missing, cases = [], [], None
    for step in MILESTONES:
        combined = []
        for seed in g40.SEEDS:
            rel = Path(f'seed_{seed}/eval_{step:05}.json')
            if not (args.out / rel).is_file():
                continue
            scores = g40.read_scores(args.out / rel)
            if cases is None:
                cases = set(scores)
            if scores.keys() != cases:
                raise ValueError(f'Mismatched cases for {rel}')
            combined.extend(scores.values())
            lines.append(_summary(step, seed, scores.values()))
            if step != 40000:
                continue
            absent = [k for k, folder in refs.items() if not (folder / rel).is_file()]
            if absent:
                missing.append(f'- 缺少 {"、".join(absent)} 的 `{rel}`，跳过该种子的四方配对。')
                continue
            others = [g40.read_scores(folder / rel) for folder in refs.values()]
            if any(s.keys() != cases for s in others):
                raise ValueError(f'Mismatched cases for {rel}')
            counts = [sum(r['full_task_complete'] for r in s.values()) for s in (scores, *others)]
            stats = [v for ref in others for v in g40.paired_stats(scores, ref)]
            paired.append(_row([step, seed, *counts, *stats]))
        if combined:
            lines.append(_summary(step, '合计', combined))
    lines.extend(['', '## 40k 四方配对', '',
                  '同种子、同案例按连续通过步数比较。步数差为 GFR43 减去参照组。', ''])
    if paired:
        lines.extend([_row(headers), _row(['---'] * len(headers)), *paired])
    else:
        lines.append('尚无完整四方配对。')
    lines.extend(missing)
    smoke = []
    for seed in g40.SEEDS:
        path = args.out / f'smoke/seed_{seed}/eval_00200.json'
        if path.is_file():
            rows = json.loads(path.read_text())
            if len(rows) != 2 or len({r['case'] for r in rows}) != 2:
                raise ValueError(f'Expected two smoke cases in {path}')
            smoke.append(_summary(200, seed, [r['B'] for r in rows]))
    if smoke:
        lines.extend(['', '## Smoke 冒烟测试（不计入正式结果）', '', *summary_header, *smoke])
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / 'report.md'
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(path)


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    build = commands.add_parser('prepare')
    run = commands.add_parser('train')
    compare = commands.add_parser('report')
    for sub in (build, run, compare):
        sub.add_argument('--out', type=Path, default=OUTPUT)
        sub.add_argument('--baseline', type=Path, default=g40.BASELINE)
    for sub in (build, run):
        sub.add_argument('--paired', type=Path, default=g41.PAIRED)
        sub.add_argument('--extra-exclude', type=Path, action='append', default=[],
                         help=f'Additional benchmark manifest (repeatable). Auto-includes {EXTRA} if present.')
    build.add_argument('--original', type=Path, default=g41.ORIGINAL)
    build.add_argument('--pool-seed', type=int, default=20261221)
    run.add_argument('--pool', type=Path)
    run.add_argument('--seed', type=int, choices=g40.SEEDS, default=11)
    run.add_argument('--steps', type=int, default=60000)
    run.add_argument('--eval-steps', nargs='+', type=int)
    run.add_argument('--install-noise-std', type=float, default=INSTALL_NOISE_STD)
    run.add_argument('--min-lr-ratio', type=float, default=MIN_LR_RATIO)
    run.add_argument('--smoke', action='store_true', help='200 steps and two dev cases under OUT/smoke')
    compare.add_argument('--gfr42', type=Path, default=g42.OUTPUT)
    compare.add_argument('--gfr41', type=Path, default=g41.OUTPUT)
    args = parser.parse_args(argv)
    original = getattr(args, 'original', g41.ORIGINAL) / 'gfr_shared_distill_gpu_20261126'
    references = (args.baseline, g40.BASELINE, g40.OUTPUT, g41.OUTPUT, g42.OUTPUT, original,
                  getattr(args, 'paired', g41.PAIRED), getattr(args, 'gfr41', g41.OUTPUT),
                  getattr(args, 'gfr42', g42.OUTPUT), EXTRA.parent)
    if any(args.out.resolve().is_relative_to(p.resolve()) for p in references):
        parser.error('output must be outside the read-only references')
    if args.command == 'prepare' and args.pool_seed < 0:
        parser.error('--pool-seed must be nonnegative')
    if args.command == 'train':
        args.pool = args.pool or args.out / 'pool/train_pool.json'
        if args.pool.resolve().parent.name == 'pool' and args.out.resolve().is_relative_to(args.pool.resolve().parent):
            parser.error('output must be outside the training pool')
        if args.smoke:
            args.steps, args.eval_steps = 200, [200]
        if args.steps < 1 or not 0 <= args.min_lr_ratio <= 1:
            parser.error('expected positive steps and a minimum LR ratio in [0, 1]')
        if not math.isfinite(args.install_noise_std) or args.install_noise_std < 0:
            parser.error('expected finite nonnegative installation noise')
        if args.eval_steps is None:
            args.eval_steps = [s for s in MILESTONES if s < args.steps] + [args.steps]
        if any(s < 1 or s > args.steps for s in args.eval_steps):
            parser.error('evaluation steps must be within the training run')
        args.eval_steps = sorted(set(args.eval_steps))
    return args


def main(argv=None):
    args = arguments(argv)
    return {'prepare': prepare, 'train': train, 'report': report}[args.command](args)


if __name__ == '__main__':
    main()
