"""GFR41: GFR40 with a wider online environment pool. Run from the worktree root."""
import argparse
from dataclasses import asdict
import gc
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
if not __package__:
    import sys
    sys.path.insert(0, str(ROOT / 'hil-serl'))

from tools import gfr40_bounded_reg_sac as g40

OUTPUT = Path('outputs/gfr41_diverse_env_40k')
ORIGINAL = Path('/home/sun/Documents/GitHub/AVIATOR/outputs')
PAIRED = Path('outputs/gfr_recovery_imitation_gpu_20261130')
SIGNATURES = ('geometry_signature', 'trajectory_signature')
ORIGINAL_COUNT = 8


def allocate_trajectories(paths, extra_installs=24, trajs_per_install=4, seed=20261220):
    """Stratify the eligible sorted paths across the full range, without replacement."""
    paths = sorted(map(Path, paths))
    if extra_installs < 0 or trajs_per_install < 2:
        raise ValueError('Need nonnegative extra installs and at least two trajectories per install')
    if [p.name for p in paths[:2]] != ['traj_0000.npz', 'traj_0001.npz']:
        raise ValueError('Missing original training trajectories')
    count = ORIGINAL_COUNT + extra_installs
    needed = count * trajs_per_install - 2 * ORIGINAL_COUNT
    if needed > len(paths) - 2 or len({p.name for p in paths}) != len(paths):
        raise ValueError('Insufficient distinct training trajectories')
    indices = np.linspace(2, len(paths) - 1, needed, dtype=int)
    np.random.default_rng(seed).shuffle(indices)
    fresh = iter(paths[i] for i in indices)
    allocation = {}
    for i in range(count):
        group = paths[:2] if i < ORIGINAL_COUNT else []
        group.extend(next(fresh) for _ in range(trajs_per_install - len(group)))
        allocation[f'train_{i:02d}'] = group
    return allocation


def diverse_episode_schedule(records, seed):
    """One shuffled round-robin cycle, maximizing distinct first-round trajectories."""
    groups = {}
    for rec in records:
        groups.setdefault(rec['model'], []).append(rec)
    if not groups:
        raise ValueError('Empty training pool')
    rng = np.random.default_rng(seed)
    models = list(groups)
    rng.shuffle(models)
    for group in groups.values():
        rng.shuffle(group)

    # The eight original models share two paths. An augmenting path can move
    # an earlier pick if a later model has only that trajectory after filtering.
    owner, first = {}, {}

    def match(model, seen):
        for i, rec in enumerate(groups[model]):
            key = rec.get('trajectory_signature') or rec.get('trajectory_path') or rec['case'].split('/')[-1]
            if key in seen:
                continue
            seen.add(key)
            if key not in owner or match(owner[key], seen):
                owner[key], first[model] = model, i
                return True
        return False

    for model in models:
        match(model, set())
    for model, index in first.items():
        group = groups[model]
        group.insert(0, group.pop(index))
    # Keep the unique prefix even when invalid starts make a perfect match impossible.
    models.sort(key=lambda m: m not in first)
    return [groups[m][i] for i in range(max(map(len, groups.values())))
            for m in models if i < len(groups[m])]


def _signatures(records, key):
    values = {r.get(key) for r in records}
    if not values or any(not isinstance(v, str) or not v.strip() for v in values):
        raise ValueError(f'Missing {key}')
    return values


def verify_no_leakage(records, excluded):
    """Require both axes to be disjoint independently, even under python -O."""
    for key in SIGNATURES:
        forbidden = excluded.get(key)
        if (not isinstance(forbidden, (set, list, tuple, frozenset)) or not forbidden
                or any(not isinstance(v, str) or not v.strip() for v in forbidden)):
            raise ValueError(f'Missing excluded {key}')
        overlap = _signatures(records, key).intersection(forbidden)
        if overlap:
            raise ValueError(f'Split leakage: {key} {sorted(overlap)}')


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _check_dev(records):
    if len(records) != 16 or len({r['case'] for r in records}) != 16:
        raise ValueError('Expected 16 unique development cases')


def _exclusions(g2, env, manifests, trajs, hashes):
    excluded = {key: set() for key in SIGNATURES}
    geometries = {}
    for path in manifests:
        hashes[str(path)] = _sha(path)
        payload = json.loads(path.read_text())
        records = payload['records'] if isinstance(payload, dict) else payload
        if not records:
            raise ValueError(f'Empty exclusion manifest: {path}')
        if path.name == 'records.json':
            _check_dev(records)
        for rec in records:
            # GFR22's additional paired cases only carry file hashes. Those
            # hashes are not interchangeable with GFR1's content signatures.
            model = rec['model']
            geometry = rec.get('geometry_signature') or geometries.get(model)
            if not geometry:
                env._set_model(model)
                geometry = g2.geometry_signature(env.fk.model)
                hashes[model] = _sha(model)
            geometries[model] = geometry
            trajectory = rec.get('trajectory_signature')
            if not trajectory:
                source = rec['trajectory_path']
                trajectory = g2.trajectory_signature(source)
                hashes[source] = _sha(source)
            excluded['geometry_signature'].add(geometry)
            excluded['trajectory_signature'].add(trajectory)
    for split in ('val', 'test'):
        paths = sorted((trajs / split).glob('*.npz'))
        if not paths:
            raise ValueError(f'Empty exclusion split: {split}')
        for path in paths:
            excluded['trajectory_signature'].add(g2.trajectory_signature(path))
            hashes[str(path)] = _sha(path)
    return {key: sorted(values) for key, values in excluded.items()}


def prepare(args):
    from tools import gfr2_prepare_shared as g2

    if g2.ROOT != ROOT:  # perturb_model resolves compiler.meshdir relative to g2.ROOT
        raise ValueError('GFR2 must be imported from this worktree')
    data = ROOT / 'hil-serl/data/aviator'
    trajs = data / 'trajectory_source/trajs'
    base = ROOT / 'reference/rocos-mujoco/model/aviator.xml'
    dataset = args.original.resolve() / 'gfr_shared_distill_gpu_20261126/dataset'
    manifests = [dataset / 'development.json', dataset / 'heldout.json', args.paired.resolve() / 'records.json']
    pool = args.out.resolve() / 'pool'
    sources = [base, Path(__file__).resolve(), Path(g2.__file__).resolve(),
               Path(__file__).with_name('gfr1_remount_pilot.py').resolve(),
               Path(__file__).with_name('gfr1_prepare_shared_remount.py').resolve()]
    hashes = {str(p): _sha(p) for p in sources}
    scales = np.r_[np.tile([.0005]*3 + [np.deg2rad(.1)]*3, 3),
                   np.tile([np.deg2rad(.25)] + [np.deg2rad(.1)]*3, 2)]
    parameters = np.random.default_rng(args.pool_seed).uniform(-1, 1, (args.extra_installs, 26)) * scales
    env = g2.SharedProposalEnv(str(data / 'manifold_phi_stale_pitch-10deg'), str(base),
                               str(data / 'trajectory_source'))
    records, models, invalid = [], [], []
    try:
        excluded = _exclusions(g2, env, manifests, trajs, hashes)
        # In particular, paired traj_0040/0041 come from rl_train itself.
        seen = set(excluded['trajectory_signature'])
        eligible = {}
        for path in sorted((trajs / 'rl_train').glob('*.npz')):
            signature = g2.trajectory_signature(path)
            if signature not in seen:
                eligible[path] = signature
                seen.add(signature)
        allocation = allocate_trajectories(eligible, args.extra_installs, args.trajs_per_install, args.pool_seed)
        pool.mkdir(parents=True, exist_ok=False)
        for i, (name, paths) in enumerate(allocation.items()):
            model = (dataset if i < ORIGINAL_COUNT else pool) / f'{name}.xml'
            if i >= ORIGINAL_COUNT:
                g2.perturb_model(base, model, parameters[i - ORIGINAL_COUNT])
            hashes[str(model)] = _sha(model)
            models.append(str(model))
            local = g2.initialize(env, paths, [(name, model, 0.)])
            if len(local) != len(paths):
                raise ValueError(f'Incomplete initialization for {name}')
            geometry = g2.geometry_signature(env.fk.model)
            for rec in local:
                path = Path(rec['trajectory_path'])
                hashes[str(path)] = _sha(path)
                rec.update(true_model=str(model), estimated_model=str(model),
                           geometry_signature=geometry, trajectory_signature=eligible[path])
                if not rec['valid']:
                    invalid.append(rec['case'])
                    continue
                env._model_records = [rec]
                obs, _ = env.reset(options={'trajectory_index': 0})
                if obs.shape != (128,):
                    raise ValueError('Expected 128 actor features')
                records.append(rec)
            print(name, 'valid', sum(r['valid'] for r in local), '/', len(local), flush=True)
    finally:
        env.close()
    verify_no_leakage(records, excluded)
    stats = dict(candidates=len(records) + len(invalid), valid=len(records), invalid_cases=invalid,
                 installs=len(models), valid_installs=len({r['model'] for r in records}),
                 unique_trajectories=len(_signatures(records, 'trajectory_signature')))
    if stats['valid_installs'] != len(_signatures(records, 'geometry_signature')):
        raise ValueError('Duplicate installation geometry')
    payload = dict(records=records, models=models, stats=stats, pool_seed=args.pool_seed,
                   extra_installs=args.extra_installs, trajs_per_install=args.trajs_per_install,
                   scales=scales.tolist(), parameters=parameters.tolist(), leakage_verified=True,
                   excluded_signatures=excluded, source_hashes=hashes, paired_sha256=hashes[str(manifests[-1])])
    g2.dump(pool / 'train_pool.json', payload)
    return payload


def training_records(args):
    pool = json.loads((args.out / 'pool/train_pool.json').read_text())
    if pool.get('leakage_verified') is not True:
        raise ValueError('Unverified training pool')
    if pool['paired_sha256'] != _sha(args.paired / 'records.json'):
        raise ValueError('Paired cases have changed since prepare')
    records = pool['records']
    verify_no_leakage(records, pool['excluded_signatures'])
    if len({r['case'] for r in records}) != len(records):
        raise ValueError('Duplicate training case')
    for rec in records:
        if rec['valid'] is not True or not rec['model'] == rec['true_model'] == rec['estimated_model']:
            raise ValueError(f"Invalid training record: {rec['case']}")
    for path in {r[k] for r in records for k in ('model', 'trajectory_path')}:
        if pool['source_hashes'][path] != _sha(path):
            raise ValueError(f'Training input changed since prepare: {path}')
    order = diverse_episode_schedule(records, args.seed)
    # Default 40k runs must not silently lose the intended 25-episode prefix
    # when initialization filters too many cases.
    if len(pool['models']) >= 25 and any(len(_signatures(order[:25], key)) < 25 for key in SIGNATURES):
        raise ValueError('Cannot schedule 25 distinct installations and trajectories')
    return order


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
    _check_dev(dev)
    if args.smoke:
        dev = dev[:2]
    learner, static, ids, fit, anchors = g40.load_training(g27, args.baseline, device, seed)
    jitter_scale = g40.observation_scales(static[0], learner.actor.scale)
    installations = torch.unique(static[0][:, 40:64].cpu(), dim=0)
    torch.manual_seed(seed + 2000)
    np.random.seed(seed + 2000)
    online = g27.Bank(args.steps, device)
    teacher = g27.Bank(args.steps, device)
    failures = []
    visited_models, visited_cases = set(), set()
    root.mkdir(parents=True, exist_ok=False)
    g27.dump(root / 'design.json', dict(
        seed=seed, arm='B_diverse_env', smoke=args.smoke, baseline=str(args.baseline),
        pool_sha256=_sha(args.out / 'pool/train_pool.json'), online_cases=len(records),
        online_installations=len({r['model'] for r in records}), actor_features=128,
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
        dev_cases=[rec['case'] for rec in dev], device=torch.cuda.get_device_name()))
    # GFR40.evaluate deletes each geometry. Collect cycles before constructing
    # the next one, outside the timed rollout, without modifying GFR27 globals.
    def evaluation_geometry(path):
        gc.collect()
        return g27.LocalGeometry(path)

    evaluation = SimpleNamespace(LocalGeometry=evaluation_geometry, rollout=g27.rollout,
                                 dump=g27.dump, probe=g27.probe if not args.smoke else None)
    env = g27.make_env(records[0])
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
                metrics = g40.update(g27, learner, g27.combine(parts), online, fit, anchors, failures,
                                     barrier, logging, jitter_scale=jitter_scale)
                if logging:
                    row = dict(seed=seed, student_steps=step, updates_each=step, episode=episode,
                               case=rec['case'], unique_installs_visited=len(visited_models),
                               unique_cases_visited=len(visited_cases), **counters, **metrics)
                    learning.write(json.dumps(row, allow_nan=False) + '\n')
                    g27.dump(root / 'status.json', dict(phase='training', **row))
                if evaluating:
                    g40.checkpoint(root, step, learner, online, teacher)
                    g27.dump(root / 'status.json', dict(phase='unassisted_evaluation', **row))
                    saved = g27.pack_state(env)
                    geo = None
                    gc.collect()
                    g40.evaluate(evaluation, root, step, learner, dev, env, device, args.smoke)
                    gc.collect()
                    if not reset and step < args.steps:
                        env._model_records = [rec]
                        env.reset(seed=seed, options={'trajectory_index': 0})
                        np.testing.assert_allclose(g27.unpack_state(env, saved), obs, rtol=0, atol=1e-6)
                        geo = g27.LocalGeometry(model)
            g27.dump(root / 'status.json', dict(phase='finished', **row))
    finally:
        env.close()


def report(args):
    sources = {'GFR41': args.out, 'GFR40': args.gfr40, 'GFR27 B': args.baseline}
    headers = ['训练步', '种子', *(f'{label} 完成/16' for label in sources)]
    for ref in ('GFR40', 'GFR27 B'):
        headers.extend(f'对 {ref} {stat}' for stat in ('胜', '平', '负', '配对中位步数差'))

    def row(cells):
        return '| ' + ' | '.join(map(str, cells)) + ' |'

    lines = ['# GFR41、GFR40 与 GFR27 的无教师配对评测', '',
             '按训练步、种子和案例名配对。胜平负按连续通过步数判定。步数差为 GFR41 的连续通过步数减去对应参照组的步数。', '',
             row(headers), row(['---'] * len(headers))]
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
            lines.append(row([step, seed, *counts, *g40.paired_stats(scores[0], scores[1]),
                              *g40.paired_stats(scores[0], scores[2])]))
        if pairs:
            columns = ['案例'] + [f'{name} {seed}' for seed in pairs for name in sources]
            tables.extend(['', f'## {step} 步的首次拒绝步（从 1 起）', '',
                           row(columns), row(['---'] * len(columns))])
            for case in cases:
                tables.append(row([case, *(g40.rejection(s[case]) for group in pairs.values() for s in group)]))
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
    build = commands.add_parser('prepare')
    run = commands.add_parser('train')
    compare = commands.add_parser('report')
    for sub in (build, run, compare):
        sub.add_argument('--out', type=Path, default=OUTPUT)
    for sub in (build, run):
        sub.add_argument('--paired', type=Path, default=PAIRED)
    for sub in (run, compare):
        sub.add_argument('--baseline', type=Path, default=g40.BASELINE)
    build.add_argument('--original', type=Path, default=ORIGINAL)
    build.add_argument('--pool-seed', type=int, default=20261220)
    build.add_argument('--extra-installs', type=int, default=24)
    build.add_argument('--trajs-per-install', type=int, default=4)
    run.add_argument('--seed', type=int, choices=g40.SEEDS, default=11)
    run.add_argument('--steps', type=int, default=40000)
    run.add_argument('--eval-steps', nargs='+', type=int)
    run.add_argument('--smoke', action='store_true', help='200 steps and two dev cases under OUT/smoke')
    compare.add_argument('--gfr40', type=Path, default=g40.OUTPUT)
    args = parser.parse_args(argv)
    original = getattr(args, 'original', ORIGINAL) / 'gfr_shared_distill_gpu_20261126'
    for reference in (getattr(args, 'baseline', g40.BASELINE), getattr(args, 'gfr40', g40.OUTPUT),
                      getattr(args, 'paired', PAIRED), original):
        if args.out.resolve().is_relative_to(reference.resolve()):
            parser.error('output must be outside the read-only references')
    if args.command == 'prepare':
        if args.extra_installs < 0 or args.trajs_per_install < 2 or args.pool_seed < 0:
            parser.error('expected nonnegative seed and extra installs, at least two trajectories per install')
    if args.command == 'train':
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
    return {'prepare': prepare, 'train': train, 'report': report}[args.command](args)


if __name__ == '__main__':
    main()
