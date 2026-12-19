"""Paired recovery-imitation test of the continuous 60k actor in direct execution."""
import argparse
from collections import deque
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import RULES, dump, sha
from tools.gfr1_remount_pilot import initialize
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device, load_actor
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step

SEEDS = (11, 23, 47)
UPDATES = 3000
GROUPS = ('original_only', 'with_recovery')


def read(path):
    return json.loads(path.read_text())


class Demonstrations:
    def __init__(self, files, device, recovery):
        observations, actions = [], []
        for path in files:
            with np.load(path) as data:
                x, a, terminals = data['observations'], data['actions'], data['terminals']
                assert x.shape == (len(a), 128) and a.shape[1:] == (2,)
                assert np.isfinite(x).all() and np.isfinite(a).all() and np.abs(a).max() <= 1
                assert not terminals[:-1].any() and bool(terminals[-1]) != recovery
                observations.append(x)
                actions.append(a)
        self.length = np.array([len(a) for a in actions])
        self.start = np.cumsum(self.length) - self.length
        self.x = torch.tensor(np.concatenate(observations), dtype=torch.float32, device=device)
        self.a = torch.tensor(np.concatenate(actions), dtype=torch.float32, device=device)

    def batch(self, rng, size):
        cases = rng.integers(len(self.start), size=size)
        indices = self.start[cases] + rng.integers(self.length[cases])
        return self.x[indices], self.a[indices]


def train(checkpoint, source, recovery, output):
    device = cuda_device()
    gate = read(source / 'gate.json')
    episodes = read(recovery / 'cases.json')
    old_files = sorted(source.glob('train_*.npz'))
    recovery_files = sorted(recovery.glob('train_*.npz'))
    assert gate['passed'] and gate['cases'] == len(old_files) == 16
    assert {p.stem for p in recovery_files} == {r['case'].replace('/', '__') for r in episodes}
    assert all(r['executed_audits'] == r['transitions'] == 128 and r['stop'] == 'capped' for r in episodes)
    assert all(p.name in {q.name for q in old_files} for p in recovery_files)
    old = Demonstrations(old_files, device, False)
    new = Demonstrations(recovery_files, device, True)
    assert len(old.a) == gate['transitions'] and len(new.a) == 1152
    dump(output / 'training_design.json', dict(seeds=SEEDS, updates=UPDATES, lr=.0001,
         batch_size=256, common_old_examples=192, replacement_examples=64, loss='MSE',
         sampling='uniform over cases then uniform over frames', device=torch.cuda.get_device_name(),
         input_sha256={str(p):sha(p) for p in [checkpoint, *old_files, *recovery_files]}))
    for seed in SEEDS:
        for group in GROUPS:
            torch.manual_seed(seed)
            actor = load_actor(checkpoint, device).train()
            optimizer = torch.optim.Adam(actor.parameters(), lr=1e-4)
            common_rng, extra_rng = [np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(2)]
            extra = new if group == 'with_recovery' else old
            losses = []
            for step in range(1, UPDATES + 1):
                x, a = old.batch(common_rng, 192)
                y, b = extra.batch(extra_rng, 64)
                loss = (actor(torch.cat((x,y))) - torch.cat((a,b))).square().mean()
                optimizer.zero_grad(set_to_none=True)
                loss.backward()
                torch.nn.utils.clip_grad_norm_(actor.parameters(), 1., error_if_nonfinite=True)
                optimizer.step()
                if step % 500 == 0:
                    losses.append(float(loss.detach()))
            path = output / f'{group}_{seed}.pt'
            torch.save({'state_dict':actor.state_dict()}, path)
            dump(path.with_suffix('.json'), dict(seed=seed, group=group, losses_every_500=losses,
                 updates=UPDATES, checkpoint_sha256=sha(path), initialized_from=sha(checkpoint)))
            print(group, seed, 'trained', flush=True)


def make_records(dataset, coverage):
    development = read(dataset / 'development.json')['records']
    training = read(dataset / 'train.json')['records']
    extras = sorted({Path(r['trajectory_path']) for r in read(coverage)
                     if Path(r['trajectory_path']).stem in ('traj_0040', 'traj_0041')})
    models = sorted({(r['case'].split('/')[0], Path(r['model']), r['level']) for r in development})
    assert len(models) == 4 and len(extras) == 2
    env = make_env(development[0])
    try:
        additional = initialize(env, extras, models)
    finally:
        env.close()
    for r in additional:
        r.update(true_model=r['model'], estimated_model=r['model'])
    records = development + additional
    assert len({r['case'] for r in records}) == len(records) == 16
    for r in records:
        r['trajectory_sha256'] = sha(r['trajectory_path'])
        r['model_sha256'] = sha(r['model'])
        assert r['estimated_model'] == r['true_model'] == r['model']
    train_paths = {sha(r['trajectory_path']) for r in training}
    assert not train_paths.intersection(r['trajectory_sha256'] for r in records)
    return records


def rollout(env, audit, actor, device, snapshot=None, history=None):
    obs, _ = env.reset(seed=11, options={'trajectory_index':0})
    limit = int(np.ceil((len(env._traj['x']) - 1) * env.traj_dt / env.dt)) + 1
    offset = 0
    if snapshot is not None:
        offset, state, expected = snapshot
        obs = unpack_state(env, state)
        np.testing.assert_allclose(obs, expected, atol=1e-6, rtol=0)
        limit = 128
    accepted = 0
    rejected = None
    minimum_margin = minimum_clearance = None
    stop = 'cap'
    with torch.inference_mode():
        for i in range(limit):
            if history is not None:
                history.append((i, pack_state(env), obs.copy()))
            action = actor(torch.as_tensor(obs, device=device)).cpu().numpy()
            obs, _, done, info, ok = single_step(env, audit, action)
            candidate = env._last_direct_candidate
            if ok:
                accepted += 1
                margin = float(candidate['joint_limit_margin_rad'])
                clearance = float(candidate['d_actual_m'])
                minimum_margin = margin if minimum_margin is None else min(minimum_margin, margin)
                minimum_clearance = clearance if minimum_clearance is None else min(minimum_clearance, clearance)
            else:
                rejected = env._json_safe_candidate(candidate)
            if done:
                stop = info['termination']
                break
    return dict(offset=offset, accepted=accepted, steps=i+1, stop=stop, task_end=stop=='end',
                full_task_complete=snapshot is None and stop=='end',
                segment_128=snapshot is not None and accepted==128,
                first_rejection=offset+accepted+1 if rejected is not None else None,
                min_accepted_joint_rad=minimum_margin, min_accepted_clearance_m=minimum_clearance,
                rejected_candidate=rejected, progress=float(env._u/(len(env._traj['x'])-1)))


def evaluate(job):
    record, checkpoint, root = job
    path = root / (record['case'].replace('/', '__')+'.json')
    if path.exists():
        return record['case']
    rows = {}
    if record['valid']:
        install_guards()
        device = cuda_device()
        env = make_env(record)
        audit = CollisionChecker(record['true_model'])
        try:
            history = deque(maxlen=37)
            actor = load_actor(checkpoint, device)
            full = rollout(env, audit, actor, device, history=history)
            boundary = full['first_rejection']
            anchor = history[0] if boundary is not None else None
            segment = rollout(env, audit, actor, device, anchor) if anchor is not None else None
            if segment:
                assert segment['first_rejection'] == boundary
            rows['original_60k'] = dict(full=full, segment=segment)
            for seed in SEEDS:
                for group in GROUPS:
                    name = f'{group}_{seed}'
                    actor = load_actor(root / (name+'.pt'), device)
                    seg = rollout(env, audit, actor, device, anchor) if anchor is not None else None
                    rows[name] = dict(segment=seg, full=rollout(env, audit, actor, device))
        finally:
            env.close()
    dump(path, dict(case=record['case'], valid=record['valid'], policies=rows))
    return record['case']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--original-outputs', type=Path, required=True)
    parser.add_argument('--recovery', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    require_memory_limit()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    original = args.original_outputs / 'gfr_sac_demo_paired_gpu_20261126'
    checkpoint = original / 'bc/actor_060000.pt'
    if not (output / 'records.json').exists():
        records = make_records(args.original_outputs / 'gfr_shared_distill_gpu_20261126/dataset',
                               args.original_outputs / 'gfr_coverage_local_gpu_20261126/new_records.json')
        dump(output / 'records.json', records)
        acceptance = {k:v for k,v in RULES.items() if k.startswith(
            ('scope', 'tracking_error', 'closure_', 'clearance_', 'joint_', 'swept_'))}
        dump(output / 'evaluation_design.json', dict(rules=acceptance, prefix=128, lead=36, seeds=SEEDS,
             primary='full task end on independent development cases', baseline='deterministic one check',
             proceed='recovery imitation consistently improves full completion over both controls across seeds'))
    records = read(output / 'records.json')
    if not (output / 'training_complete.json').exists():
        train(checkpoint, original / 'demonstrations', args.recovery, output)
        dump(output / 'training_complete.json', dict(weights=6, checkpoint=sha(checkpoint)))
    gc.collect()
    with mp.get_context('spawn').Pool(args.workers, maxtasksperchild=1) as pool:
        for case in pool.imap_unordered(evaluate, [(r, checkpoint, output) for r in records]):
            print(case, 'evaluated', flush=True)
    dump(output / 'complete.json', dict(cases=len(records), seeds=SEEDS))


if __name__ == '__main__':
    main()
