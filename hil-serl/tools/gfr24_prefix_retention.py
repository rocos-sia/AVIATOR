"""Paired recovery BC with train-only, frozen-60k prefix action targets."""
import argparse
from collections import deque
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device, load_actor
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr22_recovery_imitation import Demonstrations, SEEDS, UPDATES, read, rollout
from tools.gfr23_prefix_replay import trial


def prefix_pool(args, train_records, device, frozen):
    cut = {r['case']:r['start'] for r in read(args.recovery / 'cases.json')}
    xs, ys, metadata = [], [], []
    for case in train_records:
        stem = args.baseline / case.replace('/', '__')
        summary = read(stem.with_suffix('.summary.json'))
        assert summary['case'] == case and not summary['accepted_audit_violations'] and not summary['corrective_calls']
        count = cut.get(case, summary['steps'])
        assert 0 < count <= (summary['first_rejection_step'] or summary['steps']+1)-1
        with np.load(stem.with_suffix('.npz')) as data:
            x = data['observations'][:count]
            y = data['actions'][:count]
        with stem.with_suffix('.jsonl').open() as stream:
            for i in range(count):
                row = json.loads(next(stream))
                assert row['step'] == i and row['accepted'] and row['candidate']['feasible']
                np.testing.assert_array_equal(row['action'], y[i])
        x = torch.as_tensor(x, device=device)
        y = torch.as_tensor(y, device=device)
        with torch.no_grad():
            error = (frozen(x)-y).abs().max().item()
        # Batched GPU inference can differ from the recorded batch-of-one result.
        assert error < 1e-4, (case,error)
        xs.append(x)
        ys.append(y)
        metadata.append(dict(case=case, length=count, recorded_action_max_error=error,
                             source_sha256=sha(stem.with_suffix('.npz'))))
    lengths = np.array([len(x) for x in xs])
    return torch.cat(xs), torch.cat(ys), lengths, metadata


def train(args):
    device = cuda_device()
    original = args.original_outputs / 'gfr_sac_demo_paired_gpu_20261126'
    checkpoint = original / 'bc/actor_060000.pt'
    design = read(args.paired / 'training_design.json')
    old_files = sorted((original / 'demonstrations').glob('train_*.npz'))
    rec_files = sorted(args.recovery.glob('train_*.npz'))
    assert {str(p):sha(p) for p in [checkpoint,*old_files,*rec_files]} == design['input_sha256']
    train_records = read(args.original_outputs / 'gfr_shared_distill_gpu_20261126/dataset/train.json')['records']
    train_cases = [r['case'] for r in train_records]
    dev_records = read(args.paired / 'records.json')
    assert not {sha(r['model']) for r in train_records}.intersection(r['model_sha256'] for r in dev_records)
    assert not {sha(r['trajectory_path']) for r in train_records}.intersection(r['trajectory_sha256'] for r in dev_records)
    assert {p.stem for p in old_files} == {c.replace('/','__') for c in train_cases}
    old = Demonstrations(old_files, device, False)
    recovery = Demonstrations(rec_files, device, True)
    x_prefix, a_prefix, lengths, info = prefix_pool(args, train_cases, device, load_actor(checkpoint,device))
    starts = np.cumsum(lengths)-lengths
    dump(args.out/'protocol.json',dict(seeds=SEEDS, updates=UPDATES, base_lr=1e-4, gpu=torch.cuda.get_device_name(),
        checkpoint=str(checkpoint), checkpoint_sha256=sha(checkpoint), cases=info, prefix_weight=1.,
        primary_batch=[192,64], auxiliary_batch=64, early_rows=32, early_span=64,
        criterion='report early R2 margin/reversal, full task first rejection/completion and prior recovery gains on all 16 cases'))
    for seed in SEEDS:
        actor = load_actor(checkpoint,device).train()
        torch.manual_seed(seed)
        opt = torch.optim.Adam(actor.parameters(), lr=1e-4)
        rng_old,rng_rec,rng_prefix = [np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(3)]
        losses = []
        for step in range(1,UPDATES+1):
            x,a = old.batch(rng_old,192)
            y,b = recovery.batch(rng_rec,64)
            cases = rng_prefix.integers(len(starts), size=64)
            span = lengths[cases].copy()
            span[:32] = np.minimum(span[:32],64)
            idx = starts[cases] + rng_prefix.integers(span)
            base = (actor(torch.cat([x,y]))-torch.cat([a,b])).square().mean()
            keep = (actor(x_prefix[idx])-a_prefix[idx]).square().mean()
            opt.zero_grad(set_to_none=True)
            (base+keep).backward()
            torch.nn.utils.clip_grad_norm_(actor.parameters(),1.,error_if_nonfinite=True)
            opt.step()
            if step % 500 == 0:
                losses.append([float(base.detach()),float(keep.detach())])
        target = args.out/f'keep_{seed}.pt'
        torch.save(dict(state_dict=actor.state_dict()), target)
        dump(target.with_suffix('.json'),dict(losses_every_500=losses, sha256=sha(target), updates=UPDATES))
        print('trained', seed, flush=True)


def evaluate(job):
    args,record = job
    name = record['case'].replace('/','__')
    previous = read(args.paired/(name+'.json'))['policies']['original_60k']
    install_guards()
    device = cuda_device()
    env = make_env(record)
    audit = CollisionChecker(record['true_model'])
    policies = {}
    try:
        offset = previous['segment']['offset']
        states_path = args.baseline / (name+'.npz')
        if states_path.exists():
            with np.load(states_path) as data:
                anchor = offset, data['states'][offset], data['observations'][offset]
        else:
            history = deque(maxlen=37)
            checkpoint = read(args.out/'protocol.json')['checkpoint']
            base = rollout(env,audit,load_actor(checkpoint,device),device,history=history)
            assert base['first_rejection'] == previous['full']['first_rejection']
            anchor = history[0]
        assert anchor[0] == offset and record['valid']
        for seed in SEEDS:
            actor = load_actor(args.out/f'keep_{seed}.pt',device)
            row = dict(full=rollout(env,audit,actor,device),segment=rollout(env,audit,actor,device,anchor))
            if name == 'development_00__traj_0000':
                with np.load(states_path) as data:
                    states = data['states'][:20]
                    expected = data['observations'][:20]
                traces = {}
                for source in ('continuous','reference'):
                    obs,_ = env.reset(seed=11,options={'trajectory_index':0})
                    series = []
                    for i,state in enumerate(states):
                        if source == 'reference':
                            obs = unpack_state(env,state)
                            np.testing.assert_allclose(obs,expected[i],atol=1e-6,rtol=0)
                        outcome,obs = trial(env,audit,actor,device,obs)
                        upper = env.lookup.joint_upper.ravel()[8]
                        series.append(dict(step=i+1, accepted=outcome['accepted'],
                                           before_mrad=1000*(upper-outcome['before'][8]),
                                           candidate_mrad=1000*(upper-outcome['proposed'][8])))
                        if source == 'continuous' and not outcome['accepted']:
                            assert i+1 == row['full']['first_rejection']
                            break
                    traces[source] = series
                row['right_joint_2'] = traces
            policies[str(seed)] = row
        dump(args.out/(name+'.json'),dict(case=record['case'], policies=policies))
        return name
    finally:
        env.close()


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('original-outputs','paired','baseline','recovery','out'):
        parser.add_argument('--'+key, type=Path, required=True)
    args=parser.parse_args()
    require_memory_limit()
    args.out.mkdir(parents=True,exist_ok=True)
    train(args)
    gc.collect()
    records=read(args.paired/'records.json')
    with mp.get_context('spawn').Pool(3,maxtasksperchild=1) as pool:
        for name in pool.imap_unordered(evaluate,[(args,r) for r in records]):
            print('evaluated',name,flush=True)
    dump(args.out/'complete.json',dict(cases=len(records), seeds=SEEDS))
