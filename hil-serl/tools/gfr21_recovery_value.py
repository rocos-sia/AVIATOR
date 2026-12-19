"""Matched value fitting with one-step transitions from audited recovery states."""
import argparse
import gc
import json
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr3_sac import GAMMA
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import require_memory_limit
from tools.gfr11_success_strata import GoalPool
from tools.gfr14_collision_features import LocalGeometry
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import records
from tools.gfr19_continuation_data import inputs
from tools.gfr19_continuation_fit import (
    SEEDS, JointCritic, anchors, batches, concatenate, grid, networks, qualification,
)
from tools.gfr20_structured_advantage import (
    ScheduledCritic, append, fit, lengths, pair_batches, with_schedule,
)

UPDATES=1200
FIELDS=('obs','action','future','soft_prefix','discount')


def convert(job):
    path,record,size=job
    d=read_npz(path)
    env=make_env(record)
    geometry=LocalGeometry(record.get('estimated_model',record['model']))
    cache={}
    try:
        for state,o in zip(np.r_[d['states'],d['next_states']], np.r_[d['observations'],d['next_observations']]):
            key=state.tobytes()
            if key not in cache:
                restored=unpack_state(env,state)
                np.testing.assert_allclose(o,restored,atol=1e-5,rtol=0.)
                cache[key]=inputs(env,geometry,restored)
    finally:
        env.close()
        del env,geometry
        gc.collect()
    n=np.full(len(d['actions']),size)
    return dict(obs=append([cache[s.tobytes()] for s in d['states']],n),action=d['actions'],
        future=append([cache[s.tobytes()] for s in d['next_states']],n),soft_prefix=d['rewards'],
        discount=GAMMA*(1.-d['terminals']))


def extensions(a):
    teacher=json.loads((a.recovery/'cases.json').read_text())
    manifest=records(a)
    size=lengths(a)
    jobs=[]
    for row in teacher:
        c=row['case']
        assert c.startswith('train_')
        if row['transitions']:
            jobs.append((a.recovery/(c.replace('/','__')+'.npz'),manifest[c],size[c]))
    with mp.get_context('spawn').Pool(2,maxtasksperchild=1) as pool:
        chunks=list(pool.imap(convert,jobs,chunksize=1))
    return {key:np.concatenate([c[key] for c in chunks]) for key in FIELDS}


def main(a):
    require_memory_limit()
    assert json.loads((a.prior/'status.json').read_text())['execution_completed']
    assert json.loads((a.recovery/'status.json').read_text())['phase']=='completed'
    a.output.mkdir(parents=True,exist_ok=False)
    hashes={str(p):sha(p) for p in [*a.recovery.glob('*.npz'),*a.prior.glob('paired_*.pt'),Path(__file__)]}
    raw=concatenate(a)
    old=anchors(a)
    prov=with_schedule(a,raw,old)
    train=raw['fit']
    # Collapse the replicated continuation draws for the same one-step row.
    keys=np.c_[train['group'],train['branch']]
    _,idx=np.unique(keys,axis=0,return_index=True)
    comparison=dict(obs=train['obs'][idx],action=train['action'][idx],future=train['next_obs'][idx],
        soft_prefix=train['first_reward'][idx],discount=np.full(len(idx),GAMMA))
    extension=extensions(a)
    for split in ('development','new_trajectory'):
        states={o[:128].tobytes() for o in raw[split]['obs']}
        assert all(o[:128].tobytes() not in states for o in extension['obs'])
    np.savez_compressed(a.output/'recovery_inputs.npz',**extension)
    device=cuda_device()
    actor,alpha,_=networks(a,device)
    identity=fingerprint(actor)
    goals=GoalPool(dict(observations=old['goals']['obs'][:,:128]),prov)
    terminal={name:(d,grid(d,device,('obs','action','reward'))) for name,d in old.items()}
    fails={k:torch.cat((v,terminal['old_failures'][1][k])) for k,v in terminal['fit'][1].items()}
    evaluation={name:grid(d,device,FIELDS) for name,d in raw.items()}
    dump(a.output/'protocol.json',dict(seeds=SEEDS,updates=UPDATES,additional_per_batch=32,
        contrast='Additional one-step rows from the original first-action bank vs audited teacher recovery states.',
        common='96 branch returns, terminal supervision, same real paired return-difference loss and frozen SAC Actor. Identical optimization budget.',
        recovery_rows=len(extension['action']),control_rows=len(comparison['action']),frozen=hashes,actor_updates=0))
    results={}
    for seed in SEEDS:
        ck=torch.load(a.prior/f'paired_{seed}.pt',map_location=device,weights_only=True)
        assert ck['actor_hash']==identity
        start={k:ScheduledCritic(JointCritic(device)) for k in ck['critics']}
        for k,m in start.items():
            m.load_state_dict(ck['critics'][k])
        common=batches(seed,train,old['fit'],old['old_failures'],goals)
        pair,delta,_=pair_batches(train,seed)
        pair_data=(torch.as_tensor(pair[:UPDATES],device=device),torch.as_tensor(delta[:UPDATES],device=device,dtype=torch.float32))
        # Use the same uniform draws scaled to the respective source sizes.
        draws=np.random.default_rng(seed+900).random((UPDATES,32))
        result={}
        for name,added in (('repeat_existing',comparison),('recovery_replay',extension)):
            merged={k:np.concatenate((train[k],added[k])) for k in FIELDS}
            indexes=np.c_[common[0][:UPDATES],len(train['action'])+(draws*len(added['action'])).astype(np.int64)]
            plan=tuple(torch.as_tensor(v,device=device) for v in (indexes,common[1][:UPDATES],common[2][:UPDATES]))
            print(json.dumps(dict(event='start',seed=seed,arm=name)),flush=True)
            out=fit('paired',seed,actor,alpha,start,plan,pair_data,grid(merged,device,FIELDS),
                fails,terminal['goals'][1],a.output)
            result[name]=qualification(out,terminal,evaluation,raw)
            torch.save(dict(critics={k:v.state_dict() for k,v in out.items()},seed=seed,mode=name,
                architecture='ScheduledCritic',actor_hash=identity),a.output/f'{name}_{seed}.pt')
        results[str(seed)]=result
        dump(a.output/'results.json',results)
    assert fingerprint(actor)==identity and all(sha(p)==h for p,h in hashes.items())
    dump(a.output/'status.json',dict(phase='completed',execution_completed=True,
        critic_updates=UPDATES*len(SEEDS)*2,actor_updates=0))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('data','geometry','joint','source','coverage','artifacts','repair','success','recovery','prior','output'):
        p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args()
    try:
        main(a)
    except BaseException as error:
        if a.output.exists():
            dump(a.output/'status.json',dict(phase='error',execution_completed=False,error=repr(error)))
        raise
