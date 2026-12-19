"""Verify matched random actors, primary demo sources, and both sides of a takeover."""
import argparse
import copy
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_clearance_variants import use_projector
from tools.gfr1_remount_evaluate import dump,sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import choose_teacher, make_env
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_demo_transitions import pack_state,unpack_state
from tools.gfr3_sac import GaussianActor
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr22_recovery_imitation import read, SEEDS


def load_examples(args):
    static=args.original/'gfr_sac_demo_paired_gpu_20261126/demonstrations'
    assert read(static/'gate.json')['passed']
    assert read(args.recovery/'status.json')['phase']=='completed'
    inputs=read(args.paired/'training_design.json')['input_sha256']
    files=sorted(static.glob('train_*.npz'))+sorted(args.recovery.glob('train_*.npz'))
    observations=[]
    counts={}
    for f in files:
        assert sha(f)==inputs[str(f)]
        with np.load(f) as d:
            observations.append(d['observations'])
            counts[str(f)]=len(d['actions'])
    chosen=read(args.braking/'index.json')['groups']['gradual_rebound']
    lookup={e['path']:e for e in read(args.braking/'index.json')['events']}
    for path in chosen:
        assert sha(path)==lookup[path]['sha256']
        with np.load(path) as d:
            mask=d['accepted']
            observations.append(d['observations'][:-1][mask])
            counts[path]=int(mask.sum())
    x=np.concatenate(observations)
    assert np.isfinite(x).all()
    return x.mean(0),np.maximum(x.std(0),.05),counts


def query_teacher(env,audit,state,obs,step):
    restored=unpack_state(env,state)
    np.testing.assert_allclose(restored,obs,rtol=0,atol=1e-6)
    with use_projector('combined'):
        action,diag=choose_teacher(env,step,force_search=True)
    if action is None:
        return None,diag
    unpack_state(env,state)
    nxt,rew,done,info,ok=single_step(env,audit,action)
    assert ok and info['beta_executed']==1
    np.testing.assert_allclose(nxt[33:35],action,atol=1e-6,rtol=0)
    return (action,nxt,rew,done,pack_state(env)),diag


def main(args):
    require_memory_limit()
    install_guards()
    device=cuda_device()
    mean,scale,counts=load_examples(args)
    ds=args.original/'gfr_shared_distill_gpu_20261126/dataset'
    train=read(ds/'train.json')['records']
    records=read(args.paired/'records.json')
    assert not {sha(r['model']) for r in train}.intersection(r['model_sha256'] for r in records)
    out=args.out
    out.mkdir(exist_ok=True,parents=True)
    digests={}
    for seed in SEEDS:
        torch.manual_seed(seed)
        actor=GaussianActor(mean,scale).to(device)
        control=copy.deepcopy(actor)
        assert fingerprint(actor)==fingerprint(control)
        digests[str(seed)]=fingerprint(actor)
    demo_states=None
    for rec in train:
        env=make_env(rec)
        audit=CollisionChecker(rec['true_model'])
        try:
            with np.load(args.original/'gfr_sac_demo_paired_gpu_20261126/demonstrations'/(rec['case'].replace('/','__')+'.npz')) as d:
                anchors=d['states'][::64].copy()
            for i,state in enumerate(anchors):
                obs=unpack_state(env,state)
                with torch.no_grad():
                    act=actor.sample(torch.tensor(obs, device=device),True)[0].cpu().numpy()
                student_next,reward,done,_,ok=single_step(env,audit,act)
                if ok:continue
                assert done and reward < -9
                result,diag=query_teacher(env,audit,state,obs,i)
                if result is None:continue
                a,nxt,r,t,next_state=result
                repeat,_=query_teacher(env,audit,state,obs,i)
                np.testing.assert_array_equal(repeat[0],a)
                np.testing.assert_allclose(repeat[-1],next_state,rtol=0,atol=1e-10)
                assert not t and not np.array_equal(nxt,student_next)
                demo_states=dict(case=rec['case'],frame=i*64,student_reward=reward,student_terminal=done,
                    teacher_reward=r,teacher_terminal=t,selection_checks=diag['evaluations'])
                np.savez_compressed(out/'counterfactual.npz',state=state,observation=obs,student_action=act,
                      student_next=student_next,teacher_action=a,teacher_next=nxt,teacher_next_state=next_state)
                break
        finally:
            env.close()
        if demo_states:break
    assert demo_states is not None
    dump(out/'preflight.json',dict(device=torch.cuda.get_device_name(),matched_random_actor_hash=digests,
         files=counts,static_rows=sum(counts.values()),braking_rows=sum(n for k,n in counts.items() if '/events/' in k),
         branch=demo_states,old_weights_loaded=False,optimizer_updates=0))
    print(demo_states,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('original','paired','recovery','braking','out'):
        p.add_argument('--'+name,type=Path,required=True)
    main(p.parse_args())
