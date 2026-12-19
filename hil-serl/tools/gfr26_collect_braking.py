"""Train-split rollouts of the frozen continuous actor for R2 braking coverage."""
import argparse
import multiprocessing as mp
from pathlib import Path

import numpy as np
import torch

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_remount_evaluate import dump,sha
from tools.gfr1_remount_pilot import initialize
from tools.gfr1_train_direct_only import install_guards
from tools.gfr2_teacher import make_env
from tools.gfr2_train_shared_bc import cuda_device,load_actor
from tools.gfr3_demo_transitions import pack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr22_recovery_imitation import read
from tools.gfr25_braking_coverage import incoming,rebound

LIMIT=96
LOW,HIGH=.41,.68


def extract(m, accepted, stop, case):
    """Frame t is the accepted endpoint after t steps. Never count a rejected candidate as entry."""
    result=[]
    armed = m[0] >= 25
    for t in range(1,len(m)):
        if m[t]>=25:
            armed=True
        if not armed or not (m[t-1]>20>=m[t]):
            continue
        armed=False
        speed=incoming(m,t) if t>=3 else None
        end_idx=np.flatnonzero(m[t+1:]>=25)
        end=t+2+int(end_idx[0]) if len(end_idx) else len(m)
        trough=rebound(m,t,end)
        slow=False
        if trough is not None and trough>=t+3 and speed is not None:
            speeds=-np.diff(m[t-1:trough+1])/5.
            slow=bool(np.all(speeds>0) and np.count_nonzero(np.diff(speeds)<0)>=2 and
                      speeds[-2:].mean()<=.5*speed)
        hit=speed is not None and LOW<=speed<=HIGH
        last=min(accepted,t+32)
        reject=accepted+1 if stop=='direct_rejected' else None
        # Preserve a rejected attempt in the window, including the step following the last accepted state.
        attempt_end=reject if reject is not None and reject<=t+32 else last
        first=max(0,t-12)
        result.append(dict(case=case,entry=int(t),speed=speed,target=hit,trough=trough,
            trough_mrad=None if trough is None else m[trough],gradual=slow,
            confirmed_rebound=trough is not None, pre_steps=t-first, window_start=first,
            window_stop_exclusive=attempt_end, first_rejected_step=reject,
            rejection_in_window=reject is not None and reject<=t+32,
            min_mrad=float(min(m[t:end])), capped=stop=='cap' and last<t+32))
    return result


def collect(job):
    args, base, paths=job
    install_guards()
    device=cuda_device()
    actor=load_actor(args.checkpoint,device)
    env=make_env(base)
    audit=CollisionChecker(base['true_model'])
    install=base['case'].split('/')[0]
    try:
        records=initialize(env,paths,[(install,Path(base['model']),base['level'])])
        assert env.dt==.005
        for record in records:
            stem=record['case'].replace('/','__')
            file=args.out/(stem+'.json')
            if file.exists():
                continue
            record.update(true_model=base['true_model'],estimated_model=base['estimated_model'])
            detail=dict(record=record,events=[],attempts=0,accepted=0,stop='invalid_start')
            if not record['valid']:
                dump(file,detail)
                continue
            env._model_records=[record]
            obs,_=env.reset(seed=11,options={'trajectory_index':0})
            states=[pack_state(env)]
            obs_seq=[obs.copy()]
            actions=[]; ok=[]; rewards=[]; terminals=[]; geometry=[]
            stop='cap'
            failure=None
            with torch.no_grad():
                for _ in range(LIMIT):
                    act=actor(torch.as_tensor(obs,device=device)).cpu().numpy()
                    obs,reward,done,info,passed=single_step(env,audit,act)
                    c=env._last_direct_candidate
                    actions.append(act); ok.append(passed); rewards.append(reward); terminals.append(done)
                    geometry.append([c['q_next'][8],c['joint_limit_margin_rad'],c['d_actual_m'],c['qdot_max_rad_s']])
                    states.append(pack_state(env)); obs_seq.append(obs.copy())
                    if done:
                        stop=info['termination']
                        if not passed:
                            failure=env._json_safe_candidate(c)
                        break
            states=np.array(states); obs_seq=np.array(obs_seq); n=sum(ok)
            margin=1000*(env.lookup.joint_upper.ravel()[8]-states[:,11])
            events=extract(margin[:n+1],n,stop,record['case'])
            trace=dict(states=states,observations=obs_seq,actions=np.array(actions),accepted=np.array(ok),
                       rewards=np.array(rewards),terminals=np.array(terminals),r2_margin_mrad=margin,
                       candidate_geometry=np.array(geometry))
            np.savez_compressed(args.out/(stem+'.npz'),**trace)
            for event in events:
                if event['target']:
                    i,j=event['window_start'],event['window_stop_exclusive']
                    path=args.out/'events'/f"{stem}_step{event['entry']:03}.npz"
                    segment={k:(v[i:j+1] if k in ('observations','states','r2_margin_mrad') else v[i:j])
                             for k,v in trace.items()}
                    np.savez_compressed(path,**segment)
                    event.update(path=str(path),sha256=sha(path))
            detail.update(events=events,attempts=len(ok),accepted=n,stop=stop,
                          first_rejected_step=n+1 if failure else None,rejected_candidate=failure)
            dump(file,detail)
        return install
    finally:
        env.close()


def main(args):
    require_memory_limit()
    args.out.mkdir(parents=True,exist_ok=True)
    (args.out/'events').mkdir(exist_ok=True)
    dataset=args.outputs/'gfr_shared_distill_gpu_20261126/dataset'
    train=read(dataset/'train.json')['records']
    models={r['case'].split('/')[0]:r for r in train}
    folder=Path(train[0]['trajectory_path']).parent
    ids=args.ids if args.ids else range(args.first,args.last+1)
    paths=[folder/f'traj_{i:04}.npz' for i in ids]
    assert len(set(paths)) == len(paths)
    protected=read(args.dev_records)+read(dataset/'heldout.json')['records']
    assert folder.name=='rl_train'
    def command_hash(p):
        import hashlib
        with np.load(p) as data:
            return hashlib.sha256(np.ascontiguousarray(data['x']).tobytes()).hexdigest()
    assert not {command_hash(p) for p in paths}.intersection(command_hash(p) for p in {r['trajectory_path'] for r in protected})
    assert not {sha(r['model']) for r in models.values()}.intersection(sha(p) for p in {r['model'] for r in protected})
    assert sha(args.checkpoint)==args.expected_sha
    dump(args.out/'protocol.json',dict(actor=sha(args.checkpoint),steps=LIMIT,dt=.005,
        speed_range=[LOW,HIGH],entry='cross 20 mrad down, rearm at 25; three-step mean speed',
        rebound='10-20 mrad minimum within 20 steps, three rising steps and 1 mrad regain within 12',
        gradual='at least three further approach steps after entry, positive toward-limit velocity throughout to trough, at least two decreases and final two-step mean at most half entry speed',
        candidate_geometry=['R2 candidate rad','minimum joint margin rad','minimum clearance m','peak joint speed rad/s'],
        train_models={k:sha(r['model']) for k,r in models.items()},paths={str(p):sha(p) for p in paths}))
    with mp.get_context('spawn').Pool(3,maxtasksperchild=1) as pool:
        jobs=[(args,r,paths) for r in models.values()]
        for name in pool.imap_unordered(collect,jobs):
            print('finished',name,flush=True)
    dump(args.out/'complete.json',dict(installations=len(models),trajs=len(paths),cases=len(models)*len(paths)))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('outputs','dev-records','checkpoint','out'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--expected-sha',required=True)
    p.add_argument('--first',type=int,default=8);p.add_argument('--last',type=int,default=31)
    p.add_argument('--ids',type=int,nargs='+')
    main(p.parse_args())
