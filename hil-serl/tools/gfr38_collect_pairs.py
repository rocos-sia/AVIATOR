"""Collect fresh fixed-policy branches on task commands disjoint from the locked blind test."""
import argparse
import itertools
from pathlib import Path
import numpy as np
import torch
from tools.gfr37_blind_branches import (OUT as BLIND, Case, ROOT, SEEDS, actor_only, command, read,
                                        dump, sha, unpack_state, feature, fingerprint, single_step,
                                        require_memory_limit,install_guards)
from tools.gfr3_demo_transitions import pack_state

OUT=Path('outputs/gfr38_paired_critic_20261201')
STEPS=512
LR=3e-5


def configure():
    OUT.mkdir(parents=True,exist_ok=True)
    assert not (OUT/'protocol.json').exists()
    finished=read(BLIND/'complete.json')
    assert sha(BLIND/'lock.json')==finished['lock_sha']
    old=read(BLIND/'protocol.json')['cases']
    banned={r['command_sha'] for r in old}
    protected=set(banned)
    folder=Path('/home/sun/Documents/GitHub/AVIATOR/outputs/gfr_shared_distill_gpu_20261126/dataset')
    for manifest in [folder/'heldout.json',folder/'development.json']:
        protected.update(command(r['trajectory_path']) for r in read(manifest)['records'])
    offered=[]
    for p in sorted(Path('outputs').glob('gfr_braking_collection*/*__traj*.json')):
        d=read(p);r=d['record'];h=command(r['trajectory_path'])
        if h in protected or d['accepted']<4:continue
        assert Path(r['trajectory_path']).parent.name=='rl_train'
        offered.append(dict(case=r['case'],command=h,source=str(p),archive_sha=sha(p.with_suffix('.npz')),
                            accepted=d['accepted'],archive_stop=d['stop']))
    rng=np.random.default_rng(38001);rng.shuffle(offered);selected=[]; used={}
    for k in range(4):
        for inst in sorted({r['case'].split('/')[0] for r in offered}):
            opt=[r for r in offered if r['case'].startswith(inst+'/') and r not in selected]
            pick=min(opt,key=lambda r:(k<2 and r['archive_stop']!='direct_rejected',used.get(r['command'],0)))
            selected.append(pick);used[pick['command']]=used.get(pick['command'],0)+1
    assert len(selected)==32 and not set(used)&protected
    dump(OUT/'protocol.json',dict(cases=selected,blocked_commands=sorted(protected),blind_lock_sha=finished['lock_sha'],
        verification=finished['verification_files'],baseline_predictions_sha=finished['predictions_sha'],
        steps=STEPS,lr=LR,checkpoint='final update only; freeze both actors, alpha fixed, fresh identical Adam for both critics',
        controls='Original one-step SAC TD with Polyak target and terminal anchors. 16 new pairs per batch supply 32 TD rows to BOTH arms. Only added term is unit-weight smooth L1 for each twin predicted versus measured return difference. Common RNG, branch draws, targets noise and raw transition IDs; no validation tuning.',
        pairs='Two states per case (kept distinct when possible). Screen near-actor and displaced close actions up to 64 steps. Among first-step feasible actions separated by at most .100002 choose largest accepted-length gap, ties seeded randomly. Extend selected pairs to 192 or true termination; identical native discounted reward, no bootstrap or entropy in the measured 192-step difference.',
        sampler='Sample with replacement from available strata of absolute G192 difference [0,.001), [.001,1), [1,infinity), as evenly as possible. Same pairs in A and B.',
        decision='Consider Actor update only if added supervision beats TD-alone and original on small and near sets and retains all seven large-return rankings. Inspect both seeds.'))


def sample_branch(case,state,action,cap,history=False):
    obs=unpack_state(case.env,state)
    trace=[];ret=0.;accepted=0;stop='cap'
    for t in range(1,cap+1):
        if history:trace.append(pack_state(case.env))
        a=action if t==1 else case.action(obs)
        obs,r,done,info,ok=single_step(case.env,case.geo,a)
        ret+=.999**(t-1)*r;accepted+=int(ok)
        if t==1:first=(float(r),int(done),obs.copy())
        if done:
            stop=info['termination'];break
    return dict(accepted=accepted,stop=stop,ret=ret,steps=t),first,trace


@torch.inference_mode()
def collect(seed,shard):
    require_memory_limit();install_guards();torch.set_num_threads(1)
    actor=actor_only(seed);before=fingerprint(actor)
    rows=read(OUT/'protocol.json')['cases']
    for idx in range(shard,len(rows),4):
        r=rows[idx];stem=f"s{seed}_{r['case'].replace('/','__')}";path=OUT/(stem+'.json')
        if path.exists():continue
        source=Path(r['source']);rec=read(source)['record']
        assert command(rec['trajectory_path'])==r['command'] and sha(source.with_suffix('.npz'))==r['archive_sha']
        with np.load(source.with_suffix('.npz')) as z: archived=z['states'][:r['accepted']+1]
        case=Case(rec,actor);rng=np.random.default_rng(380000+seed*100+idx)
        try:
            s=archived[max(0,r['accepted']-12)]
            base=case.action(unpack_state(case.env,s))
            main,_,trace=sample_branch(case,s,base,64,True)
            other=trace[-3] if main['stop']=='direct_rejected' and len(trace)>3 else archived[max(0,r['accepted']-2)]
            pairs=[];features=[];screened=0
            for state in (s,other):
                obs=unpack_state(case.env,state);x=feature(obs,case.geo,case.length)
                if any(np.array_equal(x,y) for y in features):continue
                features.append(x);base=case.action(obs)
                shift=np.array([np.cos(v:=rng.uniform(-np.pi,np.pi)),np.sin(v)])
                offset=np.clip(base+.65*shift,-.95,.95)
                for name,center in [('near',base),('offset',offset)]:
                    cand=[center]+[np.clip(center+dr,-1,1) for dr in ((.1,0),(-.1,0),(0,.1),(0,-.1))]
                    actions=np.unique(np.asarray(cand,dtype=np.float32),axis=0)
                    screen=[sample_branch(case,state,a,64)[0] for a in actions];screened+=len(screen)
                    opts=[(i,j) for i,j in itertools.combinations(range(len(actions)),2)
                          if min(screen[i]['accepted'],screen[j]['accepted'])>0
                          and 1e-5<np.linalg.norm(actions[i]-actions[j])<=.100002]
                    if not opts:continue
                    rng.shuffle(opts)
                    i,j=max(opts,key=lambda z:abs(screen[z[0]]['accepted']-screen[z[1]]['accepted']))
                    pair=[]
                    for k in (i,j):
                        b,first,_=sample_branch(case,state,actions[k],192)
                        if screen[k]['stop']!='cap':
                            assert b==screen[k]
                        else:assert b['accepted']>=64
                        reward,term,nxt=first
                        pair.append(dict(**b,action=actions[k].tolist(),reward=reward,terminal=term,
                                         nxt=feature(nxt,case.geo,case.length).tolist()))
                    pairs.append(dict(family=name,step=int(round(state[0]*case.env.traj_dt/case.env.dt))+1,
                                      x=x.tolist(),outcomes=pair))
            assert fingerprint(actor)==before
            dump(path,dict(case=r['case'],command=r['command'],seed=seed,actor=before,pairs=pairs,screened=screened))
        finally:case.env.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--seed',type=int);p.add_argument('--shard',type=int,default=0);args=p.parse_args()
    if args.seed is None:configure()
    else:collect(args.seed,args.shard)
