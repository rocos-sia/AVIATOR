"""Separate analytic terminal value from learned same-state continuation advantage."""
import argparse
import copy
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_sac import GAMMA
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import require_memory_limit
from tools.gfr11_success_strata import GoalPool, six_goals
from tools.gfr14_collision_features import action_features
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import records
from tools.gfr19_continuation_fit import (
    JointCritic, SEEDS, anchors, batches, concatenate, grid, networks, predict, qualification,
)

UPDATES=1600
MODES=('absolute','paired')


class ScheduledCritic(nn.Module):
    def __init__(self,base):
        super().__init__()
        self.base=base
        self.base.physics=False

    def forward(self,x,a):
        obs=x[:,:252]
        c=obs[:,168:].reshape(-1,28,3)
        joint=c[:,:,0]+(c[:,:,1:]*a[:,None,:]).sum(-1)
        wall=action_features(obs[:,128:168],a).reshape(-1,8,5)
        w=torch.minimum(wall[:,:,0],wall[:,:,3]).amin(1)/.01
        j=(joint.amin(1)+1e-9)/1e-5
        speed=(1.50002-((joint[:,:14]-obs[:,100:114]*np.pi)/.005).abs().amax(1))/.005
        p=(.5+.5*torch.minimum(w,torch.minimum(j,speed))).clamp(0,1)
        length=x[:,252].clamp_min(1.)
        cycle=torch.round(obs[:,39]*length)
        goal=(x[:,252]>0)&(cycle+1>=length)
        cost=.0001*(1+(a-obs[:,33:35]).square().sum(-1))
        terminal_success=1+10*(length-cycle).clamp(0,1)/length-cost
        continuation=torch.where(goal,terminal_success,self.base(obs,a).ravel())
        return ((1-p)*(-10.-cost)+p*continuation)[:,None]


def lengths(a):
    cases=records(a)
    paths={}
    result={}
    for case,row in cases.items():
        path=row['trajectory_path']
        if path not in paths:
            with np.load(path) as d:
                np.testing.assert_allclose(np.diff(d['t']),.01,atol=1e-8)
                paths[path]=2*(len(d['x'])-1)
        result[case]=paths[path]
    return result


def append(x,n):
    return np.c_[x,np.asarray(n,np.float32)].astype(np.float32)


def with_schedule(a,raw,term):
    size=lengths(a)
    for d in raw.values():
        n=[size[str(case)] for case in d['case']]
        for name in ('obs','next_obs','future'):
            d[name]=append(d[name],n)
    groups={
        'fit':a.repair/'data/fit_groups.json',
        'fresh_test':a.coverage/'data/groups.json',
        'fresh_development':a.repair/'data/development_groups.json',
    }
    for name,path in groups.items():
        group_case={g['id']:g['case'] for g in json.loads(path.read_text())}
        d=read_npz(a.joint/'data'/f'{name}.npz',('group','terminals'))
        ids=d['group'][d['terminals'].astype(bool).ravel()]
        term[name]['obs']=append(term[name]['obs'],[size[group_case[i]] for i in ids])
    g=json.loads((a.success/'goal_provenance.json').read_text())['records']
    _,old=six_goals(argparse.Namespace(previous=a.repair,artifacts=a.artifacts))
    for name,meta in (('goals',g),('six_old_goals',old)):
        term[name]['obs']=append(term[name]['obs'],[size[k['case']] for k in meta])
    term['old_failures']['obs']=append(term['old_failures']['obs'],np.zeros(len(term['old_failures']['reward'])))
    return g


def pair_batches(train,seed):
    pairs=[]; true=[]
    groups=train['group']
    draws=train['draw']
    for g in np.unique(groups):
        for draw in np.unique(draws[groups==g]):
            keep=np.flatnonzero((groups==g)&(draws==draw)&(train['discount']==0.))
            for j,x in enumerate(keep):
                for y in keep[:j]:
                    d=train['soft_prefix'][x]-train['soft_prefix'][y]
                    pairs.append((x,y)); true.append(d)
    p=np.asarray(pairs)
    y=np.asarray(true)
    assert np.all(groups[p[:,0]]==groups[p[:,1]])
    assert np.all(draws[p[:,0]]==draws[p[:,1]])
    _,i,n=np.unique(groups[p[:,0]],return_inverse=True,return_counts=True)
    w=1./n[i]
    rng=np.random.default_rng(seed+110)
    selected=rng.choice(len(p),(UPDATES,48),p=w/w.sum(),replace=True)
    return p[selected],y[selected],dict(pairs=len(p),states=int(len(n)),absolute_gap_over_point1=int((np.abs(y)>.1).sum()))


def fit(mode,seed,actor,alpha,initial,plans,pair_data,d,fails,goals,out):
    networks=copy.deepcopy(initial)
    for k in ('target1','target2'):
        networks[k].requires_grad_(False)
    parameters=[p for n in ('q1','q2') for p in networks[n].parameters()]
    opt=torch.optim.Adam(parameters,lr=1e-4)
    torch.manual_seed(seed+20311)
    for step,(ids,failed,goal) in enumerate(zip(*plans),1):
        with torch.no_grad():
            tail=d['future'][ids]
            a, log=actor.sample(tail[:,:128])
            q=torch.minimum(networks['target1'](tail,a),networks['target2'](tail,a)).ravel()
            y=d['soft_prefix'][ids]+d['discount'][ids]*(q-alpha*log.ravel())
        q=predict(networks,d['obs'][ids],d['action'][ids])
        loss=F.mse_loss(q,y.expand_as(q))
        for bank,anchor_ids in ((fails,failed),(goals,goal)):
            guess=predict(networks,bank['obs'][anchor_ids],bank['action'][anchor_ids])
            loss+=F.mse_loss(guess,bank['reward'][anchor_ids].expand_as(guess))
        if mode=='paired':
            pair,delta=(t[step-1] for t in pair_data)
            qa,qb=(predict(networks,d['obs'][pair[:,i]],d['action'][pair[:,i]]) for i in range(2))
            loss+=F.smooth_l1_loss(qa-qb,delta.expand_as(qa),beta=.1)
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(parameters,10.,error_if_nonfinite=True)
        opt.step()
        with torch.no_grad():
            for live,target in (('q1','target1'),('q2','target2')):
                for src,dst in zip(networks[live].parameters(),networks[target].parameters()):
                    dst.lerp_(src,.005)
        if step%800==0:
            row=dict(phase='structured_fit',seed=seed,mode=mode,update=step,loss=float(loss.detach()),actor_updates=0)
            dump(out/'status.json',row)
            print(json.dumps(row),flush=True)
    return networks


def main(a):
    require_memory_limit()
    parent=json.loads((a.prior/'status.json').read_text())
    assert parent['execution_completed']
    a.output.mkdir(parents=True,exist_ok=False)
    device=cuda_device()
    raw=concatenate(a)
    old=anchors(a)
    g=with_schedule(a,raw,old)
    goals=GoalPool(dict(observations=old['goals']['obs'][:,:128]),g)
    values={name:grid(d,device,('obs','action','future','discount','soft_prefix')) for name,d in raw.items()}
    terminal={name:(d,grid(d,device,('obs','action','reward'))) for name,d in old.items()}
    fails={k:torch.cat((v,terminal['old_failures'][1][k])) for k,v in terminal['fit'][1].items()}
    actor,alpha,_=networks(a,device)
    identity=fingerprint(actor)
    hashes={str(p):sha(p) for p in [*a.prior.glob('physics_continuation_*.pt'),Path(__file__)]}
    dump(a.output/'protocol.json',dict(frozen=hashes,seeds=SEEDS,updates=UPDATES,
        shared='Both arms extend the same physics-continuation snapshot; add exact scheduled-goal value from known task length and phase. Same ordinary continuation TD and terminal anchors.',
        contrast='Paired arm adds Huber loss on same-state same-noise differences when both returns truly terminate. Caps bootstrap; no capped return difference used.',
        training_split='fit',gpu=torch.cuda.get_device_name(),actor_updates=0))
    result={}
    for seed in SEEDS:
        path=a.prior/f'physics_continuation_{seed}.pt'
        ck=torch.load(path,map_location=device,weights_only=True)
        assert ck['actor_hash']==identity
        start={}
        for k,v in ck['critics'].items():
            base=JointCritic(device)
            base.load_state_dict(v)
            start[k]=ScheduledCritic(base)
        idx=batches(seed,raw['fit'],old['fit'],old['old_failures'],goals)
        idx=tuple(torch.as_tensor(v[:UPDATES],device=device) for v in idx)
        p,y,count=pair_batches(raw['fit'],seed)
        np.savez_compressed(a.output/f'paired_batches_{seed}.npz',pair=p,delta=y)
        pairs=(torch.as_tensor(p,device=device),torch.as_tensor(y,device=device,dtype=torch.float32))
        evaluations={'scheduled_before_updates':qualification(start,terminal,values,raw),'pair_support':count}
        for arm in MODES:
            out=fit(arm,seed,actor,alpha,start,idx,pairs,values['fit'],fails,terminal['goals'][1],a.output)
            evaluations[arm]=qualification(out,terminal,values,raw)
            torch.save(dict(critics={k:m.state_dict() for k,m in out.items()},seed=seed,mode=arm,
                actor_hash=identity,architecture='ScheduledCritic'),a.output/f'{arm}_{seed}.pt')
        result[str(seed)]=evaluations
        dump(a.output/'results.json',result)
    assert fingerprint(actor)==identity and all(sha(p)==s for p,s in hashes.items())
    dump(a.output/'status.json',dict(phase='completed',execution_completed=True,
        actor_updates=0,critic_updates=UPDATES*len(SEEDS)*len(MODES)))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('data','geometry','joint','source','coverage','artifacts','repair','success','prior','output'):
        p.add_argument('--'+name,type=Path,required=True)
    try:
        a=p.parse_args()
        main(a)
    except BaseException as error:
        if a.output.exists():
            dump(a.output/'status.json',dict(phase='error',execution_completed=False,error=repr(error)))
        raise
