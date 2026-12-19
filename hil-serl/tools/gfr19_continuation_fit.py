"""Controlled SAC value fitting with real policy continuations, Actor frozen."""
import argparse
import copy
import gc
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_train_shared_bc import cuda_device
from tools.gfr3_sac import GAMMA, Critic, GaussianActor
from tools.gfr3_train_sac_demo import fingerprint
from tools.gfr4_common import require_memory_limit
from tools.gfr14_collision_features import GeometricCritic, LocalGeometry, action_features, geometry_registry
from tools.gfr14_critic_ablation import augment_datasets
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr11_success_strata import GoalPool, six_goals
from tools.validate_online_lift import analytic_constraint_matrices

SPLITS = ('fit','new_trajectory','development')
MODES = ('one_step','real_continuation','physics_continuation')
SEEDS = (11,23,47)
UPDATES = 4000


class JointCritic(GeometricCritic):
    def __init__(self, device):
        super().__init__(Critic(np.zeros(128),np.ones(128)).to(device), True)
        self.joint_weight = nn.Parameter(torch.zeros(256,28,device=device))
        self.physics = False

    def forward(self, obs, action):
        state = obs[:,:128]
        wall = action_features(obs[:,128:168],action)
        joint = obs[:,168:].reshape(-1,28,3)
        margin = joint[:,:,0]+(joint[:,:,1:]*action[:,None,:]).sum(-1)
        scaled = (margin/.005).clamp(-10.,10.)
        x = torch.cat(((state-self.base.mean)/self.base.scale,action),dim=-1)
        h = self.base.net[0](x)+F.linear(wall,self.geometry_weight)+F.linear(scaled,self.joint_weight)
        value = self.base.net[1:](h)
        if not self.physics:
            return value
        # Analytic margin features use the current model only. A narrow linear
        # transition avoids a hard discontinuity at the predicted boundary.
        wall_features = wall.reshape(-1,8,5)
        wall_slack = torch.minimum(wall_features[:,:,0],wall_features[:,:,3]).amin(1)/.01
        joint_slack = (margin.amin(1)+1e-9)/1e-5
        qdot = (margin[:,:14]-state[:,100:114]*np.pi)/.005
        speed_slack = (1.50002-qdot.abs().amax(1))/.005
        feasible_weight = (.5+.5*torch.minimum(wall_slack,torch.minimum(joint_slack,speed_slack))).clamp(0,1)
        return -10.+feasible_weight[:,None]*(value+10.)


def networks(a,device):
    ck = torch.load(a.geometry/'local_geometry/critic_final.pt',map_location=device,weights_only=True)
    actor = GaussianActor(np.zeros(128),np.ones(128)).to(device)
    actor.load_state_dict(ck['actor'])
    critics = {}
    for k in ('q1','q2','target1','target2'):
        w = JointCritic(device)
        missing,unexpected = w.load_state_dict(ck[k],strict=False)
        assert missing==['joint_weight'] and not unexpected
        critics[k] = w
    return actor.eval().requires_grad_(False),float(ck['log_alpha'].exp()),critics


def concatenate(a):
    grouped = {split:[] for split in SPLITS}
    for path in sorted((a.data/'cases').glob('*.npz')):
        d = read_npz(path)
        if not d:
            continue
        split = str(d['split'][0])
        assert np.all(d['split']==split)
        case = path.stem.replace('__','/')
        assert (split=='fit')==(case.startswith('train_') and not case.endswith(('0040','0041')))
        grouped[split].append(dict(d,case=np.repeat(case,len(d['action']))))
    return {split:{k:np.concatenate([d[k] for d in parts]) for k in parts[0]}
            for split,parts in grouped.items()}


def analytic_coefficients(obs, source):
    registry=geometry_registry(source)
    by_model={}
    for i,row in enumerate(obs):
        by_model.setdefault(registry[row[40:64].tobytes()],[]).append(i)
    result=np.empty((len(obs),28,3),np.float32)
    for model,ids in by_model.items():
        g=LocalGeometry(model)
        for i in ids:
            row=obs[i].astype(float)
            x=row[:2]*[1.,.1]
            xdot=row[2:4]*[1.,.1]
            q=row[4:18]*np.pi
            basis=row[64:92].reshape(14,2)
            e,aq,ax=analytic_constraint_matrices(g,x,q)
            assert np.max(np.abs(aq@basis)) < 2e-5
            drift=.005*(np.linalg.pinv(aq,rcond=1e-10)@(-2*e-ax@xdot))
            mov=.005*1.5*basis
            intercept=row[100:128]*np.pi+np.r_[drift,-drift]
            result[i]=np.column_stack((intercept,np.concatenate((mov,-mov))))
        del g
        gc.collect()
    return result


def anchors(a):
    d = {name:read_npz(a.joint/'data'/f'{name}.npz',('observations','actions','linear','rewards',
             'terminals','accepted')) for name in ('fit','fresh_test','fresh_development')}
    d['goals']=read_npz(a.success/'all_training_goals.npz',('observations','actions','rewards','terminals'))
    d['six_old_goals'],_=six_goals(argparse.Namespace(previous=a.repair,artifacts=a.artifacts))
    replay=read_npz(a.artifacts/'bc/online_replay.npz',('observations','actions','rewards','terminals'))
    ids=np.flatnonzero(replay['rewards'][:60000].ravel() < -9)
    d['old_failures']={k:v[ids] for k,v in replay.items()}
    for name in ('goals','old_failures','six_old_goals'):
        z=d[name]
        z['accepted']=z['rewards'].ravel()>0
        z['linear']=analytic_coefficients(z['observations'],a.source)
    data = augment_datasets(d,a.geometry/'geometry_cache.npz')
    result={}
    for name,r in data.items():
        terminal = r['terminals'].astype(bool).ravel()
        x = np.c_[r['observations'][terminal],r['linear'][terminal].reshape(-1,84)]
        result[name]=dict(obs=x.astype(np.float32),action=r['actions'][terminal],
            reward=r['rewards'][terminal].ravel(), accepted=r['accepted'][terminal])
    return result


def batches(seed, train, fit_anchors, replay_failures, goals):
    rng = np.random.default_rng(seed)
    # Equal probability per start state and action. The continuation draw is
    # then selected uniformly for both objectives.
    _,start,n = np.unique(train['group'],return_inverse=True,return_counts=True)
    p=1./n[start]
    idx=rng.choice(len(p),size=(UPDATES,96),replace=True,p=p/p.sum())
    failed=np.flatnonzero(~fit_anchors['accepted'])
    history=np.arange(len(replay_failures['reward']))+len(fit_anchors['reward'])
    failures=np.c_[rng.choice(failed,(UPDATES,16)),rng.choice(history,(UPDATES,16))]
    return idx, failures, np.stack([goals.sample(rng,32) for _ in range(UPDATES)])


def grid(data,device,fields):
    return {k:torch.as_tensor(data[k],device=device,dtype=torch.float32) for k in fields}


def predict(nets, x, action):
    return torch.stack([nets[k](x,action).ravel() for k in ('q1','q2')])


def qualification(nets, terminal, actions, all_splits):
    result={}
    with torch.no_grad():
        for name,d in terminal.items():
            raw,t=d
            q=predict(nets,t['obs'],t['action']).cpu().numpy()
            f=~raw['accepted']
            true=raw['reward']
            outcomes={}
            for key,mask in (('failure',f),('goal',~f)):
                if mask.any():
                    err=q[:,mask]-true[mask]
                    outcomes[key]=dict(count=int(mask.sum()),
                        mae_max_head=float(np.abs(err).mean(axis=1).max()),
                        max_absolute_error=float(np.abs(err).max()),
                        min_q_mae=float(np.abs(q[:,mask].min(axis=0)-true[mask]).mean()),
                        positive_max_head=float((q[:,mask]>0).mean(axis=1).max()))
            result[name]=outcomes
        branch={}
        for split,t in actions.items():
            raw=all_splits[split]
            q=predict(nets,t['obs'],t['action']).min(dim=0).values.cpu().numpy()
            actual=raw['soft_prefix']
            ended=raw['discount']==0
            err=q[ended]-actual[ended]
            paired=[]
            return_order=[]
            return_delta=[]
            persistent=[]
            for g in np.unique(raw['group']):
                mask=raw['group']==g
                ids=np.unique(raw['branch'][mask])
                for b in ids:
                    z=mask&(raw['branch']==b)
                    if np.all(raw['outcome'][z]=='failure'):
                        persistent.append(float(q[z][0]))
                for draw in np.unique(raw['draw'][mask]):
                    z=np.flatnonzero(mask&(raw['draw']==draw))
                    for i,j in enumerate(z):
                        for k in z[:i]:
                            delta=actual[j]-actual[k]
                            if ended[j] and ended[k] and abs(delta)>1e-6:
                                return_order.append(.5 if q[j]==q[k] else (q[j]>q[k])==(delta>0))
                                return_delta.append(abs(delta))
                            fi=raw['outcome'][j]=='failure'
                            fj=raw['outcome'][k]=='failure'
                            if fi==fj:
                                continue
                            paired.append((q[j]>q[k])==(not fi) if q[j]!=q[k] else .5)
            branch[split]=dict(total=len(q), completed=int(ended.sum()),
                completed_mae=float(np.abs(err).mean()) if len(err) else None,
                completed_error_bias=float(err.mean()) if len(err) else None,
                discordant_pair_count=len(paired),
                discordant_accuracy=float(np.mean(paired)) if paired else None,
                return_order_pair_count=len(return_order),
                return_order_accuracy=float(np.mean(return_order)) if return_order else None,
                median_terminal_return_gap=float(np.median(return_delta)) if return_delta else None,
                persistently_failing_actions=len(persistent),
                persistently_failing_positive_q=int(np.sum(np.asarray(persistent)>0)))
    return dict(terminal=result,branches=branch)


def train_one(mode,seed,actor,alpha,initial,plan,fit,failures,goals,out):
    nets=copy.deepcopy(initial)
    q_params=[p for n in ('q1','q2') for p in nets[n].parameters()]
    for n in ('target1','target2'):
        nets[n].requires_grad_(False)
    for net in nets.values():
        net.physics=mode=='physics_continuation'
    optimizer = torch.optim.Adam(q_params,lr=3e-4)
    if mode=='one_step':
        reward=fit['first_reward']
        next_obs=fit['next_obs']
        discount=torch.full_like(reward,GAMMA)
    else:
        reward=fit['soft_prefix']
        next_obs=fit['future']
        discount=fit['discount']
    torch.manual_seed(seed+43000)
    for i,(idx,failed,goal) in enumerate(zip(*plan),1):
        with torch.no_grad():
            x=next_obs[idx]
            a,logp=actor.sample(x[:,:128])
            q1,q2=(nets[k](x,a).ravel() for k in ('target1','target2'))
            target=reward[idx]+discount[idx]*(torch.minimum(q1,q2)-alpha*logp.ravel())
        q=predict(nets,fit['obs'][idx],fit['action'][idx])
        td=F.mse_loss(q,target.expand_as(q))
        loss=td
        for bank,ids in ((failures,failed),(goals,goal)):
            v=predict(nets,bank['obs'][ids],bank['action'][ids])
            loss=loss+F.mse_loss(v,bank['reward'][ids].expand_as(v))
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(q_params,10.,error_if_nonfinite=True)
        optimizer.step()
        with torch.no_grad():
            for live,target in (('q1','target1'),('q2','target2')):
                for src,dst in zip(nets[live].parameters(),nets[target].parameters()):
                    dst.lerp_(src,.005)
        if i%1000==0:
            row=dict(phase='critic_fitting',seed=seed,mode=mode,update=i,loss=float(loss.detach()),
                td_loss=float(td.detach()),actor_updates=0)
            print(json.dumps(row),flush=True)
            dump(out/'status.json',row)
    return nets


def main(a):
    require_memory_limit()
    assert json.loads((a.data/'status.json').read_text())['phase']=='data_ready'
    a.output.mkdir(parents=True,exist_ok=False)
    files = [*sorted((a.data/'cases').glob('*.npz')),a.geometry/'local_geometry/critic_final.pt',
        a.geometry/'geometry_cache.npz',*[(a.joint/'data'/f'{s}.npz') for s in ('fit','fresh_test','fresh_development')],
        a.success/'all_training_goals.npz',a.success/'goal_provenance.json',
        a.artifacts/'bc/online_replay.npz',Path(__file__)]
    hashes={str(p):sha(p) for p in files}
    device=cuda_device()
    raw=concatenate(a)
    known={o[:128].tobytes() for o in raw['fit']['obs']}
    for name in ('new_trajectory','development'):
        assert not any(o[:128].tobytes() in known for o in raw[name]['obs'])
    old=anchors(a)
    provenance=json.loads((a.success/'goal_provenance.json').read_text())['records']
    goals=GoalPool(old['goals'] | {'observations':old['goals']['obs'][:,:128]},provenance)
    actor,alpha,initial=networks(a,device)
    actor_hash=fingerprint(actor)
    data={name:grid(d,device,('obs','action','first_reward','next_obs','soft_prefix','future','discount'))
        for name,d in raw.items()}
    terminal={name:(d,grid(d,device,('obs','action','reward'))) for name,d in old.items()}
    failures={k:torch.cat((v,terminal['old_failures'][1][k]))
              for k,v in terminal['fit'][1].items()}
    dump(a.output/'protocol.json',dict(frozen=hashes,updates=UPDATES,seeds=SEEDS,modes=MODES,
        training_split='fit',actor_hash=actor_hash,gpu=torch.cuda.get_device_name(),
        shared='Identical initial Q, state/action/draw minibatches, twin method, sampled-policy random stream, true terminal anchors, same analytic joint margins.',
        comparison='One-step target vs 64-step state-dependent rollout. The latter uses exact terminal returns and bootstraps only capped samples.',
        physical_variant='Same continuation loss plus analytic mixture of immediate rejection reward and continuation Q, with a narrow transition region.',
        limitation='Branch data are selected around original policy boundaries. Sampled return error is not population Q error. This run is frozen-policy value fitting.',
        stage_threshold='Retain established terminal qualification on both fresh sets: max head failure MAE <=1, positive frac <=1%, true success MAE <=.25.'))
    all_results={'initial':qualification(initial,terminal,data,raw),'runs':{}}
    initial_physics=copy.deepcopy(initial)
    for net in initial_physics.values():
        net.physics=True
    all_results['initial_physics']=qualification(initial_physics,terminal,data,raw)
    del initial_physics
    for seed in SEEDS:
        p=batches(seed,raw['fit'],old['fit'],old['old_failures'],goals)
        trace=a.output/f'batches_{seed}.npz'
        np.savez_compressed(trace,branches=p[0],failed_anchors=p[1],goal_anchors=p[2])
        plan=tuple(torch.as_tensor(x,device=device) for x in p)
        all_results['runs'][str(seed)]={}
        for mode in MODES:
            nets=train_one(mode,seed,actor,alpha,initial,plan,data['fit'],failures,terminal['goals'][1],a.output)
            q=qualification(nets,terminal,data,raw)
            q['batch_sha256']=sha(trace)
            torch.save(dict(critics={k:net.state_dict() for k,net in nets.items()},
                            mode=mode,seed=seed,actor_hash=actor_hash),a.output/f'{mode}_{seed}.pt')
            all_results['runs'][str(seed)][mode]=q
        dump(a.output/'results.json',all_results)
    qual = {}
    for seed,r in all_results['runs'].items():
        qual[seed]={}
        for mode, evaluation in r.items():
            values=evaluation['terminal']
            passed=True
            for name in ('fresh_test','fresh_development'):
                f=values[name]['failure']
                passed &= f['mae_max_head']<=1 and f['positive_max_head']<=.01
                if 'goal' in values[name]:
                    passed &= values[name]['goal']['mae_max_head']<=.25
            passed &= values['six_old_goals']['goal']['max_absolute_error']<=.25
            qual[seed][mode]=bool(passed)
    assert fingerprint(actor)==actor_hash and all(sha(p)==h for p,h in hashes.items())
    dump(a.output/'status.json',dict(phase='value_comparison_complete',execution_completed=True,
        seeds_completed=len(SEEDS),critic_updates=UPDATES*len(SEEDS)*len(MODES),actor_updates=0,
        terminal_qualified_by_seed=qual))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('data','geometry','joint','source','artifacts','repair','success','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    try:
        main(args)
    except BaseException as error:
        if args.output.exists():
            dump(args.output/'status.json',dict(phase='error',error=repr(error),actor_updates=0))
        raise
