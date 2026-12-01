"""Frozen SAC critic/feasibility alignment, no learning or protected execution.

Terminal targets are exact scaled rewards. Nonterminal soft-return estimates
use each checkpoint's own stochastic Actor and alpha. Budget-censored samples
are explicitly not Q targets. Action-space ascent is not a parameter update.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time
import traceback

import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr3_sac import GaussianActor,Critic,GAMMA
from tools.gfr7_n0i_feasibility import assess
from tools.gfr13_boundary_qualification import candidate,fd_gradient
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state,pack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_remount_evaluate import ROOT,dump,sha,audit_motion
from tools.audit_static_collision import CollisionChecker
from tools.gfr4_common import require_memory_limit

MC_SEEDS=tuple(range(1001,1009))
ROLLOUT_CAP=256


class FrozenSAC:
    def __init__(self,path):
        if not torch.cuda.is_available():raise RuntimeError('CUDA required')
        self.path=path;self.saved=torch.load(path,map_location='cuda:0',weights_only=True)
        self.actor=GaussianActor(np.zeros(128),np.ones(128)).cuda()
        self.q1=Critic(np.zeros(128),np.ones(128)).cuda();self.q2=Critic(np.zeros(128),np.ones(128)).cuda()
        for name in ('actor','q1','q2'):
            net=getattr(self,name);net.load_state_dict(self.saved[name]);net.eval().requires_grad_(False)
        self.alpha=float(self.saved['log_alpha'].exp())
    @torch.no_grad()
    def act(self,obs,epsilon=None):
        x=torch.as_tensor(obs,dtype=torch.float32,device='cuda:0')
        if epsilon is None:return self.actor.sample(x,True)[0].cpu().numpy(),None
        hidden=self.actor.net[:4]((x-self.actor.mean)/self.actor.scale)
        mu=self.actor.net[4](hidden);log_std=self.actor.log_std(hidden).clamp(-5.,1.)
        pre=mu+log_std.exp()*torch.as_tensor(epsilon,dtype=torch.float32,device='cuda:0')
        dist=torch.distributions.Normal(mu,log_std.exp())
        lp=(dist.log_prob(pre)-2*(math.log(2)-pre-F.softplus(-2*pre))).sum()
        return torch.tanh(pre).cpu().numpy(),float(lp)
    @torch.no_grad()
    def values(self,obs,actions):
        a=torch.as_tensor(np.asarray(actions),dtype=torch.float32,device='cuda:0')
        o=torch.as_tensor(obs,dtype=torch.float32,device='cuda:0').expand(len(a),-1)
        return torch.cat([self.q1(o,a),self.q2(o,a)],1).cpu().numpy()
    def gradient(self,obs,action):
        o=torch.as_tensor(obs,dtype=torch.float32,device='cuda:0')[None]
        a=torch.tensor(action,dtype=torch.float32,device='cuda:0',requires_grad=True)
        q=torch.minimum(self.q1(o,a[None]),self.q2(o,a[None]))
        return torch.autograd.grad(q.sum(),a)[0].detach().cpu().numpy()
    def unchanged(self):
        return all(torch.equal(v,self.saved[name][k]) for name in ('actor','q1','q2')
                   for k,v in getattr(self,name).state_dict().items())


def exact_step(env,state,action,audit=None):
    obs=unpack_state(env,state);x,q=env._x.copy(),env._q.copy()
    previous=np.asarray(state,dtype=float)[45:47]/env.r_max
    nxt,reward,terminated,truncated,info=env.step(np.asarray(action,np.float32))
    assert info['projection_calls']==info['governor_calls']==info['recovery_calls']==0
    passed=env._last_direct_accepted
    if not passed:
        assert terminated and not truncated and info['termination']=='direct_rejected'
        np.testing.assert_array_equal(env._x,x);np.testing.assert_array_equal(env._q,q)
        exact=(-1000.-.01-.01*float(np.sum((np.asarray(action,np.float32)-previous)**2)))/100.
        assert abs(reward/100.-exact)<1e-10
    elif audit is not None:assert not audit_motion(env,audit,x,q)['violations']
    return dict(reward=reward/100.,terminal=bool(terminated),truncated=bool(truncated),
        feasible=passed,termination=info['termination'],next_state=pack_state(env),next_observation=nxt,
        clearance_margin_m=float(env._last_direct_candidate['d_actual_m']-env.d_safe))


def soft_rollout(env,audit,state,initial,learner,eps):
    unpack_state(env,state);total=0.;plain=0.;accepted=0;rows=[]
    for k in range(ROLLOUT_CAP):
        obs=env.last_policy_observation.copy()
        action,lp=(np.asarray(initial,np.float32),0.) if k==0 else learner.act(obs,eps[k])
        before=pack_state(env);r=exact_step(env,before,action,audit)
        soft=r['reward']-(learner.alpha*lp if k else 0.)
        total+=GAMMA**k*soft;plain+=GAMMA**k*r['reward'];accepted+=r['feasible']
        rows.append(dict(step=k,action=action.tolist(),scaled_reward=r['reward'],future_log_prob=lp if k else None,
            direct_accepted=r['feasible'],clearance_margin_m=r['clearance_margin_m']))
        if r['terminal'] or r['truncated']:
            return dict(terminated=r['terminal'],censored=not r['terminal'],termination=r['termination'],
                soft_return=total if r['terminal'] else None,discounted_reward_return=plain if r['terminal'] else None,
                soft_prefix=total,steps=k+1,accepted_steps=accepted,rows=rows)
    return dict(terminated=False,censored=True,termination='audit_budget_censored',soft_return=None,
        discounted_reward_return=None,soft_prefix=total,steps=ROLLOUT_CAP,accepted_steps=accepted,rows=rows)


def build_states():
    n0=ROOT/'outputs/gfr_foresight_n0_20261126/states.json'
    jobs={r['id']:r for r in json.loads(n0.read_text()) if r['split']=='development'}
    result=[];sources=[n0]
    for sid in ('s008','s009'):
        origin=ROOT/f'outputs/gfr_foresight_n0i_20261127/{sid}_origin_1.json'
        scan=ROOT/f'outputs/gfr_foresight_n0i_20261127/{sid}_scan_1.json'
        row=json.loads(origin.read_text())['rows'][-1];pool=json.loads(scan.read_text())
        np.testing.assert_array_equal(row['state_before'],pool['state'])
        result.append(dict(id=sid+'_first_rejection',record=jobs[sid]['record'],state=row['state_before'],
            rejected_action=row['action'],pool=pool['rows'],source=str(origin)))
        sources.extend([origin,scan])
    j1=ROOT/'outputs/gfr_local_feasible_bc_gpu_20261127'
    with np.load(j1/'dataset.npz') as data:arrays={k:data[k].copy() for k in data.files}
    meta=json.loads((j1/'dataset_metadata.json').read_text())
    records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
    indices=[int(i) for i in np.flatnonzero(arrays['repair']) if meta[int(i)]['case']!='train_01/traj_0000']
    chosen=[indices[k] for k in (0,len(indices)//2,len(indices)-1)]
    rows={}
    with (j1/'candidate_labels.jsonl').open() as stream:
        for line in stream:
            d=json.loads(line)
            if d['sample_index'] in chosen:rows[d['sample_index']]=d
    for i in chosen:
        result.append(dict(id=f'train_repair_{i}',record=records[meta[i]['case']],state=arrays['states'][i].tolist(),
            rejected_action=arrays['reference_actions'][i].tolist(),pool=rows[i]['candidates'],source=str(j1/'candidate_labels.jsonl')))
    sources.extend([j1/'dataset.npz',j1/'dataset_metadata.json',j1/'candidate_labels.jsonl'])
    j4=ROOT/'outputs/gfr_feasible_set_ablation_gpu_20261127'
    episode=j4/'evaluations/J4_A_tie_continuity_seed11/s008.json'
    scan=j4/'failure_diagnostics/J4_A_tie_continuity_seed11_s008.json'
    row=json.loads(episode.read_text())['rows'][-1];pool=json.loads(scan.read_text())['rows']
    result.append(dict(id='J4A_seed11_s008_failure',record=jobs['s008']['record'],state=row['state_before'],
        rejected_action=row['action'],pool=pool,source=str(episode)))
    sources.extend([episode,scan]);return result,sources


def replay_audit(out,learners,jobs):
    root=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126'
    with np.load(root/'bc/online_replay.npz') as d:replay={k:d[k].copy() for k in d.files}
    demos=[];demo_term=[]
    for path in sorted((root/'demonstrations').glob('*.npz')):
        with np.load(path) as d:
            demos.append(d['observations'].copy())
            ids=np.flatnonzero((d['terminals'].ravel()==1)&(d['rewards'].ravel()>0))
            for i in ids:demo_term.append((d['observations'][i],d['actions'][i],float(d['rewards'][i])))
    demo_obs=np.concatenate(demos);probes=[]
    for checkpoint,net in learners.items():
        groups={}
        failure=(replay['rewards'].ravel()<-9)&(replay['terminals'].ravel()==1)
        for name,mask in [('online_first60k_failures',failure&(np.arange(len(failure))<60000)),
                          ('online_later60k_failures',failure&(np.arange(len(failure))>=60000))]:
            ids=np.flatnonzero(mask);ids=ids[np.linspace(0,len(ids)-1,min(256,len(ids)),dtype=int)]
            pred=[]
            for i in ids:pred.append(net.values(replay['observations'][i],[replay['actions'][i]])[0])
            q=np.asarray(pred);target=replay['rewards'][ids].ravel();error=q.min(1)-target
            groups[name]=dict(n=len(ids),q_mean=float(q.min(1).mean()),target_mean=float(target.mean()),
                mae=float(np.abs(error).mean()),overestimated_by_more_than1=int(np.sum(error>1)),
                q1_mae=float(np.abs(q[:,0]-target).mean()),q2_mae=float(np.abs(q[:,1]-target).mean()))
        values=np.array([net.values(o,[a])[0] for o,a,r in demo_term]);targets=np.array([r for o,a,r in demo_term])
        groups['demonstration_success_terminals']=dict(n=len(targets),q_mean=float(values.min(1).mean()),
            target_mean=float(targets.mean()),mae=float(np.abs(values.min(1)-targets).mean()))
        probes.append(dict(checkpoint=checkpoint,groups=groups))
    membership=[];scale=learners[60000].actor.scale.detach().cpu().numpy()
    for job in jobs:
        row=dict(state=job['id'],available_buffer_matches={})
        for name,values in [('demonstrations',demo_obs),('online_first60k',replay['observations'][:60000]),
                            ('online_later60k',replay['observations'][60000:])]:
            distance=np.linalg.norm((values-job['observation'])/scale,axis=1)
            row['available_buffer_matches'][name]=dict(exact=int(np.sum(np.all(values==job['observation'],axis=1))),
                nearest_normalized_L2=float(distance.min()))
        membership.append(row)
    dump(out/'buffer_audit.json',dict(terminal_calibration=probes,state_membership=membership,
        limits='Available replay is not proof a sample was drawn; absence of an exact observation is not unseen-installation generalization. Later60k is only temporally unseen to60k, not to120k.'))


def run(args):
    require_memory_limit();install_guards();torch.set_num_threads(1);torch.use_deterministic_algorithms(True)
    start=time.monotonic();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    def status(**kw):dump(out/'status.json',dict(execution_completed=False,trained=False,elapsed_s=time.monotonic()-start,**kw))
    jobs,sources=build_states();learners={}
    for step in (60000,120000):
        path=ROOT/f'outputs/gfr_sac_demo_paired_gpu_20261126/bc/sac_{step:06d}.pt'
        learners[step]=FrozenSAC(path);sources.append(path)
    sources.extend([Path(__file__).resolve(),ROOT/'hil-serl/tools/gfr3_sac.py',ROOT/'hil-serl/tools/gfr1_direct_only_env.py'])
    hashes={str(p):sha(p) for p in sources}
    dump(out/'protocol.json',dict(stage='Critic-Feasibility Alignment Audit',no_training=True,
        checkpoints=[60000,120000],device='cuda',gamma=GAMMA,alpha={str(k):v.alpha for k,v in learners.items()},
        states='6 existing development/training failure states; no30heldoutstates',
        terminal_target='actual DirectOnly reward/100; no entropy on fixed initial action, no bootstrap after rejection',
        stochastic_return='sum gamma^k reward[k] minus sum k>=1 gamma^k alpha logpi(a[k]|s[k]); own frozen actor per checkpoint',
        continuation_cap=ROLLOUT_CAP,seeds=MC_SEEDS,censoring='budget cutoff is not task success or terminal; soft_return=null; no truncated prefix used as Q ground truth',
        candidates='existing pools plus both frozen Actor means; MC original rejected, maximum-margin feasible, closest feasible to mean, own Q maximum',
        gradients='unit action-space grad min(Q1,Q2), positive/negative and analytic feasible direction; steps .001,.01,.05,.1',
        gradient_limit='not a SAC parameter update: entropy, BC, optimizer state and cross-state parameter sharing are not applied',
        ranking='paired common random eps; score only fully terminated8/8 candidates; report censoring and finite-MC uncertainty',
        sources=hashes))
    # Cache exact observations before any scoring, no policy updates.
    for job in jobs:
        env=make_env(job['record'])
        try:job['observation']=unpack_state(env,job['state']).copy()
        finally:env.close()
    status(phase='terminal_and_replay_audit');replay_audit(out,learners,jobs)
    eps={seed:np.random.default_rng(seed).normal(size=(ROLLOUT_CAP,2)).astype(np.float32) for seed in MC_SEEDS}
    results=[]
    for job in jobs:
        directory=out/job['id'];directory.mkdir();env=make_env(job['record']);audit=CollisionChecker(job['record']['true_model'])
        try:
            obs=unpack_state(env,job['state']);pool={}
            for r in job['pool']:
                a=np.asarray(r['action'],np.float32);pool.setdefault(a.tobytes(),a)
            for learner in learners.values():
                a,_=learner.act(obs);pool.setdefault(a.tobytes(),a)
            raw=np.asarray(job['rejected_action'],np.float32);pool.setdefault(raw.tobytes(),raw)
            checks=[]
            for i,a in enumerate(pool.values()):
                status(phase='same_state_candidates',state=job['id'],candidate=i)
                unpack_state(env,job['state']);checked=assess(env,a)
                step=exact_step(env,job['state'],a)
                checks.append(dict(action=a.tolist(),feasible=checked['feasible'],score=checked['score'],
                    reward=step['reward'],terminal=step['terminal'],reasons=checked['reasons']))
            assert not exact_step(env,job['state'],raw)['feasible']
            actions=np.array([r['action'] for r in checks],np.float32);valid=np.array([r['feasible'] for r in checks])
            assert valid.any() and (~valid).any()
            for step,learner in learners.items():
                status(phase='critic_action_gradients',checkpoint=step,state=job['id'])
                q12=learner.values(obs,actions);q=q12.min(1)
                margin=int(max(np.flatnonzero(valid),key=lambda i:checks[i]['score']))
                mean,_=learner.act(obs);closest=int(min(np.flatnonzero(valid),key=lambda i:np.linalg.norm(actions[i]-mean)))
                selected={'recorded_rejection':int(np.flatnonzero(np.all(actions==raw,axis=1))[0]),
                    'margin_feasible':margin,'closest_feasible':closest,'critic_max':int(np.argmax(q))}
                rejected_error=q[~valid]-np.array([r['reward'] for r in checks])[~valid]
                gradients=[]
                for label,anchor in [('actor_mean',mean),('feasible_margin',actions[margin]),('recorded_rejection',raw)]:
                    unpack_state(env,job['state']);base=assess(env,anchor);grad=learner.gradient(obs,anchor)
                    c=candidate(env,anchor);pairs=pair_distances(env.checker,c['x_next'],c['q_next']);pair=int(np.argmin(pairs))
                    # symmetric finite difference requires an interior action;
                    # at a saturated coordinate use a nearby interior diagnostic.
                    interior=np.clip(anchor,-.999,.999);normal,_=fd_gradient(env,interior,pair,3e-4)
                    directions={'Q_ascent':grad,'Q_descent':-grad,'clearance_ascent':normal}
                    originalq=float(learner.values(obs,[anchor]).min())
                    for name,d in directions.items():
                        norm=float(np.linalg.norm(d))
                        if norm<1e-12:continue
                        for size in (.001,.01,.05,.1):
                            a=np.clip(anchor+size*d/norm,-1,1).astype(np.float32)
                            unpack_state(env,job['state']);verdict=assess(env,a)
                            gradients.append(dict(anchor=label,direction=name,size=size,action=a.tolist(),
                                actual_displacement=float(np.linalg.norm(a-anchor)),initial_feasible=base['feasible'],
                                feasible=verdict['feasible'],reasons=verdict['reasons'],q_before=originalq,
                                q_after=float(learner.values(obs,[a]).min()),
                                initial_clearance_m=base['check']['d_actual_m'],clearance_m=verdict['check']['d_actual_m']))
                rollouts=[]
                for index in sorted(set(selected.values())):
                    runs=[]
                    for seed in MC_SEEDS:
                        status(phase='frozen_stochastic_rollout',state=job['id'],checkpoint=step,candidate=index,mc_seed=seed)
                        r=soft_rollout(env,audit,job['state'],actions[index],learner,eps[seed]);r['seed']=seed;runs.append(r)
                    filename=f'rollout_{step}_{index}.json';dump(directory/filename,runs)
                    complete=all(r['terminated'] for r in runs)
                    values=np.array([r['soft_return'] for r in runs]) if complete else None
                    rollouts.append(dict(index=index,names=[k for k,v in selected.items() if v==index],
                        feasible=bool(valid[index]),q=float(q[index]),q1=float(q12[index,0]),q2=float(q12[index,1]),
                        all_terminated=complete,censored=sum(r['censored'] for r in runs),
                        mean_soft_return=float(values.mean()) if complete else None,
                        standard_error=float(values.std(ddof=1)/np.sqrt(len(values))) if complete else None,
                        returns=[r['soft_return'] for r in runs],file=filename))
                ranking=[]
                complete=[r for r in rollouts if r['all_terminated']]
                for j,a in enumerate(complete):
                    for b in complete[j+1:]:
                        difference=np.array(a['returns'])-np.array(b['returns'])
                        mean_diff=float(difference.mean());se=float(difference.std(ddof=1)/np.sqrt(len(difference)))
                        ranking.append(dict(a=a['index'],b=b['index'],q_difference=a['q']-b['q'],
                            return_difference=mean_diff,paired_standard_error=se,
                            diagnostic_separated=abs(mean_diff)>max(2*se,1e-4),
                            same_order=bool((a['q']-b['q'])*mean_diff>0)))
                summary=dict(state=job['id'],checkpoint=step,alpha=learner.alpha,pool_size=len(checks),
                    immediately_rejected=int((~valid).sum()),terminal_q_mae=float(np.abs(rejected_error).mean()),
                    terminal_q_bias=float(rejected_error.mean()),terminal_q_range=[float(q[~valid].min()),float(q[~valid].max())],
                    critic_max_feasible=bool(valid[np.argmax(q)]),selected=selected,rollouts=rollouts,ranking=ranking,
                    gradients=gradients,candidate_q=[dict(**r,q1=float(v[0]),q2=float(v[1])) for r,v in zip(checks,q12)])
                dump(directory/f'audit_{step}.json',summary)
                results.append({k:v for k,v in summary.items() if k not in ('candidate_q','gradients')})
                dump(out/'results.partial.json',results)
        finally:env.close()
    assert all(net.unchanged() for net in learners.values()) and all(sha(p)==h for p,h in hashes.items())
    dump(out/'results.json',dict(cases=results,no_training=True,weights_unchanged=True,heldout_queried=False))
    status(phase='completed_alignment_audit');dump(out/'status.json',dict(phase='completed_alignment_audit',execution_completed=True,
        trained=False,weights_unchanged=True,heldout_queried=False,elapsed_s=time.monotonic()-start))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    try:run(args)
    except Exception:
        if args.output.exists():dump(args.output/'error.json',dict(traceback=traceback.format_exc()))
        raise
