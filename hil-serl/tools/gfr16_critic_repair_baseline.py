"""Gated supervised repair of the original60k critics, with frozen policy.

Exact terminal targets and complete own-policy soft-return labels only. Repair
validation installations are excluded from all repair batches. No Bellman
bootstrap or Actor updates until all value/ranking gates pass.
"""
import argparse
import copy
import json
from pathlib import Path
import time
import traceback

import numpy as np
import torch
from torch.nn import functional as F

from tools.gfr15_critic_alignment import FrozenSAC,exact_step,build_states,GAMMA
from tools.gfr7_n0i_feasibility import assess
from tools.gfr13_boundary_qualification import candidate
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state,pack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_remount_evaluate import ROOT,dump,sha
from tools.audit_static_collision import CollisionChecker
from tools.gfr4_common import require_memory_limit

FIT_STATES={'s008_first_rejection','s009_first_rejection','train_repair_3278'}
FIT_INSTALLS={'train_01','train_03','train_05'}
VAL_INSTALLS={'train_00','train_02','train_04'}
LOST_CASES=('train_00/traj_0000','train_02/traj_0000','train_04/traj_0001')
UPDATES=3000


def add(rowlist,obs,action,target,kind,group):
    rowlist.append(dict(obs=np.asarray(obs,np.float32).tolist(),action=np.asarray(action,np.float32).tolist(),
        target=float(target),kind=kind,group=group))


def existing_supervision():
    root=ROOT/'outputs/gfr_critic_alignment_gpu_20261127_r1'
    jobs,files=build_states();train=[];validation=[];ranks={'train':[],'validation':[]}
    for job in jobs:
        path=root/job['id']/'audit_60000.json';files.append(path);d=json.loads(path.read_text())
        env=make_env(job['record'])
        try:obs=unpack_state(env,job['state'])
        finally:env.close()
        split='train' if job['id'] in FIT_STATES else 'validation';target=train if split=='train' else validation
        for c in d['candidate_q']:
            if not c['feasible']:
                assert c['terminal'];add(target,obs,c['action'],c['reward'],'reject',job['id'])
        for c in d['rollouts']:
            if c['feasible'] and c['all_terminated']:
                add(target,obs,d['candidate_q'][c['index']]['action'],c['mean_soft_return'],'nonterminal',job['id'])
        for p in d['ranking']:
            if p['diagnostic_separated']:
                ranks[split].append(dict(obs=obs.tolist(),a=d['candidate_q'][p['a']]['action'],
                    b=d['candidate_q'][p['b']]['action'],difference=p['return_difference'],group=job['id']))
    demos=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/demonstrations'
    for path in sorted(demos.glob('*.npz')):
        install=path.stem.split('__')[0]
        if install not in FIT_INSTALLS|VAL_INSTALLS:continue
        files.append(path)
        with np.load(path) as d:
            ids=np.flatnonzero((d['terminals'].ravel()==1)&(d['rewards'].ravel()>0))
            for i in ids:add(train if install in FIT_INSTALLS else validation,d['observations'][i],d['actions'][i],d['rewards'].ravel()[i],
                             'success',path.stem)
    return train,validation,ranks,files


def lost_states(out,old,new,status):
    root=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/bc'
    records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
    jobs=[];evidence=[];files=[]
    for case in LOST_CASES:
        name=case.replace('/','__');paths=[root/f'evaluation_{step}/{name}.summary.json' for step in ('060000','120000')]
        prior,later=[json.loads(p.read_text()) for p in paths];files.extend(paths)
        assert prior['completed'] and not later['completed']
        record=records[case];env=make_env(record);auditor=CollisionChecker(record['true_model']);tail=[]
        try:
            for index in range(later['steps']+1):
                if index%100==0:status(phase='replaying_regressed_120k',case=case,step=index)
                state=pack_state(env);obs=env.last_policy_observation.copy();action,_=new.act(obs)
                r=exact_step(env,state,action,auditor)
                tail.append(dict(state=state.tolist(),action=action.tolist(),step=index,accepted=r['feasible']))
                tail=tail[-11:]
                if r['terminal']:
                    assert not r['feasible'] and index+1==later['steps'];break
            else:raise AssertionError('Failure replay mismatch')
            failure_state=np.asarray(tail[-1]['state']);target_u=failure_state[0]
        finally:env.close()
        env=make_env(record)
        try:
            count=0
            while env._u<target_u-1e-10:
                if count%100==0:status(phase='replaying_successful_60k_prefix',case=case,step=count)
                state=pack_state(env);action,_=old.act(env.last_policy_observation)
                r=exact_step(env,state,action,auditor);assert r['feasible'];count+=1
            success_state=pack_state(env);assert abs(success_state[0]-target_u)<1e-10
            cross=[]
            for state_name,state in [('120k_failure_path',failure_state),('60k_success_path',success_state)]:
                obs=unpack_state(env,state)
                for policy_name,policy in [('60k',old),('120k',new)]:
                    a,_=policy.act(obs);c=assess(env,a)
                    cross.append(dict(state_path=state_name,actor=policy_name,action=a.tolist(),feasible=c['feasible'],
                        reasons=c['reasons'],q60=old.values(obs,[a])[0].tolist(),q120=new.values(obs,[a])[0].tolist()))
            unpack_state(env,failure_state);obs=env.last_policy_observation.copy()
            actions=[old.act(obs)[0],new.act(obs)[0],failure_state[45:47]/env.r_max]
            actions.extend(np.array([a,b]) for a in np.linspace(-1,1,9) for b in np.linspace(-1,1,9))
            actions=list({np.asarray(a,np.float32).tobytes():np.asarray(a,np.float32) for a in actions}.values())
            pool=[]
            for a in actions:
                unpack_state(env,failure_state);c=assess(env,a);r=exact_step(env,failure_state,a)
                pool.append(dict(action=a.tolist(),feasible=c['feasible'],reward=r['reward'],terminal=r['terminal'],score=c['score']))
            job=dict(id=name,record=record,state=failure_state.tolist(),observation=obs.tolist(),pool=pool,
                success_path_state=success_state.tolist(),cross=cross,tail=tail)
            jobs.append(job);dump(out/f'regression_{name}.json',job)
            evidence.append(dict(case=case,old_completed=True,new_failure_attempt=later['steps'],common_u=target_u,
                sampled_feasible=sum(r['feasible'] for r in pool),sampled_total=len(pool),cross=cross))
        finally:env.close()
    dump(out/'regression_replay.json',evidence);return jobs,files


def tensors(rows):
    result={}
    for kind in sorted({r['kind'] for r in rows}):
        part=[r for r in rows if r['kind']==kind]
        counts={g:sum(r['group']==g for r in part) for g in {r['group'] for r in part}}
        result[kind]=dict(obs=torch.tensor([r['obs'] for r in part],device='cuda:0'),
            action=torch.tensor([r['action'] for r in part],device='cuda:0'),
            y=torch.tensor([r['target'] for r in part],device='cuda:0')[:,None],
            weights=torch.tensor([1/counts[r['group']] for r in part],device='cuda:0'))
    return result


def calibrate_metrics(net,rows):
    result={}
    with torch.no_grad():
        for kind,t in tensors(rows).items():
            q=torch.cat([net.q1(t['obs'],t['action']),net.q2(t['obs'],t['action'])],1)
            y=t['y'];part={}
            for name,pred in [('q1',q[:,0:1]),('q2',q[:,1:2]),('min',q.min(1,keepdim=True).values)]:
                e=(pred-y).ravel()
                part[name]=dict(mae=float(e.abs().mean()),bias=float(e.mean()),p95_abs=float(torch.quantile(e.abs(),.95)),
                    predicted_mean=float(pred.mean()),target_mean=float(y.mean()))
            result[kind]=dict(n=len(y),**part)
    return result


def ranking_metrics(net,ranks):
    rows=[]
    for r in ranks:
        q=net.values(r['obs'],[r['a'],r['b']]).min(1);diff=float(q[0]-q[1])
        rows.append(dict(group=r['group'],target_difference=r['difference'],q_difference=diff,
            correct=bool(diff*r['difference']>0)))
    return dict(n=len(rows),groups=len({r['group'] for r in rows}),correct=sum(r['correct'] for r in rows),rows=rows)


def evaluate(net,train,validation,ranks,primary):
    return dict(fit=calibrate_metrics(net,train),validation=calibrate_metrics(net,validation),
        primary_regression=calibrate_metrics(net,primary),fit_ranking=ranking_metrics(net,ranks['train']),
        validation_ranking=ranking_metrics(net,ranks['validation']))


def gate(report,baseline):
    checks={}
    for name in ('q1','q2','min'):
        checks[f'primary_reject_{name}']=report['primary_regression']['reject'][name]['mae']<=1 and report['primary_regression']['reject'][name]['p95_abs']<=2
        checks[f'validation_reject_{name}']=report['validation']['reject'][name]['mae']<=1 and report['validation']['reject'][name]['p95_abs']<=2
        success=report['validation']['success'][name]['mae']
        checks[f'validation_success_{name}']=success<=.25 and success<=baseline['validation']['success'][name]['mae']+.05
    rank=report['validation_ranking']
    checks['ranking_coverage']=rank['n']>=6 and rank['groups']>=2
    checks['ranking_accuracy']=rank['correct']/max(1,rank['n'])>=.8
    return dict(passed=all(checks.values()),checks=checks)


def full_regression_returns(out,jobs,policy,status):
    """Only reached after cheap calibration gates. No artificial tail targets."""
    ranks=[];rows=[]
    for job in jobs:
        env=make_env(job['record']);audit=CollisionChecker(job['record']['true_model'])
        try:
            valid=[r for r in job['pool'] if r['feasible']];rejected=[r for r in job['pool'] if not r['feasible']]
            assert valid and rejected
            chosen=[rejected[0],max(valid,key=lambda r:r['score']),min(valid,key=lambda r:r['score'])]
            values=[]
            for k,c in enumerate(chosen):
                returns=[]
                for seed in (2101,2102,2103,2104):
                    rng=np.random.default_rng(seed);unpack_state(env,job['state']);total=0.
                    budget=int(np.ceil((len(env._traj['x'])-1-env._u)*env.traj_dt/env.dt))+2
                    for t in range(budget):
                        if t%100==0:status(phase='independent_regression_return',case=job['id'],candidate=k,seed=seed,step=t)
                        a,lp=(np.asarray(c['action'],np.float32),0.) if t==0 else policy.act(env.last_policy_observation,rng.normal(size=2))
                        r=exact_step(env,pack_state(env),a,audit)
                        total+=GAMMA**t*(r['reward']-(policy.alpha*lp if t else 0))
                        if r['terminal']:break
                    else:raise AssertionError('Full remaining task budget did not terminate')
                    returns.append(total)
                values.append(returns);add(rows,job['observation'],c['action'],np.mean(returns),'reject' if not c['feasible'] else 'nonterminal',job['id'])
            for i in range(len(chosen)):
                for j in range(i+1,len(chosen)):
                    diff=np.asarray(values[i])-values[j];mean=float(diff.mean());se=float(diff.std(ddof=1)/2)
                    if abs(mean)>max(2*se,1e-4):ranks.append(dict(obs=job['observation'],a=chosen[i]['action'],b=chosen[j]['action'],difference=mean,group=job['id']))
            dump(out/f"regression_returns_{job['id']}.json",dict(candidates=chosen,returns=values))
        finally:env.close()
    return rows,ranks


def controlled_actor_updates(out,original,repaired,records,status):
    """Actual Adam Actor updates, same batches/RNG, frozen critics and alpha."""
    from tools.gfr9_local_bc import Policy,evaluate as evaluate_policy
    root=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126'
    demo=[]
    for path in sorted((root/'demonstrations').glob('*.npz')):
        if path.stem.split('__')[0] not in FIT_INSTALLS:continue
        with np.load(path) as d:demo.append((d['observations'].copy(),d['actions'].copy()))
    dx=np.concatenate([d[0] for d in demo]);dy=np.concatenate([d[1] for d in demo])
    with np.load(root/'bc/online_replay.npz') as d:online=d['observations'][:60000].copy()
    geometry=[d[0][0,40:64] for d in demo]
    allowed=np.zeros(len(online),bool)
    for g in geometry:allowed|=np.max(np.abs(online[:,40:64]-g),axis=1)<1e-6
    online=online[allowed];assert len(online)
    rng=np.random.default_rng(1611);batches=[]
    for _ in range(10):
        di=rng.integers(len(dx),size=128);oi=rng.integers(len(online),size=128);bi=rng.integers(len(dx),size=128)
        batches.append((np.r_[dx[di],online[oi]],dx[bi],dy[bi]))
    jobs=[j for j in json.loads((ROOT/'outputs/gfr_foresight_n0_20261126/states.json').read_text()) if j['split']=='development']
    reports=[]
    for label,critic in [('original_critic',original),('repaired_critic',repaired)]:
        actor=copy.deepcopy(original.actor).requires_grad_(True)
        optimizer=torch.optim.Adam(actor.parameters(),lr=1e-4);optimizer.load_state_dict(original.saved['actor_optimizer'])
        torch.set_rng_state(original.saved['torch_rng'].cpu());torch.cuda.set_rng_state(original.saved['cuda_rng'].cpu())
        for update,(obs,bcobs,bca) in enumerate(batches,1):
            x=torch.as_tensor(obs,device='cuda:0');bx=torch.as_tensor(bcobs,device='cuda:0');by=torch.as_tensor(bca,device='cuda:0')
            action,lp=actor.sample(x)
            loss=(original.alpha*lp-torch.minimum(critic.q1(x,action),critic.q2(x,action))).mean()+.14*(actor.sample(bx,True)[0]-by).square().mean()
            optimizer.zero_grad(set_to_none=True);loss.backward();torch.nn.utils.clip_grad_norm_(actor.parameters(),1.);optimizer.step()
            if update in (1,10):
                name=f'{label}_update{update}';path=out/f'{name}.pt'
                torch.save(dict(actor=actor.state_dict(),optimizer=optimizer.state_dict(),controlled_actor_updates=update),path)
                report=evaluate_policy(out,Policy(actor),jobs,status,name);report.update(arm=label,updates=update,checkpoint=str(path));reports.append(report)
    dump(out/'controlled_actor_results.json',reports)
    return reports


def run(args):
    require_memory_limit();install_guards();torch.set_num_threads(1);torch.use_deterministic_algorithms(True)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);start=time.monotonic()
    def status(**kw):dump(out/'status.json',dict(execution_completed=False,elapsed_s=time.monotonic()-start,**kw))
    root=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/bc'
    old=FrozenSAC(root/'sac_060000.pt');new=FrozenSAC(root/'sac_120000.pt')
    train,validation,ranks,files=existing_supervision()
    files.extend([old.path,new.path,Path(__file__).resolve()]);hashes={str(p):sha(p) for p in files}
    dump(out/'protocol.json',dict(stage='Critic repair baseline, gated actual Actor updates',
        repair_checkpoint=60000,actor_frozen=True,alpha_frozen=True,fit_states=sorted(FIT_STATES),
        fit_success_installations=sorted(FIT_INSTALLS),validation_success_installations=sorted(VAL_INSTALLS),
        primary_regression_cases=LOST_CASES,heldout30_untouched=True,
        target='exact scaled terminal rewards or complete own60k-policy soft returns; no bootstrap and no censored targets',
        losses='equal MSE strata reject/success/nonterminal, both critics; plus min-Q same-state rank hinge with margin min(abs(return difference),1)',
        optimizer='restore original60k twin-critic Adam;lr3e-4;clip10;seed1611;3000 fixed updates;64 per stratum;group-balanced',
        qualification='each q1/q2/min: rejection MAE<=1,P95abs<=2 on old validation and regressed trajectories; success MAE<=.25 and <=baseline+.05;rank>=80%,>=6pairs across>=2states',
        staged_gate='if cheap independent calibration fails, stop before new full-return generation and Actor updates; if passes, complete remaining-task MC on regressed trajectories; require rank>=80% over>=6pairs/2states and each-head nonterminal MAE<=1',
        actor_probe='only after critic gates;1/10 actual Adam steps, paired batches and RNG, alpha frozen, BC=.14, critics frozen;no large SAC',
        stop='no width changes, hyperparameter tuning, new teacher variants or2x2 until separate baselines qualify',sources=hashes))
    jobs,regfiles=lost_states(out,old,new,status);hashes.update({str(p):sha(p) for p in regfiles})
    primary=[]
    for job in jobs:
        for c in job['pool']:
            if not c['feasible']:add(primary,job['observation'],c['action'],c['reward'],'reject',job['id'])
    dump(out/'dataset.json',dict(train=train,validation=validation,primary=primary,ranks=ranks,sources=hashes))
    baseline=evaluate(old,train,validation,ranks,primary);dump(out/'baseline.json',baseline)
    repaired=copy.deepcopy(old)
    repaired.q1.requires_grad_(True);repaired.q2.requires_grad_(True)
    optimizer=torch.optim.Adam(list(repaired.q1.parameters())+list(repaired.q2.parameters()),lr=3e-4)
    optimizer.load_state_dict(old.saved['critic_optimizer'])
    groups=tensors(train);pairs=ranks['train'];assert pairs
    px=torch.tensor([r['obs'] for r in pairs],device='cuda:0');pa=torch.tensor([r['a'] for r in pairs],device='cuda:0');pb=torch.tensor([r['b'] for r in pairs],device='cuda:0')
    pd=torch.tensor([r['difference'] for r in pairs],device='cuda:0');torch.manual_seed(1611);torch.cuda.manual_seed_all(1611)
    with (out/'learning.jsonl').open('x',buffering=1) as stream:
        for update in range(1,UPDATES+1):
            losses={}
            for kind,g in groups.items():
                idx=torch.multinomial(g['weights'],64,replacement=True)
                losses[kind]=F.mse_loss(repaired.q1(g['obs'][idx],g['action'][idx]),g['y'][idx])+F.mse_loss(repaired.q2(g['obs'][idx],g['action'][idx]),g['y'][idx])
            qa=torch.minimum(repaired.q1(px,pa),repaired.q2(px,pa)).ravel();qb=torch.minimum(repaired.q1(px,pb),repaired.q2(px,pb)).ravel()
            losses['ranking']=torch.relu(pd.abs().clamp(max=1)-pd.sign()*(qa-qb)).square().mean()
            loss=sum(losses.values());assert torch.isfinite(loss)
            optimizer.zero_grad(set_to_none=True);loss.backward();torch.nn.utils.clip_grad_norm_(list(repaired.q1.parameters())+list(repaired.q2.parameters()),10.);optimizer.step()
            if update%100==0:
                row=dict(update=update,losses={k:float(v.detach()) for k,v in losses.items()},device='cuda:0')
                stream.write(json.dumps(row)+'\n');status(phase='critic_only_supervised_repair',**row)
    repaired.q1.requires_grad_(False);repaired.q2.requires_grad_(False)
    result=evaluate(repaired,train,validation,ranks,primary);verdict=gate(result,baseline)
    torch.save(dict(q1=repaired.q1.state_dict(),q2=repaired.q2.state_dict(),optimizer=optimizer.state_dict(),
        actor_source=str(old.path),actor_source_sha256=sha(old.path),alpha=old.alpha,updates=UPDATES,
        supervised_no_bootstrap=True,qualification=verdict),out/'critic_repaired.pt')
    dump(out/'repair_evaluation.json',dict(baseline=baseline,repaired=result,gate=verdict))
    assert old.unchanged() and new.unchanged() and all(torch.equal(v,old.saved['actor'][k]) for k,v in repaired.actor.state_dict().items())
    assert all(sha(p)==h for p,h in hashes.items())
    if not verdict['passed']:
        dump(out/'status.json',dict(phase='stopped_critic_qualification',execution_completed=True,critic_updates=UPDATES,
            gate_passed=False,actor_updates=0,full_regression_returns_started=False,combination_started=False,
            heldout_queried=False,elapsed_s=time.monotonic()-start));return
    rr,rp=full_regression_returns(out,jobs,old,status)
    re=calibrate_metrics(repaired,rr);rank=ranking_metrics(repaired,rp)
    second=rank['n']>=6 and rank['groups']>=2 and rank['correct']/max(1,rank['n'])>=.8
    second=second and 'nonterminal' in re and all(re['nonterminal'][name]['mae']<=1 for name in ('q1','q2','min'))
    dump(out/'independent_return_gate.json',dict(calibration=re,ranking=rank,passed=second))
    if not second:
        dump(out/'status.json',dict(phase='stopped_independent_ranking_gate',execution_completed=True,critic_updates=UPDATES,
            actor_updates=0,combination_started=False,heldout_queried=False));return
    controlled_actor_updates(out,old,repaired,jobs,status)
    dump(out/'status.json',dict(phase='completed_controlled_actor_probe',execution_completed=True,critic_updates=UPDATES,
        actor_probe_updates=[1,10],combination_started=False,heldout_queried=False,elapsed_s=time.monotonic()-start))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    try:run(args)
    except Exception:
        if args.output.exists():dump(args.output/'error.json',dict(traceback=traceback.format_exc()))
        raise
